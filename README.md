# msensor

A C++23 sensor driver framework that serves LiDAR, IMU, camera and wheel odometry data over gRPC.

Drivers implement small abstract interfaces (`ILidar`, `IImu`, `ICamera`, `IWheelOdometry`) and know nothing about gRPC. The remote client and the recording player implement all but `ICamera` too, so a consumer uses the same code for a local, a remote or a recorded sensor.

| Sensor | Drivers |
| --- | --- |
| LiDAR | Livox Mid360, RPLidar, simulator |
| IMU | Mid360 (built in), ICM20948, simulator |
| Camera | Any GStreamer pipeline, e.g. libcamera; simulator |
| Wheel odometry | Simulator only; there is no driver for real wheels yet |

More documentation:

- [docs/arch.md](docs/arch.md): architecture, with diagrams.
- [docs/sampling-threads.md](docs/sampling-threads.md): threads, queues and drops.
- [client/README.md](client/README.md): Python viewer.
- [deployment/readme.md](deployment/readme.md): Docker images.

## Quick start

The toolchain and all dependencies are in the `mdnf1992/cpp-dev` image (arm64), which the devcontainer uses.

```bash
git submodule update --init
cmake --preset gcc
cmake --build --preset build-gcc
ctest --preset test-gcc
```

Serve simulated sensors, no hardware needed:

```bash
build/gcc/src/apps/sensor_publisher config/sim_config.json
```

View them at <http://localhost:8081> with the Python client:

```bash
cd client
uv run client.py --server localhost:50051   # add --lidar, --imu or --camera to pick streams
```

## Applications

| Command | What it does |
| --- | --- |
| `sensor_publisher [config.json]` | Serves the sensors its config selects on port 50051 |
| `remote_recorder -a <host:port> [-o out.pbscan] [--camera]` | Records the streams of a running server |
| `playback_publisher -f <file> [-s <speed>] [-p <port>] [--autoplay]` | Serves a recording as if it were live |
| `scan_checker -f <file>` | Counts the entries of a recording |

## Configuration

`sensor_publisher` reads `/usr/local/etc/publisher_config.json` unless given another file. Start from `config/publisher_config.json`. Every key is optional and every sensor is off by default.

| Key | Default | Meaning |
| --- | --- | --- |
| `mid360.enable` | `false` | Mid360, as LiDAR and IMU |
| `mid360.config` | none | Livox SDK config, required; relative to this config file. Set `host_ip` in it (template: `config/mid360_config.json`) |
| `mid360.accumulate_scan_count` | `100` | Packets (usually 96 points each) per scan |
| `mid360.mode` | `"normal"` | or `"power_save"` |
| `mid360.scan_pattern` | `"non_repetitive"` | or `"repetitive"`, `"low_frame_rate"`; normal mode only |
| `rplidar.enable` | `false` | RPLidar; ignored if the Mid360 is enabled |
| `rplidar.device` | `"/dev/ttyUSB0"` | Serial port |
| `icm20948.enable` | `false` | ICM20948; ignored if the Mid360 supplies the IMU |
| `icm20948.i2c_bus` | `1` | I2C bus index |
| `camera.enable` | `false` | Camera |
| `camera.pipeline` | libcamera, 1536x864 at 10 Hz | GStreamer pipeline ending in an `appsink` that gets BGR, BGRx, BGRA, GRAY8 or JPEG |
| `camera.encoding` | `"raw"` | `"jpeg"` if the pipeline already delivers JPEG, which is then passed through |
| `camera.jpeg_quality` | `85` | 0 to 100, for raw and simulated frames |
| `sim.lidar`, `sim.imu`, `sim.camera` | `false` | Use the simulator instead of the hardware |
| `sim.wheel_odometry` | `false` | Simulated wheel odometry: a robot driving a circle |

An enabled LiDAR or IMU that cannot be set up is fatal. Two problems are only logged, and the other sensors run: an RPLidar whose device does not exist, and a camera pipeline that does not start.

## Using it as a library

Add msensor with `add_subdirectory()` and link what you need:

| Target | Contents |
| --- | --- |
| `msensor::msensor` | Sensor types, client, recordings and protos: all a consumer needs |
| `msensor::client` | `SensorsRemoteClient`, `RemoteCameraClient` |
| `msensor::scan_recorder` | Reads, writes and replays `.pbscan` recordings |
| `msensor::mid360_factory` | `makeMid360()`: a configured Mid360, without a server |
| `msensor::server`, `msensor::bus` | Serves drivers over gRPC; the in-process bus behind it |
| `msensor::sensor_factory` | `makeSensors()`: all drivers of a config; needs `MSENSOR_BUILD_PUBLISHER` |

The dependencies are protobuf, gRPC, jsoncpp and the Livox SDK (a submodule). `MSENSOR_BUILD_PUBLISHER` adds `sensor_publisher`, the remaining drivers and the tests, and with them OpenCV, GStreamer, libi2c and the RPLidar SDK. It is off when msensor is part of another project.

### Receive from a server

```cpp
#include "sensors_remote_client.hh"

msensor::SensorsRemoteClient client("sensor-host:50051", {.imu_queue_size = 1000});
client.setScanCallback([](msensor::Scan3DI scan) { /* ... */ });
client.setImuCallback([](msensor::IMUData imu) { /* ... */ });   // acceleration in g
client.start();
```

Wheel odometry is opt-in, so a client that does not ask for it has no extra stream:

```cpp
msensor::SensorsRemoteClient client("sensor-host:50051", {.wheel_odometry = true});
client.setWheelOdometryCallback([](msensor::WheelOdometry odometry) { /* pose in m and rad */ });
```

A server without wheel odometry leaves the other streams as they are; the client logs it once and keeps asking.

The client reconnects by itself, counts lost samples (`lostScans()`, `lostImuSamples()`, `lostWheelOdometrySamples()`) and reports its link (`linkUp()`, `lastScanAge()`, `lastImuAge()`, `lastWheelOdometryAge()`). The queue sizes say how far it may fall behind before the server drops its oldest samples; see [Queues and losses](docs/arch.md#queues-and-losses).

Clients in other languages can be generated from `proto/`.

### Serve your own driver

Implement an interface from `include/msensor/interface/` (`src/lidar/sim_lidar.cc` is a short example) and hand it to a server. A server can share its bus with consumers in the same process:

```cpp
#include "msensor_server.hh"

auto bus = std::make_shared<msensor::SensorBus>(msensor::Sensors{.imu = imu, .lidar = lidar});
msensor::SensorsServer server({.listen_address = "0.0.0.0:50051"}, bus);
server.start();

auto scans = bus->lidar()->subscribe(256);   // own queue; read with tryPop() or pop(stop_token)
```

Do not call `setScanCallback()` and the like on a driver that is on a bus: the bus uses that callback.

### Logging

The library logs through `msensor::log`. Set the level with `MSENSOR_LOG_LEVEL` (`debug`, `info`, `warn`, `error`, `off`; default `info`) or `msensor::log::setLevel()`, and redirect the messages with `msensor::log::setSink()`.

## Recording

Record on the sensor host, which keeps the network out of the path:

```bash
remote_recorder -a localhost:50051 -o run.pbscan
```

It stores LiDAR, IMU and wheel odometry (if the server has it), and camera frames with `--camera` (about 12 MB per minute for 640x480 at 10 Hz in a plain scene, more for busier or larger images). Ctrl-C stops it and prints the saved and lost samples.

`playback_publisher -f run.pbscan` serves the file with the original timing. It starts paused; press Space, or pass `--autoplay` when there is no terminal. The other keys are `r` (rewind) and Right/Left (faster/slower).

The file format and the clocks behind the timestamps are described in [docs/arch.md](docs/arch.md#recordings).

## Docker

`deployment/` has a Dockerfile for a small arm64 runtime image with all applications, and a `docker-compose.yml` that runs `sensor_publisher` next to a PTP master for the Mid360.

```bash
docker run --rm --network=host --privileged -v /dev:/dev -v /run/udev:/run/udev \
  -v ./config:/config mdnf1992/msensor sensor_publisher /config/publisher_config.json
docker run --rm --network=host -v ./:/app mdnf1992/msensor remote_recorder -a localhost:50051
```

Instead of `--privileged`, you can map single devices, e.g. `--device /dev/i2c-1`.

## Benchmark

`bench_msensor` times the conversion, playback, recording and gRPC paths, on synthetic scans and on the recordings you pass. Each row has a checksum of its output, so two builds can be compared for equivalence as well as speed.

```bash
build/gcc/test/bench_msensor --passes 3 run.pbscan
```

## So... why not ROS2?

Over time I came to dislike what ROS did to my projects: it brought in a big dependency, coupled my code to it and forced me into a generic, one-size-fits-all framework.

I wanted to create a thing of my own, based on gRPC, which I like a lot.

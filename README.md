# msensor

A C++23 sensor driver framework that serves LiDAR, IMU and camera data over gRPC.

Drivers implement small abstract interfaces (`ILidar`, `IImu`, `ICamera`) and know nothing about gRPC. The remote client and the recording player implement them too, so a consumer uses the same code for a local, a remote or a recorded sensor.

| Sensor | Drivers |
| --- | --- |
| LiDAR | Livox Mid360, RPLidar, simulator |
| IMU | Mid360 (built in), ICM20948, simulator |
| Camera | Any GStreamer pipeline, e.g. libcamera; simulator |

More documentation:

- [docs/arch.md](docs/arch.md): architecture, with diagrams.
- [docs/sampling-threads.md](docs/sampling-threads.md): threads, queues and drops.
- [client/README.md](client/README.md): Python viewer and camera-LiDAR calibration.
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
| `remote_recorder -a <host:port> [-o out.pbscan]` | Records the streams of a running server |
| `playback_publisher -f <file> [-s <speed>] [-p <port>] [--autoplay]` | Serves a recording as if it were live |
| `scan_checker -f <file>` | Counts the entries of a recording |

## Configuration

`sensor_publisher` reads `/usr/local/etc/msensor_config.json` unless given another file. Start from `config/msensor_config.json`. Every key is optional and every sensor is off by default.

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

An enabled LiDAR or IMU that cannot be set up is fatal. Two problems are only logged, and the other sensors run: an RPLidar whose device does not exist, and a camera pipeline that does not start.

## Using it as a library

Add msensor with `add_subdirectory()` and link what you need:

| Target | Contents |
| --- | --- |
| `msensor::msensor` | Sensor types, client, recordings and protos: all a consumer needs |
| `msensor::client` | `RemoteLidar`, `RemoteImu`, `RemoteCamera`: the sensors of a server |
| `msensor::scan_recorder` | Reads, writes and replays `.pbscan` recordings |
| `msensor::mid360_factory` | `makeMid360()`: a configured Mid360, without a server |
| `msensor::server`, `msensor::bus` | Serves drivers over gRPC; the in-process bus behind it |
| `msensor::sensor_factory` | `makeSensors()`: all drivers of a config; needs `MSENSOR_BUILD_PUBLISHER` |

The dependencies are protobuf, gRPC, jsoncpp and the Livox SDK (a submodule). `MSENSOR_BUILD_PUBLISHER` adds `sensor_publisher`, the remaining drivers and the tests, and with them OpenCV, GStreamer, libi2c and the RPLidar SDK. It is off when msensor is part of another project.

### Receive from a server

```cpp
#include "remote_sensors.hh"

const msensor::ServerConnection server("sensor-host:50051");
msensor::RemoteLidar lidar(server);
msensor::RemoteImu imu(server, 1000); // queue size

lidar.setScanCallback([](msensor::Scan3DI scan) { /* ... */ });
imu.setImuCallback([](msensor::IMUData sample) { /* ... */ }); // acceleration in g
lidar.startSampling();
imu.startSampling();
```

There is one class per sensor: `RemoteLidar`, `RemoteImu` and `RemoteCamera`, whose JPEG frames need far more bandwidth. Each implements the interface of a local driver and can stand in for one. It is started and stopped on its own, reads its stream on its own thread, reconnects by itself, and reports `lost()` samples and its `lastSampleAge()`.

Sensors made with the same `ServerConnection` share it; its `linkUp()` tells whether the server is connected. To keep a sensor apart from the others, give it a `ServerConnection` of its own.

The queue size says how far a sensor may fall behind before the server drops its oldest samples; see [Queues and losses](docs/arch.md#queues-and-losses). [Adding a sensor](docs/arch.md#adding-a-sensor) lists what a new one needs.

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

It stores LiDAR, IMU and camera frames, those of the sensors the server has (the camera takes about 12 MB per minute for 640x480 at 10 Hz in a plain scene, more for busier or larger images). Ctrl-C stops it and prints the received and lost samples. A full disk ends it with exit code 1 and keeps what was written. A power cut costs about the last second.

`playback_publisher -f run.pbscan` serves the file with the original timing. It starts paused; press Space, or pass `--autoplay` when there is no terminal. The other keys are `r` (rewind) and Right/Left (faster/slower).

The file format and the clocks behind the timestamps are described in [docs/arch.md](docs/arch.md#recordings).

## Camera-LiDAR calibration

`client/calibrate.py` finds the camera's lens values and its pose in the LiDAR frame, live with a running server and a printed board. See [client/README.md](client/README.md#calibration).

## Docker

`deployment/` has a Dockerfile for a small arm64 runtime image with all applications, and a `docker-compose.yml` that runs `sensor_publisher` next to a PTP master for the Mid360.

```bash
docker run --rm --network=host --privileged -v /dev:/dev -v /run/udev:/run/udev \
  -v ./config:/config mdnf1992/msensor sensor_publisher /config/msensor_config.json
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

- **Dependency.** ROS2 is an environment more than a library: it brings its own build system and middleware, and each release fully supports only one Ubuntu LTS. gRPC is not small either, but I just link it.
- **Coupling.** Nodes, executors and message types tend to spread through the application. Here a consumer sees a small interface and a plain struct, and gRPC stays in `grpc/`.
- **One size fits all.** Parameters, launch files, lifecycles and QoS profiles serve robots with many processes. I only need to move a few kinds of samples from one host to a few consumers, with bounded queues and counted losses.

I wanted to create a thing of my own, based on gRPC, which I like a lot. This is what I lose with it:

- **Drivers.** ROS already has them for many sensors, the Mid360 and the RPLidar included. Here I write and maintain each one.
- **Tools.** No RViz, rosbag2 or `ros2 topic`, only a small Python viewer and a recording format of its own. Seeing the data is the easy part to replace, though: newer, modern libraries like [viser](https://github.com/viser-project/viser), which the [Python viewer](client/README.md) uses, are a convenient way to do it quickly and simply. That costs one Python package instead of a ROS installation, and shows point clouds, images and plots in the browser.
- **Transforms and time alignment.** No tf2 or `message_filters`. Samples carry no frame ID, so a consumer has to know where each sensor is mounted and match the stamps itself.
- **Networking.** No discovery, encryption, authentication or best-effort delivery. gRPC runs over TCP, so on a poor link a lost packet delays the samples behind it.
- **Ecosystem.** Nav2, robot_localization and many other packages expect ROS topics, and msensor has no bridge to them.

For a few sensors feeding one application, that is a good trade. A robot with many nodes, or one that needs Nav2, is better off with ROS2.

# The msensor library

A modular sensor driver framework that exposes hardware sensors over gRPC. Each sensor type has its own service, proto definition, and abstract interface — drivers are injected into services so the gRPC layer is decoupled from any specific hardware.

See `docs/arch.puml` for a PlantUML diagram and `docs/sampling-threads.md` for the threads, queues and drops.

## Using msensor from another CMake project

Add it with `add_subdirectory()` and link what you need:

| Target | Contents |
| --- | --- |
| `msensor::msensor` | What a consumer needs: sensor types, `msensor::client`, `msensor::scan_recorder` and the protos |
| `msensor::client` | `SensorsRemoteClient`, `RemoteCameraClient` |
| `msensor::scan_recorder` | Reads, writes and replays `.pbscan` recordings |
| `msensor::mid360_factory` | `makeMid360()`: a Mid360 set up from the `mid360` section of a config |
| `msensor::server`, `msensor::bus` | Serves drivers over gRPC; the in-process bus behind it |
| `msensor::sensor_factory` | `makeSensors()`: all drivers of a config (needs `MSENSOR_BUILD_PUBLISHER`) |

`MSENSOR_BUILD_PUBLISHER` (ON when msensor is built on its own, OFF in another project) adds `sensor_publisher`, the camera, RPLidar and ICM20948 drivers and the tests. Only these need OpenCV, GStreamer (`gstreamer-1.0`, `-app-1.0`, `-video-1.0`), libi2c and the RPLidar SDK. Without it, msensor needs protobuf, gRPC, jsoncpp and the Livox SDK (a submodule).

## Usage

### Interfaces

Inherit the abstract interfaces in `include/msensor/interface/` and implement your own driver.  
See `src/<sensor_type>/` for examples.

### Server

`sensor_publisher [config.json]` builds the drivers its config selects with `msensor::makeSensors()` (`msensor/factory/sensor_factory.hh`) and serves them with `msensor::SensorsServer` on port **50051**. It stops cleanly on SIGINT/SIGTERM. The default config is `/usr/local/etc/publisher_config.json` (template: `config/publisher_config.json`). A fatal problem, such as an enabled Mid360 without its config file, prints a message and exits with status 1.

For a run without hardware, `sensor_publisher config/sim_config.json` serves the simulators.

Every config key is optional and every sensor is off by default. An unknown top-level key is ignored with a warning.

| Key | Default | Meaning |
| --- | --- | --- |
| `rplidar.enable`, `rplidar.device` | `false`, `/dev/ttyUSB0` | RPLidar; a missing device only warns |
| `mid360.enable`, `mid360.config` | `false`, none | Mid360 (also provides the IMU); a relative `config` is resolved against the config file's directory |
| `mid360.accumulate_scan_count` | `100` | Point-cloud packets combined into each scan |
| `mid360.mode` | `"normal"` | `"normal"` or `"power_save"` (power save sets no scan pattern) |
| `mid360.scan_pattern` | `"non_repetitive"` | `"non_repetitive"`, `"repetitive"` or `"low_frame_rate"` |
| `icm20948.enable` | `false` | Skipped when the Mid360 supplies the IMU |
| `icm20948.i2c_bus` | `1` | I2C bus index |
| `camera.enable`, `camera.pipeline` | `false`, libcamera pipeline | GStreamer pipeline ending in an appsink that receives BGR, BGRx, BGRA, GRAY8 or JPEG; one that cannot start is logged and the other sensors run without it |
| `camera.encoding` | `"raw"` | `"raw"` or `"jpeg"` (pipeline already delivers JPEG; passed through) |
| `camera.jpeg_quality` | `85` | 0..100, for raw and simulated frames |
| `sim.lidar`, `sim.imu`, `sim.camera` | `false` | Use the simulated driver instead of the hardware one of the same kind |

### Sensor bus and several clients

Between the drivers and their consumers sits a small in-process publish/subscribe layer, `msensor::SensorBus` (`msensor/bus/`, CMake target `msensor::bus`). A driver keeps its single `setXCallback` consumer; that consumer is the sensor's `Topic<T>`, which wraps each sample in a `shared_ptr<const T>` once and pushes it into the bounded FIFO of every `Subscription<T>`. The driver's thread does nothing else: no protobuf conversion, no I/O, no waiting on a subscriber. A topic is attached to its driver only while it has subscribers, so a driver with no consumer does no work (the Mid360 discards packets, the simulators and the camera produce nothing).

A camera driver delivers JPEG frames, encoded once on its own thread, so nothing behind it needs an image library.

Every gRPC stream (LiDAR, IMU, camera) is a subscriber, so several clients can read the same stream at once, each with its own queue depth and its own drops. `ServerOptions::max_clients_per_stream` (default 8) limits the clients of each stream; one more gets `RESOURCE_EXHAUSTED`. `SensorsServer(Sensors, ServerOptions)` builds a private bus; `SensorsServer(ServerOptions, std::shared_ptr<SensorBus>)` serves a bus that other in-process consumers share:

```cpp
auto bus = std::make_shared<msensor::SensorBus>(msensor::Sensors{.imu = imu, .lidar = lidar});
auto scans = bus->lidar()->subscribe(256);      // own FIFO, read with scans->tryPop() / pop(stop_token)
msensor::SensorsServer server({.listen_address = "0.0.0.0:50051"}, bus);
```

A bus takes over the driver's callback while it has subscribers, so do not also call `setXCallback` on a driver that is on a bus.

### C++ Remote Client

`SensorsRemoteClient` (in `grpc/`) connects to a running server and implements `ILidar` + `IImu`, so downstream code can consume remote sensors through the same interfaces as local ones.

Each stream request carries `max_queued_samples`, the number of samples the server may hold while the client is behind. When the queue is full the oldest sample is dropped, so the client gets the newest ones in order; a jump in `header.sequence_number` reveals a loss, and `SensorsRemoteClient` counts those jumps itself: `lostScans()` and `lostImuSamples()` return the totals, and a gap is logged as a warning at most once per second per stream. A forward jump of `n > 1` counts `n - 1` lost samples (modulo 2^32, so the wrap from `0xFFFFFFFF` to `0` is no loss); a jump back is a restart (playback rewind, server restart), not a loss; the first number of a stream means nothing, and a reconnect starts a new stream. Counting only observes: every received sample still reaches the callback, in order, on the reader thread. The server logs a drop at most once per second per stream and client, and the total when the stream ends. `0` selects the server default: IMU 200 (cap 4000), LiDAR 1 (cap 64), camera 1 (cap 8); larger values are lowered to the cap. Depth 1 is "latest wins", right for scans and frames; SLAM-style IMU consumers want a deep queue. The client takes the depths as an optional second constructor argument, `SensorsRemoteClient(address, {.scan_queue_size = 1, .imu_queue_size = 1000})`; both default to 0 (server default). `remote_recorder` asks for the caps. The client also reports its link: `linkUp()` is true while the gRPC channel to the server is connected, and `lastScanAge()` / `lastImuAge()` give the time since the last sample of each stream (empty until the first), so a silent but connected server (a paused playback) can be told from an unreachable one.

### Python Client

A Python client is provided in `client/`. It connects to the gRPC services and renders data with [viser](https://viser.studio).

```bash
cd client
uv run client.py --server <host>:50051    # all streams
uv run client.py --lidar                  # lidar only
uv run client.py --imu --camera           # pick streams
```

See `client/README.md` for proto regeneration instructions.

## Logging

Library code reports through the small `msensor::log` facade (`msensor/log/log.hh`): `debug`, `info`, `warn` and `error` take a `std::format` string. The default threshold is `info`, set at startup with the `MSENSOR_LOG_LEVEL` environment variable (`debug`, `info`, `warn`, `error` or `off`) or at run time with `msensor::log::setLevel`. `msensor::log::setSink` redirects the messages (the default sink writes `[level] message` lines to stdout, or stderr for warn and error).

## Docker

A `deployment/Dockerfile` is provided to offer small footprint images that allows one to run the sensor driver applications from inside a container. 

Make sure the hardware is correctly mapped to the container (e.g `--device /dev/i2c-1`, `--device /dev/ttyUSB*`,  `--network=host`, ...), or use `docker run -v /dev:/dev -v /run/udev:/run/udev --privileged` to allow complete device access.

A `docker-compose.yml` is provided in the `deployment/` folder next to the Dockerfile illustrating how to compose and deploy this app.

## Recorder

`remote_recorder` stores the streams of a running server in a `.pbscan` file. On the sensor host, record from the local server, which keeps the network out of the path:

```
remote_recorder -a localhost:50051 -o run.pbscan
```

It asks for the server's largest queues, 64 scans and 4000 IMU samples, which cover a stalled disk or network for about 3 s of Mid360 scans and 20 s of IMU samples. Beyond that the oldest samples are dropped.

Usage: `remote_recorder -a <server> [-o output.pbscan] [--camera]` (`--address`, `--output`; `-h` lists the options). `--camera` also records the camera stream, storing the received JPEG bytes; a server without a camera is reported once and the LiDAR and IMU are recorded as usual. On exit it prints the saved entries and, next to them, the samples lost to sequence number gaps (see the remote client above).
Via docker use `docker run --rm -v ./:/app mdnf1992/msensor remote_recorder -a <server>`

Each entry of a `.pbscan` file is a native-endian `uint64` byte count followed by a serialized `sensors::RecordingEntry` (`proto/recording.proto`). An entry is a scan, an IMU sample or a camera frame (the `CameraStreamReply` as streamed, normally MJPEG, about 12 MB per minute for 640x480 at 10 Hz in a plain scene; much more for larger or busier images). Readers skip kinds they do not know. `scan_checker -f <file>` counts the entries; `playback_publisher -f <file>` serves them again over gRPC, including recorded frames through `CameraService` with their bytes and stamps unchanged (without frames it answers UNAVAILABLE).

Camera stamps are on the sensor host's wall clock: the time a live source gives the frame, or the time it was read if the source gives none. With `libcamerasrc` on a Raspberry Pi that is the start of the frame's readout, so the exposure lies just before it. Elements that re-time frames, such as `videorate`, change the stamp. A Mid360 stamps with its own clock, which follows the host's while it is synchronised over PTP (`ptp-master` in `deployment/docker-compose.yml`); without PTP the two cannot be compared. The simulators, the RPLidar and the ICM20948 stamp with the host's monotonic clock. Playback is therefore paced by the LiDAR and IMU stamps; a frame keeps its distance from the frame before it but always stays between the scans and IMU samples around it in the file, so it never delays them. Frames recorded before the first scan or IMU sample, or without any, are paced by their own stamps.

## Benchmark

`bench_msensor` (built with the tests, not run by CTest) times the conversion, playback, recording and gRPC paths on synthetic scans and on the recordings given as arguments, e.g. `build/gcc/test/bench_msensor --passes 3 rooms.pbscan`. Every row prints a checksum of its output, so two builds can be compared for equivalence as well as speed.

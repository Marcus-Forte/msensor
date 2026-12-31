# msensor

C++23 sensor driver framework exposed over gRPC (port 50051). Its main consumer is mslam, which takes it as a submodule: the gRPC client, the Mid360 driver, the config reader and the recordings.

Layout: abstract interfaces in `include/msensor/interface/`; the in-process pub/sub bus in `include/msensor/bus/` (header-only); drivers in `src/<type>/` (lidar, imu, camera, plus `sim_*`); config → drivers in `src/factory/`; gRPC client and services in `grpc/`; recordings in `src/recorder/`; apps in `src/apps/`; protos in `proto/`.

- `README.md`: usage, config keys, CMake targets, client, recording.
- `docs/arch.md`: architecture with Mermaid diagrams, losses, `.pbscan` format, what a new sensor needs, clocks. `docs/sampling-threads.md`: which thread runs what, stream queues and drops.
- `client/README.md`: Python viewer, and the camera-LiDAR calibration (`client/calibrate.py`, code in `client/calibration/`). `deployment/readme.md`: images.

## Build / test
- The toolchain lives in the `mdnf1992/cpp-dev` image (devcontainer, arm64). `git submodule update --init` first.
- `cmake --preset gcc && cmake --build --preset build-gcc && ctest --preset test-gcc` (output in `build/gcc`); CI runs the same. One test: `build/gcc/test/test_recorder --gtest_filter=Suite.Name`.
- Sanitizers: presets `asan`/`build-asan`/`test-asan` (GCC) and `tsan`/`build-tsan`/`test-tsan` (clang-21, because GCC's TSan dies with SIGILL on BTI-capable hosts). `test-asan` sets `detect_container_overflow=0` for the uninstrumented protobuf; `test-tsan` excludes the real-gRPC suites, whose reports are false positives.
- `MSENSOR_BUILD_PUBLISHER` (ON here, OFF as a subproject) gates `sensor_publisher`, the camera/RPLidar/ICM20948 drivers, their dependencies (OpenCV, GStreamer, libi2c, `rplidar_sdk`) and the tests. After touching CMake or includes, also build with `-DMSENSOR_BUILD_PUBLISHER=OFF`: that is what mslam sees.
- No hardware: `sensor_publisher config/sim_config.json`.
- `bench_msensor` (`test/`, not in CTest) prints a time and an output checksum per row; compare two builds with it. Real recordings are in mslam (`test/data/*.pbscan`).
- `-DFORMAT_CODE=ON` runs `clang-format -i` on the sources during the build.
- In the devcontainer the repo is on a synced mount whose mtimes can lag; if an incremental build misses an edit, delete the `.o`.

## Rules
- Keep the `.pbscan` format and `proto/` compatible (mslam's test recordings use them); extend recordings only by new entry kinds, which readers skip when they do not know them. An entry is a native-endian `uint64` byte count and a serialized `sensors::RecordingEntry`.
- Only the camera drivers (`src/camera/`) may use OpenCV. `ICamera` delivers JPEG bytes.
- Library code logs through `msensor::log`, never `std::cout`/`printf`. Apps print directly.
- Recording is `remote_recorder`'s job, also on the sensor host; `sensor_publisher` does not record.
- `ScanRecorder::record()` never waits for the disk and does not throw when a write fails: whoever records checks `lost()` and `error()`, and reads the file only after `stop()`.
- mslam compiles msensor's headers as C++20.
- Tests that need real gRPC use fixed ports and belong in the suites `SensorsServerTest`, `TestClientServer` or `ClientServerContent`, which `test-tsan` excludes by name.
- Tests may use only GStreamer's core and base plugins: the build image has no others (no `jpegenc`, no `v4l2src`).
- After a `.proto` change, regenerate `client/proto_gen/` (`client/README.md`).
- `client/calibrate.py` works only with a running server, by decision: a recording comes to it through `playback_publisher`.
- The Python tests are not in CI: `uv run python -m unittest` in `client/`. `client/tests/synthetic.py` is a rig with a known calibration, `client/tests/fake_server.py` streams it.
- The calibration's `camera_calibration` block and its angles (`client/calibration/geometry.py`) follow mslam's `CameraConfig.hh`.

## Gotchas
- A driver has one consumer callback, and on a bus that is its `Topic`: never call `setXCallback` on a driver that is on a bus.
- A `Subscription` hook runs on the topic's dispatcher thread, and destroying a subscription waits for a running hook, so a hook must not destroy a subscription of its own topic.
- A driver without a consumer does no work and consumes no sequence numbers, except the RPLidar and the Mid360's IMU.
- `SamplingThread` must be the last member of a driver, so it is joined before the members its loop uses are destroyed.
- IMU acceleration is in g, not m/s².
- `OpenCvCamera` stamps with the host's wall clock (the capture time, when the pipeline's source is live) and a Mid360 with its own, which matches only while it follows the host over PTP; msensor does not check that. The other drivers stamp with the monotonic clock. `RecordingSensorDriver` paces by the LiDAR/IMU clock and places a frame by its distance from the previous one; do not compare the two clocks (`recording_driver.hh`).
- The Livox SDK may call a control callback late, twice, never, or after `LivoxLidarSdkUninit()`; see `control()` in `src/lidar/mid360.cc`. `test_mid360` replaces the SDK at link time.
- mslam relies on the remote sensors (`grpc/remote_sensors.hh`) counting losses without changing delivery, on `linkUp()` / `lastSampleAge()` telling an idle server from an unreachable one, on `startSampling()` opening the stream before any callback is set, and on every `ServerConnection` being a connection of its own (its camera relay has a second one).
- The texts `Lidar not available`, `IMU not available` and `Camera not available` (`grpc/stream_status.hh`) are part of the protocol: clients tell a missing sensor from an unreachable server by them.
- Runtime image: `debian:sid-slim`, because its `libstdc++6` must match the build image's GCC; do not copy libstdc++ from the build stage. The Dockerfile copies `/usr/local/lib/aarch64-linux-gnu/`, so it only builds for arm64 as it is.

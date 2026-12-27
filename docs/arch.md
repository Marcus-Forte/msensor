# Architecture

msensor moves samples from a driver to any number of consumers. Four rules shape it:

- **Drivers know nothing about gRPC.** They implement `ILidar`, `IImu`, `ICamera` or `IWheelOdometry` and hand each sample to one callback.
- **The bus does the fan-out.** `SensorBus` is that one callback. It gives every subscriber its own bounded queue.
- **A slow consumer loses its own samples.** It never blocks a driver or another consumer.
- **No consumer, no work.** A driver is attached to the bus only while someone subscribes.

Threads are covered in [sampling-threads.md](sampling-threads.md).

## Overview

```mermaid
flowchart TB
    subgraph host["Sensor host: sensor_publisher"]
        config["Config (JSON)"] --> factory["makeSensors()"]
        factory -->|builds| drivers["Drivers<br/>ILidar, IImu, ICamera,<br/>IWheelOdometry"]
        drivers -->|callback| bus["SensorBus<br/>one Topic per sensor"]
        bus -->|one Subscription per client| server["SensorsServer<br/>LidarService, ImuService, CameraService,<br/>WheelOdometryService"]
        bus -.->|Subscription| local["Other consumers<br/>in the same process"]
    end

    server ==>|gRPC| remote["SensorsRemoteClient<br/>RemoteCameraClient"]
    server ==>|gRPC| viewer["Python viewer"]
    remote --> app["C++ application"]
    remote --> recorder["remote_recorder"]
```

`playback_publisher` puts a recording in the place of the drivers; the rest of the path is the same (see [Recordings](#recordings)).

| Part | Where |
| --- | --- |
| Interfaces and sample types | `include/msensor/interface/` |
| Bus | `include/msensor/bus/` (header-only) |
| Drivers and simulators | `src/lidar/`, `src/imu/`, `src/camera/`, `src/wheel_odometry/` |
| Config and factories | `src/config/`, `src/factory/` |
| Services, server and clients | `grpc/` |
| Messages and services on the wire | `proto/` |
| Conversion between the two kinds of types | `src/conversions/` |
| Recordings | `src/recorder/` |
| Applications | `src/apps/` |

## Interfaces and implementations

```mermaid
---
config:
  class:
    hideEmptyMembersBox: true
---
classDiagram
    direction LR

    class ILidar {
        <<interface>>
        init()
        startSampling()
        stopSampling()
        setScanCallback(Scan3DI)
    }
    class IImu {
        <<interface>>
        startSampling()
        stopSampling()
        setImuCallback(IMUData)
    }
    class ICamera {
        <<interface>>
        startSampling()
        stopSampling()
        setFrameCallback(CameraFrame)
        isOpened()
        release()
    }
    class IWheelOdometry {
        <<interface>>
        startSampling()
        stopSampling()
        setWheelOdometryCallback(WheelOdometry)
    }

    ILidar <|.. Mid360
    IImu <|.. Mid360
    ILidar <|.. RPLidar
    IImu <|.. ICM20948
    ICamera <|.. OpenCvCamera

    ILidar <|.. SimLidar
    IImu <|.. SimImu
    ICamera <|.. SimCamera
    IWheelOdometry <|.. SimWheelOdometry

    ILidar <|.. SensorsRemoteClient
    IImu <|.. SensorsRemoteClient
    IWheelOdometry <|.. SensorsRemoteClient

    ILidar <|.. RecordingSensorDriver
    IImu <|.. RecordingSensorDriver
    IWheelOdometry <|.. RecordingSensorDriver
    ICamera <|.. RecordingCamera
    RecordingCamera o-- RecordingSensorDriver : takes its frames from
```

- `makeSensors()` builds the hardware drivers and simulators from a config. `makeMid360()` builds only the Mid360, for a project that uses it in-process.
- `ICamera` delivers JPEG, encoded once on the driver's thread, so nothing behind it needs an image library. Only `src/camera/` uses OpenCV.
- `WheelOdometry` is planar: the pose of the robot's base in the odometry frame and its velocity in the base frame, with x forward, y left and yaw counter-clockwise. The pose is integrated from the wheels alone, so the motion between two samples stays right when samples between them are lost. It drifts, but it only jumps when the source restarts, and yaw is not wrapped. Only `SimWheelOdometry` produces it; there is no driver for real wheels yet.
- `RemoteCameraClient` is not an `ICamera`: it delivers the protobuf message as received, which is what the recorder stores.

## Path of a sample

```mermaid
sequenceDiagram
    participant D as Driver thread
    participant Q as Subscription<br/>(one per client)
    participant T as Topic dispatcher<br/>thread
    participant R as SensorStreamReactor<br/>(one per client)
    participant C as gRPC client

    C->>R: getLidarScan(max_queued_samples)
    R->>Q: subscribe(capacity)
    Note over D,Q: The first subscriber attaches<br/>the topic to the driver
    loop every sample
        D->>Q: push shared_ptr<const T><br/>(drops the oldest if full)
        D->>T: signal
        T->>R: wake-up hook
        R->>Q: tryPop()
        R->>C: convert to protobuf, StartWrite
    end
    C--xR: cancel
    R->>Q: destroy
    Note over D,Q: The last subscriber detaches it
```

A sample is wrapped once and shared by all queues. It is converted to protobuf only when it is about to be written, so a dropped sample is never converted. If a write is still in flight, the reactor takes the next sample when that write completes, on a gRPC thread.

## Server

`SensorsServer(Sensors, ServerOptions)` builds a private bus. `SensorsServer(ServerOptions, std::shared_ptr<SensorBus>)` serves a bus that other consumers in the process share.

| Service | RPC (server stream) | Message |
| --- | --- | --- |
| `LidarService` | `getLidarScan` | `PointCloud3` |
| `ImuService` | `getImuData` | `IMUData` |
| `CameraService` | `getCameraFrame` | `CameraStreamReply` |
| `WheelOdometryService` | `getWheelOdometry` | `WheelOdometry` |

A sensor that is not there answers `UNAVAILABLE`. `SensorsRemoteClient` opens the wheel odometry stream only if `RemoteClientOptions::wheel_odometry` is set, and such an answer (or `UNIMPLEMENTED`, from a server older than the service) does not touch its other streams. A client beyond `ServerOptions::max_clients_per_stream` (default 8, counted per stream) gets `RESOURCE_EXHAUSTED`. The connection is neither encrypted nor authenticated.

### Queues and losses

A client asks for its queue depth with `max_queued_samples`. When the queue is full the oldest sample is dropped, so the client always gets the newest ones, in order.

A request of 0 gives the stream's default, and a request above its cap gives the cap; [sampling-threads.md](sampling-threads.md) lists both. LiDAR and camera default to 1, "latest wins", which suits scans and frames. A consumer that integrates every IMU sample wants a deep queue. Wheel odometry has the IMU's limits. `remote_recorder` asks for the caps, which bridge a stall of about 3 s of Mid360 scans and 20 s of IMU samples.

A loss shows as a jump in `header.sequence_number`. `SensorsRemoteClient` and `RemoteCameraClient` count these jumps:

- A step of `n > 1` is `n - 1` lost samples, modulo 2^32.
- A step back is a restart (a rewound playback, a restarted server), not a loss.
- The first number of a stream means nothing, and a reconnect starts a new stream.

Counting only observes: every received sample still reaches the callback, in order. Client and server each log losses at most once per second per stream.

## Recordings

```mermaid
flowchart LR
    clients["SensorsRemoteClient<br/>RemoteCameraClient"] --> rec["ScanRecorder"]
    rec --> file[("run.pbscan")]
    file --> player["ScanPlayer"]
    player --> driver["RecordingSensorDriver<br/>ILidar, IImu, IWheelOdometry"]
    driver --> camera["RecordingCamera<br/>ICamera"]
    driver --> server["SensorsServer"]
    camera --> server
```

A `.pbscan` file is a sequence of entries. Each is a native-endian `uint64` byte count and a serialized `sensors::RecordingEntry` (`proto/recording.proto`): a scan, an IMU sample, a camera frame or a wheel odometry sample as it was streamed. Readers skip the kinds they do not know, so new kinds can be added. `ScanRecorder` flushes after every entry, so a killed recorder loses at most the last one.

`RecordingSensorDriver` paces the playback by the LiDAR, IMU and wheel odometry stamps, which must be on one clock. A frame keeps its distance from the frame before it, but stays between the other samples around it in the file, because the camera may be on another clock. Frames without another sample before them are paced by their own stamps.

## Clocks

`header.timestamp` is in nanoseconds. The clock depends on the driver:

| Driver | Clock |
| --- | --- |
| RPLidar, ICM20948, simulators | The host's monotonic clock |
| `OpenCvCamera` | The host's wall clock |
| Mid360 | Its own, which follows the host's wall clock while it is synchronised over PTP |

- Wheel odometry must be stamped on the clock of the LiDAR and the IMU, with the time the wheels were measured. Consumers pair it with scans by timestamp only, and playback paces by it. The simulator shares the clock of the other simulators, RPLidar and ICM20948, but not the Mid360's. msensor does not check it.
- Compare camera and Mid360 stamps only with PTP running (`ptp-master` in `deployment/docker-compose.yml`). msensor does not check it.
- A camera stamp is the time a live source gives the frame, or the time it was read if the source gives none. With `libcamerasrc` on a Raspberry Pi that is the start of the readout, so the exposure lies just before it. Elements that re-time frames, such as `videorate`, change it.
- A recording and its playback keep the original stamps.

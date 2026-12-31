# Architecture

msensor moves samples from a driver to any number of consumers. Four rules shape it:

- **Drivers know nothing about gRPC.** They implement `ILidar`, `IImu` or `ICamera` and hand each sample to one callback.
- **The bus does the fan-out.** `SensorBus` is that one callback. It gives every subscriber its own bounded queue.
- **A slow consumer loses its own samples.** It never blocks a driver or another consumer.
- **No consumer, no work.** A driver is attached to the bus only while someone subscribes.

Threads are covered in [sampling-threads.md](sampling-threads.md).

## Overview

```mermaid
flowchart TB
    subgraph host["Sensor host: sensor_publisher"]
        config["Config (JSON)"] --> factory["makeSensors()"]
        factory -->|builds| drivers["Drivers<br/>ILidar, IImu, ICamera"]
        drivers -->|callback| bus["SensorBus<br/>one Topic per sensor"]
        bus -->|one Subscription per client| server["SensorsServer<br/>LidarService, ImuService, CameraService"]
        bus -.->|Subscription| local["Other consumers<br/>in the same process"]
    end

    server ==>|gRPC| remote["RemoteLidar, RemoteImu, RemoteCamera<br/>ILidar, IImu, ICamera"]
    server ==>|gRPC| viewer["Python viewer"]
    remote --> app["C++ application"]
    remote --> recorder["remote_recorder"]
```

`playback_publisher` puts a recording in the place of the drivers; the rest of the path is the same (see [Recordings](#recordings)).

| Part | Where |
| --- | --- |
| Interfaces and sample types | `include/msensor/interface/` |
| Bus | `include/msensor/bus/` (header-only) |
| Drivers and simulators | `src/lidar/`, `src/imu/`, `src/camera/` |
| Config and factories | `src/config/`, `src/factory/` |
| Services, server and client | `grpc/` |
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

    ILidar <|.. Mid360
    IImu <|.. Mid360
    ILidar <|.. RPLidar
    IImu <|.. ICM20948
    ICamera <|.. OpenCvCamera

    ILidar <|.. SimLidar
    IImu <|.. SimImu
    ICamera <|.. SimCamera

    ILidar <|.. RemoteLidar
    IImu <|.. RemoteImu
    ICamera <|.. RemoteCamera

    ILidar <|.. RecordingSensorDriver
    IImu <|.. RecordingSensorDriver
    ICamera <|.. RecordingCamera
    RecordingCamera o-- RecordingSensorDriver : takes its frames from
```

- `makeSensors()` builds the hardware drivers and simulators from a config. `makeMid360()` builds only the Mid360, for a project that uses it in-process.
- `ICamera` delivers JPEG, encoded once on the driver's thread, so nothing behind it needs an image library. Only `src/camera/` uses OpenCV.
- `RemoteLidar`, `RemoteImu` and `RemoteCamera` are the sensors of a server. Each is one stream with its own reader thread and knows nothing of the others; what they share is the `RemoteSensor` template (`grpc/remote_sensors.hh`). They are made with a `ServerConnection`: sensors with the same one share it, a sensor with its own is kept apart.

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

The services differ only in their types. What they share is `SensorStream` (`grpc/sensor_stream.hh`): it admits a client, subscribes it to the topic and creates its reactor.

A sensor that is not there answers `UNAVAILABLE` with the text `Lidar not available`, `IMU not available` or `Camera not available`, by which a client tells it from an unreachable server. A client beyond `ServerOptions::max_clients_per_stream` (default 8, counted per stream) gets `RESOURCE_EXHAUSTED`. The connection is neither encrypted nor authenticated.

### Queues and losses

A client asks for its queue depth with `max_queued_samples`. When the queue is full the oldest sample is dropped, so the client always gets the newest ones, in order.

A request of 0 gives the stream's default, and a request above its cap gives the cap; [sampling-threads.md](sampling-threads.md) lists both. LiDAR and camera default to 1, "latest wins", which suits scans and frames. A consumer that integrates every IMU sample wants a deep queue. `remote_recorder` asks for the caps, which bridge a stall of the network of about 3 s of Mid360 scans and 20 s of IMU samples.

A loss shows as a jump in `header.sequence_number`. A remote sensor counts these jumps:

- A step of `n > 1` is `n - 1` lost samples, modulo 2^32.
- A step back is a restart (a rewound playback, a restarted server), not a loss.
- The first number of a stream means nothing, and a reconnect starts a new stream.

Counting only observes: every received sample still reaches the callback, in order. Client and server each log losses at most once per second per stream.

## Recordings

```mermaid
flowchart LR
    client["RemoteLidar, RemoteImu,<br/>RemoteCamera"] --> rec["ScanRecorder"]
    rec --> file[("run.pbscan")]
    file --> player["ScanPlayer"]
    player --> driver["RecordingSensorDriver<br/>ILidar, IImu"]
    driver --> camera["RecordingCamera<br/>ICamera"]
    driver --> server["SensorsServer"]
    camera --> server
```

A `.pbscan` file is a sequence of entries. Each is a native-endian `uint64` byte count and a serialized `sensors::RecordingEntry` (`proto/recording.proto`): a scan, an IMU sample or a camera frame as it was streamed. Readers skip the kinds they do not know, so new kinds can be added.

`ScanRecorder` never makes its caller wait for the disk. `record()` serializes the sample and puts it into a queue of 4096 entries, about 18 s of a Mid360 with its IMU and a camera. One thread writes the queue to the file, and another syncs the file once a second. They are apart because one sync can take long on a busy disk: up to 13 s on the SD card of a Raspberry Pi 5.

| What happens | What is lost |
| --- | --- |
| The disk cannot keep up | The oldest entries, once the queue is full; `lost()` counts them |
| A write fails, for example on a full disk | Everything after it; `error()` has the reason |
| The process is killed | What is in the queue |
| The power is cut | About the last second |

The last three can leave a file that ends within an entry, and a power cut also a hole of zeros. `ScanPlayer` ends a recording before the first entry that is not whole and logs how much it leaves out.

`RecordingSensorDriver` paces the playback by the LiDAR and IMU stamps. A frame keeps its distance from the frame before it, but stays between the scans and IMU samples around it in the file, because the camera may be on another clock. Frames without a scan or IMU sample before them are paced by their own stamps.

## Adding a sensor

| What it needs | Where |
| --- | --- |
| A sample type with a `header`, an interface, a field in `Sensors` | `include/msensor/interface/` |
| A message, a request with `max_queued_samples`, a service with one streaming RPC | `proto/` |
| `toProtobuf()` and `fromProtobuf()` | `include/msensor/conversions/`, `src/conversions/` |
| A driver, its config and its construction | `src/<sensor>/`, `src/config/`, `src/factory/` |
| A topic | `include/msensor/bus/sensor_bus.hh` |
| A service over `SensorStream`, registered in `SensorsServer` | `grpc/sensor_services.*`, `grpc/msensor_server.*` |
| A remote sensor over `RemoteSensor` | `grpc/remote_sensors.*` |
| To record it: a new entry kind, which older readers skip | `proto/recording.proto`, `src/recorder/`, `src/apps/remote_recorder.cc` |
| For Python: regenerated bindings | `client/proto_gen/` |

The two templates do the work of a stream: queues, client limit and missing sensors on the server; reader thread, reconnects, losses and sample age on the client. What is left per sensor is its RPC, its conversion and its callback, about ten lines on the client and twenty on the server. A project that uses msensor can derive from `RemoteSensor` in its own code as well.

## Clocks

`header.timestamp` is in nanoseconds. The clock depends on the driver:

| Driver | Clock |
| --- | --- |
| RPLidar, ICM20948, simulators | The host's monotonic clock |
| `OpenCvCamera` | The host's wall clock |
| Mid360 | Its own, which follows the host's wall clock while it is synchronised over PTP |

- Compare camera and Mid360 stamps only with PTP running (`ptp-master` in `deployment/docker-compose.yml`). msensor does not check it.
- A camera stamp is the time a live source gives the frame, or the time it was read if the source gives none. With `libcamerasrc` on a Raspberry Pi that is the start of the readout, so the exposure lies just before it. Elements that re-time frames, such as `videorate`, change it.
- A recording and its playback keep the original stamps.

# Python client

Use the following command to generate proto and gRPC code if the `.proto` files are updated:

```bash
uv run python -m grpc_tools.protoc -I../proto -Iproto_gen=../proto --python_out=proto_gen --grpc_python_out=proto_gen --pyi_out=proto_gen ../proto/*.proto
```

Note the presence and content of `__init__.py` in `proto_gen`

Use `uv run client.py` to call the client listener.

The client uses `viser` to render sensor data in `http://localhost:8081`. 
The LED at the top of the panel shows the connection to the sensor server (`connection.py`): green when connected,
amber while connecting, red when unreachable (retried every 1 to 2 s). It follows the gRPC channel state, so it does
not notice a server that stops answering without closing the connection (pulled cable). Tests:
`uv run python -m unittest`.

With no stream flag the client subscribes to IMU, LiDAR and camera. It asks the server to queue up to 5 LiDAR scans
while it is behind; IMU and camera use the server's defaults. It logs warnings and errors only; `--log-level INFO`
also logs the samples it receives and the errors of each stream.

## Calibration

`calibrate.py` finds the camera's lens values (intrinsics) and its pose in the LiDAR frame (extrinsics) from `.pbscan`
recordings of a printed board. It runs on any computer with the recordings; the sensors are not needed.

```bash
uv run calibrate.py ~/recordings     # the page is at http://localhost:8082
```

**1. Print the board.** Download it on the page, or `uv run calibrate.py --make-board board.pdf`. It is a ChArUco board
for A4. Print it at 100 %, not fitted to the page, on matte paper. Measure a square and enter that size if it is not
38 mm: an error there goes straight into the distances. Glue it onto something rigid and flat to 0.3 mm (MDF, acrylic,
the glass of a frame), not onto canvas or cardboard: a bow of 1 mm costs 17 mm and 8 px. The middle of a larger flat
panel is better, since the LiDAR can use all of it: enter the panel's size. Leave it at 0 if the sheet is in a recess.

**2. Record** with `remote_recorder` and the camera pipeline of normal use. Another size, crop, focus or flip needs
another calibration. Keep one recording running and hold the board, or the rig, still for about 3 s in each pose:

- About 15 poses 0.7 to 1.1 m away (farther off, a real camera smears the markers), tilted by 30 to 40 degrees, each
  time in another direction. The tilts matter more than the places: they are what determines the pose.
- In these, the board is in the upper two thirds of the image: a level Mid360 sees only 7 degrees below its horizon.
- About 6 more at the edges and in the corners of the image, the lower ones too. The LiDAR need not see the board
  there: they are for the lens.
- Keep hands off the front of the board, and keep it at least 0.3 m in front of walls.

**3. Calibrate.** Pick the recordings and press the button. If the camera does not look along the LiDAR's +x, set a
first guess under "Options"; it may be off by about 5 degrees and 10 cm. The result is there as
`camera_calibration.json` and as the `camera_calibration` block of mslam. mslam's camera has no lens distortion, so its
block holds the closest pinhole, and the page tells how far that is off. `time_offset_ms` is not estimated, because
nothing moves during a hold: the block repeats the value from "Options".

**4. Check** the points drawn into the images, also of other recordings and with a calibration opened from a file. While
the rig moves the points do not fit exactly, as they are not deskewed.

Without the page: `uv run calibrate.py --no-ui run.pbscan -o camera_calibration.json --overlays out/`. See `--help`.

How it works (`calibration/`):

- A hold is a time in which the board's corners stay within 12 px in the image, about 1 cm at 1 m. Within that, both
  sensors see the mean pose. Scans and frames are paired by their
  order in the file, with 0.3 s left out at both ends, so the clocks need not agree.
- The camera gives the board's plane in each hold, and the LiDAR points of the board must lie on it. Only the plane is
  used, not the pattern or the edges. The points are cut out again with each better pose.
- The uncertainties come from leaving out one hold at a time, lens included (jackknife). The one in pixels says most,
  because errors of lens and pose partly cancel there.

In mslam's simulator (A4 board, 22 holds, 2 cm range noise, four different sets of poses) the result was within 0.3
degrees, 5 mm and 3 px (rms, 2 m away) of the truth. It has no motion blur, no lens distortion and no range bias.

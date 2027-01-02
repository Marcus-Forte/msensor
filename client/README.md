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

`calibrate.py` finds the camera's lens values (intrinsics) and its pose in the LiDAR frame (extrinsics) with a printed
board, live: it streams from a running msensor server, asks for one pose of the board after the other, takes each hold by
itself and says when the result is good.

```bash
uv run calibrate.py --server <sensor-host>:50051     # the page is at http://localhost:8082
```

It reads no files. To calibrate from a recording, serve it with `playback_publisher -f run.pbscan` and connect to that.

**1. Print the board.** Download it on the page, or `uv run calibrate.py --make-board board.pdf`. It is a ChArUco board
for A4. Print it at 100 %, not fitted to the page, on matte paper. Measure a square and enter that size if it is not
38 mm: an error there goes straight into the distances. Glue it onto something rigid and flat to 0.3 mm (MDF, acrylic,
the glass of a frame), not onto canvas or cardboard: a bow of 1 mm costs 17 mm and 8 px. The middle of a larger flat
panel is better, since the LiDAR can use all of it: enter the panel's size. Leave it at 0 if the sheet is in a recess.

**2. Start.** The sensors must stay where they are, and the camera pipeline must be the one of normal use: another size,
crop, focus or flip needs another calibration. If the camera does not look along the LiDAR's +x, set a first guess under
"Options"; it may be off by about 5 degrees and 10 cm. Press "Start" and stand where you can see the page while you hold
the board to the camera, with your hands off its front and at least 0.3 m in front of walls. The picture is mirrored.

- Bring the board into the blue outline and follow the words, which are also spoken where the system has `say` or
  `spd-say`. The bar fills up in 2 s while the board is still, then comes the next pose.
- Any new pose counts, also one that was not asked for. A pose that is not possible is skipped after 25 s. The tilts
  matter more than the places: they are what determines the pose.
- "3. Result" says whether more holds are needed, about how many, and what is missing. There is a first result after 6
  holds or a few more. It is enough when it is certain to 4 px and 10 mm, from at least 12 holds that both sensors saw,
  with all tilts and 40 % of the image: usually after about 17 to 27. Until then the page asks for more.
- "Stop" keeps the holds, and "Start" goes on with them, also with other options or another size of the squares.
  "Drop the last hold" and "Reset" (back to the beginning) work at any time.

**3. Check by eye**, under "4. View", while it runs or after "Stop". The guide waits meanwhile. "Show" offers:

- "Live: image + LiDAR points": the live image with the LiDAR's points in it, red near and blue far. Their edges must lie
  on the edges in the image. While something moves they do not fit exactly.
- "Hold: image + LiDAR points": the same for a hold. Go through them with "Previous" and "Next", and zoom in on the board.
- "Hold: 3D": both sensors' frames, the image in front of the camera, and the scans in the colours of that image. The
  board's pattern is where the camera sees it, the orange points are where the LiDAR does. Click a board to choose it.

All of them use the newest result. Without one they use the first guess, or a calibration opened from a file.

**4. Download the result.** The holds are not saved. It is there as `camera_calibration.json` and as the
`camera_calibration` block of mslam. mslam's camera has no lens distortion, so its block holds the closest pinhole, and
the page tells how far that is off. `time_offset_ms` is not estimated, because nothing moves during a hold: the block
repeats the value from "Options".

How it works (`calibration/`: `sensors.py` streams, `guide.py` decides what to ask for, `pipeline.py` calibrates,
`live.py` joins them, `page.py` shows them):

- A hold is a time in which the board's corners stay within 12 px in the image, about 1 cm at 1 m. Within that, both
  sensors see the mean pose. Scans and frames are paired by the order in which they come in, with 0.3 s left out at both
  ends, so the clocks need not agree.
- The camera gives the board's plane in each hold, and the LiDAR points of the board must lie on it. Only the plane is
  used, not the pattern or the edges. The points are cut out again with each better pose.
- The uncertainties come from leaving out one hold at a time, lens included (jackknife). The one in pixels says most,
  because errors of lens and pose partly cancel there.

In mslam's simulator (A4 board, 22 holds, 2 cm range noise, four different sets of poses) the result was within 0.3
degrees, 5 mm and 3 px (rms, 2 m away) of the truth. It has no motion blur, no lens distortion and no range bias.

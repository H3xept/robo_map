# PRD: live position map (milestone 2)

Status: built 2026-12-05. Written 2026-12-04 23:00 CST as a handoff, reviewed and revised 2026-12-05 before the build. Section 9 lists what the review changed. Results of the acceptance tests are in `docs/live-map-summary.html`.

## 1. Goal

A browser page on Leo's Mac shows the venue floor plan from above. One dot per camera moves on the plan as the camera moves through the venue. The first camera is one MaixCAM2 board that Leo carries by hand. Later the cameras sit on robots.

Leo's words for step 1: "the MaixCAM2 sends a picture, and a dot moves on the map".

## 2. What already exists (measured, do not rebuild)

The offline version works. A 3D map of the venue exists, and a batch tool finds the position of a camera picture on that map.

| Fact | Value |
|---|---|
| Map | COLMAP sparse model: 1,552 iPhone frames, 241,249 points, built from two walks (`loop1`, `loop2`) |
| Map location | Halo computer, `~/venue-loc/m1/out/model` (model), `out/map.db` (features, 1 GB), `out/floor.json` (transform to metres) |
| Batch locate tool | `m1/tools/pipeline.py locate`, function `cmd_locate` at lines 496-576 |
| Accuracy, MaixCAM2 (never in the map) | 12 of 13 visits of a taped floor point within 1 m; typical error 0.1 m to 0.5 m |
| Fix rate, MaixCAM2 | 472 of 512 pictures got a position (a fix = at least 30 inliers) |
| Batch speed | 512 pictures against 388 map frames in 531 s on the loaded Halo, so about 1 s per picture |
| MaixCAM2 focal length | 739 px at 1280 x 720, estimated by the tool from 451 pictures (start value 1536 px) |

Known map errors. Report them honestly, do not hide them:
- Near taped point 8 the map is wrong by about 1.9 m (the part from `loop1` and the part from `loop2` disagree).
- The top part of the plan (taped points 9 to 12) sits a few metres off the floor plan drawing. Positions repeat well there, but the dot can appear outside the top wall.

WiFi was measured and rejected: WiFi alone gives 8.5 m median error, because most access points are phone hotspots that move. Do not build a WiFi layer.

### Files to read first

- `m1/tools/pipeline.py`: `extract` (28), `match_pairs` (38), `load_model` (171), `to_floor` (490), `cmd_locate` (496-576), `render` (586).
- `m1/tools/maixcam_record.py` and `maixcam_record.sh`: working example of camera capture on the board and of the connection from the Mac to the board.
- `m1/tools/view3d.py`: working example of a self-contained HTML page that draws the plan walls and the taped points.
- `m1/out/report-walk-b.html` and `m1/out/map-walk-b.png`: the offline result that the live system must reproduce.

### Data contracts that exist

- `floor.json` keys: `rotation` (3x3), `scale`, `offset` (3), `stops` (list of `{point, xy}`; the 12 taped points in plan metres), `plan` (`file` = path of the floor plan relative to the root).
- Model coordinates to plan metres: `metres = scale * rotation @ xyz + offset`; use the first two values. `to_floor` does this.
- `m1/venue-model/plan.json`: key `walls` = line segments, reshape to rows of `x1, y1, x2, y2` in plan metres. The plan covers about 0 to 50 m in x and 0 to 40 m in y.
- Batch fixes file `out/fixes-walk-b_frames_maixcam.csv`: columns `name,frame,matches,inliers,x,y,z`. `x,y,z` are model coordinates, empty when the picture has no position. Picture `n` was taken `(n - 1) / 2` seconds after the start.
- Replay data: `m1/walk-b/frames/maixcam/00001.jpg` to `01024.jpg` (Mac and Halo), 2 pictures per second, 1280 x 720.

## 3. Machines and access

| Machine | Role | Access |
|---|---|---|
| Mac (Leo's laptop) | Runs the page and the relay | Working directory `/Users/leo/Desktop/experiments/openclaw-hackathon/network` |
| MaixCAM2 board `maixcam2-fef5` | Camera | USB cable to the Mac, address `10.15.125.1`, user `root`, password `sipeed` (the public default). Python 3 with the `maix` package. No battery: the Mac powers it. |
| Halo (`amd-halo`) | Holds the map, finds positions | `ssh pablo@192.168.117.117`. The Mac logs in with its ssh key (checked 2026-12-05), so no password is needed. Python environment `~/venue-loc/.venv` (Python 3.13, pycolmap 4.2.1). |

Halo limits:
- 32 processor threads, no CUDA in pycolmap, no NVIDIA tools. All matching runs on the processor.
- Other hackathon teams share the Halo. The load was 30 to 98 during the evening. Leave their programs alone.
- COLMAP prints many log lines that start with `I2026` or `W2026`. Filter them.

The Mac carries the board during a walk, so the Mac must stay on the venue WiFi to reach the Halo.

## 4. Requirements

1. **One command starts everything.** Leo runs one command on the Mac. The command starts the camera, the Halo service and the page, and prints the page address.
2. **Position update.** The page shows a new position at least every 2 seconds while the camera sees the venue.
3. **Delay.** The median time from picture to dot is 3 seconds or less.
4. **Accuracy.** The live position agrees with the batch tool (section 6, test 1).
5. **No position.** When a picture gets no position, the dot stays at the last position, changes to grey, and the page shows the age of the last position in seconds.
6. **Page content.** Floor plan walls, the 12 taped points with their numbers, the dot, and a trail of the last 60 seconds.
7. **Several cameras.** Each picture carries a camera name. The page draws one dot per camera name. Only one camera must be tested.
8. **New camera without setup.** The service estimates the focal length of a new camera from its first pictures, as `cmd_locate` does, and then keeps the value. No calibration step for the user.
9. **Stop.** Ctrl-C on the Mac stops the camera program on the board and the service on the Halo. No process stays behind.

## 5. Design

Three parts. The interfaces below are the contract; the inside of each part is free.

```mermaid
flowchart LR
  board[MaixCAM2: live_camera.py] -->|JPEG stream on ssh stdout, USB network| relay[Mac: live.py relay + page server]
  replay[Replay: walk-B pictures] -->|POST /api/picture| relay
  relay -->|one picture at a time, ssh stdin| halo[Halo: live_service.py]
  halo -->|answer, ssh stdout| relay
  relay -->|Server-Sent Events| page[Browser page, 127.0.0.1 only]
```

**Halo service** (`m1/tools/live_service.py`). A long-running Python process. It loads the model, `floor.json` and the map features once, then answers one picture at a time.
- Request: camera name, JPEG bytes.
- Answer: `{camera, x, y, inliers, fix: true|false, seconds}` with `x, y` in plan metres, plus `heading_deg`, `focal`, `focal_state` and `searched` (number of map frames matched).
- `heading_deg` (added 2026-12-05 for the claw controller): the direction of the camera's optical axis, projected on the floor, in plan coordinates. 0 = plan +x, 90 = plan +y, range -180 to 180. On the page, which draws +y upwards, positive angles turn counter-clockwise. Null when `x` and `y` are null. Like `x` and `y`, it is trustworthy only when `fix` is true. `GET /api/state` on the relay returns the answers unchanged, so each answer there carries `heading_deg` too.
- Transport: the relay starts the service with `ssh` and talks to it over the standard input and output of that ssh session. Each message is a 4-byte length, then JSON; a request adds the JPEG bytes. The service sends a `hello` message with the walls, the taped points and the floor transform when it has loaded the map.
- Why not a port forward: a fixed port on a shared Halo can clash with other teams, and a left-over service keeps the port busy. Without a port, nothing on the Halo listens, and the service ends when the ssh session ends (requirement 9). The service moves C++ log output to standard error, so log lines cannot corrupt the answers.
- Working copy: at start the service copies `map.db` to `/dev/shm/venue-live` (memory, 0.5 s) and deletes the copy when it stops. It never writes into `m1/out`.
- Focal length (requirement 8), per camera name and picture size, with the rules of `cmd_locate`: an estimate counts when a free-focal pose has at least 50 inliers. Before 5 estimates exist, each picture gets its own focal length. From 5 estimates on, the service uses the median of all estimates so far. The median never freezes, because estimates from more places make it better (section 9, found during the build). The service saves the newest 1,000 estimates in `~/venue-loc/live/cameras.json`, and a restart continues from them. The page shows `learning` until 100 estimates, then `known`. The replay starts its camera without saved estimates (`--forget-camera`), so test 1 always measures a new camera.

**Mac relay** (`m1/tools/live.py`). Receives pictures from the board and from the replay, sends them to the Halo service, keeps the answers of the last 60 s, and serves the page.
- Newest picture wins: the relay keeps only the newest waiting picture per camera and has one picture at a time at the Halo. A queue would grow without limit whenever the Halo is slower than the camera.
- With several cameras, the camera whose picture waited longest goes next.
- The page server listens on 127.0.0.1 only, because the Mac sits on the shared venue WiFi.
- The page gets answers pushed through Server-Sent Events (one long HTTP response), so no polling delay is added.
- `--record` (added 2026-12-05, after a live walk lost its fix often): the relay also writes every picture that went to the Halo and its answer to `m1/out/live-<camera>-<time>/` (`live-00001.jpg`, … and `answers.csv`). At Ctrl-C it prints the share of pictures with a fix and the longest time without a fix. A recording is about 10 MB per minute, so it is off by default.

**Page** (`m1/tools/live_page.html`). One self-contained HTML file with SVG. It draws the walls and the taped points like `view3d.py`, but flat.

### Speed of one picture (measured 2026-12-05, Halo load 4 to 11)

The handoff estimated about 1 s per picture from the batch run. That number was the batch throughput over 32 threads, not the time of one picture. Measurements:

| Path | Time per picture | Result |
|---|---|---|
| In-memory matcher of pycolmap 4.2.1 (`FeatureMatcher.match`) | about 1 s per map frame, threads do not help (it holds the Python lock) | Not usable: 388 frames would take about 400 s |
| In-memory feature extractor | 0.35 s | Same keypoints and descriptors as the batch database (picture 1: 5,500 of 5,500 identical) |
| Batch functions `extract` and `match_pairs` on a memory copy of `map.db` | 1.6 to 2.4 s for 388 frames; 0.8 to 1.2 s for 100 frames; 0.5 to 0.9 s for 40 frames | Positions agree with the batch tool to about 0.01 model units (about 0.03 m) on 6 pictures |
| Closing a `pycolmap.Database` after the service deletes the rows of one picture (found during the build) | about 1.0 s per picture | The service deletes the rows with plain SQL (1 ms). One picture then takes 0.5 s with 40 frames and about 1.9 s with 388 frames |

Decision: the service uses the batch functions on the memory copy, so the live path runs the same code as the batch tool. 1.6 to 2.4 s for all 388 frames on a nearly idle Halo is too close to the 2 s limit, and the evening load was 30 to 98. So the service also uses the candidate list:
- Before the first fix, and after 3 pictures in a row without a fix: all 388 map frames.
- Otherwise: only the map frames within 8 m of the last fix (median 56 frames, 90 % of places have 78 or fewer).

### Camera side (`m1/tools/live_camera.py`, checked on the board 2026-12-05)

- The board sends JPEG pictures on the standard output of its ssh session: a 4-byte length, then the JPEG. No port on the board, and the program stops when the session ends. (The board's Python 3.13 has `http.server`, but a server would need a port and its own stop logic.)
- `image.to_jpeg(95)` takes about 20 ms and gives about 275 KB at 1280 x 720. `cam.read()` waits for the next frame (60 frames per second), so reading every frame costs no extra processor time.
- The board sends 2 pictures per second by default, the same rate and JPEG quality as walk B.
- The board starts the MiniCPM-V app (`/maixapp/apps/map_vision_cam2`) at boot. The live camera program still opens the camera next to that app (checked).
- The map has no ceiling views. On 2026-12-05 the board lay flat on the desk and saw the ceiling. Hold it upright at chest height, facing forward, as in walk B.

## 6. Acceptance tests

Run them in this order. Tests 1 to 3 need no person. `python3 m1/tools/live.py --replay walk-b/frames/maixcam` runs tests 1 and 2 and prints the result.

1. **Replay agrees with batch.** Send every second picture of `m1/walk-b/frames/maixcam` through the live path (relay to Halo service). Compare with `out/fixes-walk-b_frames_maixcam.csv`. The replay sends each picture when the answer to the previous one is back, so no picture is dropped. A picture has a position when it has at least 30 inliers. Distances are in plan metres, x and y only. Pass: of the pictures that have a position in both, at least 90 % differ by less than 0.3 m, and the live path finds a position for at least 85 % of the pictures.
2. **Delay.** In the same replay, the median service time per picture is 2 seconds or less and the median picture-to-dot time is 3 seconds or less. Report the 90 % value too. Picture-to-dot time: from the moment the relay receives the picture to the moment it publishes the answer to the page. The page also shows its own measured value (from receipt to drawing).
3. **Page.** Open the page in a browser during the replay. Confirm by screenshot: walls, 12 numbered points, a moving dot, a trail, and a grey dot with an age during a stretch without positions (pictures 225 to 259 of walk B have no position in the batch result; that is 17 seconds).
4. **Live walk.** Leo walks to 4 taped points with the board held upright and facing forward. Pass: the dot is within 1 m of each point. Point 8 is allowed to fail (known map error).
5. **Stop.** After Ctrl-C, no camera program runs on the board and no service runs on the Halo. `live.py` checks both after Ctrl-C and prints the result.

## 7. Out of scope

- WiFi positioning and beacons (measured, rejected, see section 2).
- A new map, a map from all three walks (needs more than 2 hours on the Halo), and the repair near point 8.
- A dense 3D view (dense reconstruction or Gaussian splatting).
- Robots, MuJoCo and OpenClaw integration. This milestone uses a hand-carried camera.
- Cameras that reach the system over WiFi. The MaixCAM2 uses the USB cable.

## 8. Working rules

- Leo is a beginner in this field and gets overloaded by long answers. Write short, plain sentences. Expand each acronym. Label every estimate as an estimate. Never report a check that you did not run.
- Do not commit unless Leo asks.
- Add a test only when it defends an observable behaviour. The acceptance tests above are the checks.
- A backup of the current map is on the Halo in `~/venue-loc/backup-2136`. Never write into `~/venue-loc/m1/out/model`.
- A second map from the third walk alone is in `~/venue-loc/m1c` (815 of 916 frames, 7 pieces). It is worse than the current map. Ignore it.

## 9. Review changes (2026-12-05)

| Finding in the handoff | Change |
|---|---|
| The "1 s per picture" estimate was the batch throughput, not the time of one picture | Measured one picture (section 5). Full search takes 1.6 to 2.4 s, so the candidate list is built, not skipped |
| "Use an in-memory path if one exists": pycolmap 4.2.1 has one, but its matcher takes about 1 s per frame pair | The service runs the batch functions on a memory copy of `map.db`. Same code path as the batch tool, so test 1 compares like with like |
| A port forward to a fixed port on a shared machine can clash, and a left-over service blocks the next start | ssh standard input and output, no port at all. The service ends with the ssh session |
| Requirement 8 did not say what happens before enough focal estimates exist | Per-picture focal length until 5 estimates, then the median of all estimates, saved for the next start. The review froze the median after 30 estimates; the build removed the freeze (below) |
| A replay at camera speed against a slower Halo builds a queue; dropping pictures breaks test 1 | Live camera: newest picture wins. Replay: next picture after the previous answer |
| "Picture-to-dot" had no measuring point | Relay receipt to publish, measured by the replay; the page shows receipt to drawing |
| The page server on the venue WiFi would be open to everyone there | The page server listens on 127.0.0.1 only |
| C++ libraries on the board and on the Halo print to standard output | Both programs move standard output to standard error before the libraries load |
| `pkill -f name` over ssh also matches the ssh command itself and kills it (seen during the review) | Checks use the pattern `[l]ive_service.py`, which does not match its own command line |
| The board saw the ceiling during the review | Test 4 says how to hold the board |

### Found during the build (2026-12-05)

| Finding | Change |
|---|---|
| Closing a `pycolmap.Database` after a write costs about 1 s, so one picture took 1.5 s instead of 0.5 s | Plain SQL deletes the rows of the located picture and empties the match tables |
| The median frozen after 30 estimates was 767 px. The batch tool used 739 px, the median of 451 estimates from the whole walk. With 767 px the first replay failed test 1: 73.5 % of the positions within 0.3 m (median difference 0.21 m) | The median keeps learning. An experiment on the Halo separated the two causes: with 739 px given, 98.5 % agree (median 0.004 m), so the candidate list costs no accuracy; with a median that keeps learning, 93.2 % agree |

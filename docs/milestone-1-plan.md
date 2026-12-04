# Milestone 1: walk and check

Status: **requirements locked on 2026-12-04.** Two points are still open: which part of building C2 the hackathon uses, and which MaixCAM2 on the network is yours. See "Still open" below.

Deadline: **8 hours** from 2026-12-04 16:07, so about 00:07 on 2026-12-05 (local time).

## The question this milestone answers

Can a camera, carried through the venue, be placed on a map from above reliably enough to draw a dot per robot?

People act as the robots. Nothing is live. You record videos and WiFi scans first. The AMD Halo processes the recordings afterwards.

## Locked requirements

| Topic | Requirement |
|---|---|
| Result | Milestone 1 is the minimum result within 8 hours. The deadline is about 00:07 on 2026-12-05 (local time). |
| Layers | One walk collects the camera data and the WiFi data together. The camera data is processed first. The WiFi data is processed after the camera layer passes. |
| First walk | The first walk happens now, with people present. A repeat in the empty venue happens only if the map breaks. |
| Cameras | The iPhone records the map walk (walk A). A MaixCAM2 is the second camera in the test walk (walk B). It tests a camera that the system has never seen. |
| Answer key | You visit the same taped point in walk A and again in walk B. The walk-B dot must be within 1 m of the walk-A dot at 8 of 10 points. The floor plan gives the map its metres. Two distances between taped points, measured with a tape measure, correct the parts of the map where the camera lost its track. |
| New camera | A new camera gets no setup. A 1-minute checkerboard calibration is the fallback for a camera that fails. |
| Camera heights | Camera heights range from 0.3 m to about 2 m (a camera on a shoulder). Walk A has three loops, one video each: camera at 0.3 m, 1.2 m and 2 m. The three loops take about 20 minutes of walking (estimate). The map is built from the 1.2 m loop first. The other two loops show how far the height can differ. That limit is not known yet. |
| Background picture | The background is a floor plan with walls, in metres. The plan is a horizontal cut at 1.5 m height through the 3D model of the venue (`github.com/superconcinnity/mushenzhen-model-viewer`). The cut is saved in `m1/venue-model/plan.json`. COLMAP is the program that turns many pictures into a cloud of 3D points. The program turns and scales the COLMAP map until two facts hold: the dots lie on the walls of the plan, and the walk passes through no wall. This plan replaces the outline of building C2 from OpenStreetMap (`m1/c2-outline.json`). |
| Place | The venue only. No rehearsal space exists. You answered "2 to 4 rooms with a corridor". |
| Accuracy | A dot is correct when the dot is within 1 m of the true place. |
| Robots | The set is mixed. Some robots move and some stand still. Camera heights differ. |
| Halo | The Halo is reserved for you. Jobs run at any time. The robot programs that already run on the Halo stay untouched. |
| People | Two people do the walks. |

### Still open

- Which part of building C2 the hackathon uses.
- Which MaixCAM2 on the network is yours. Two names are visible: `maixcam2-943c` and `maixcam2-943c-4`.

## What the 8-hour deadline changes

- The iPhone records the map walk. The MaixCAM2 records the test walk as the second camera.
- Recording WiFi is in. The same walk records the camera data and the WiFi data together.
- Processing WiFi comes after the camera layer passes.
- The answer key is simpler: the same taped point, visited in walk A and again in walk B.
- Lens calibration is dropped. The software estimates the lens from each picture.
- The walk does not wait for a floor plan.

## Pass criteria

| Layer | Pass | Stretch |
|---|---|---|
| Camera fix | At 8 of 10 taped points, the walk-B dot is within 1 m of the walk-A dot | 8 of 10 within 0.5 m |
| New camera | The same pass line holds for the MaixCAM2, a camera that the system has never seen | none |
| Wrong fixes | Counted and listed. No threshold. | none |
| WiFi | 8 of 10 taped points in the correct zone. A zone is one room or one corridor section. The WiFi layer is judged after the camera layer passes. | none |

A "wrong fix" is a camera fix that is more than 3 m off but has many matches. If the camera layer fails, the backup is AprilTags (printed square markers) on the walls.

## Out of scope

- Live dots on a screen (milestone 2).
- Robots, motors, OpenClaw, MuJoCo (milestone 3).
- Own beacons and distance ranging between ESP32-S3 boards.

## Kit

| Item | Use |
|---|---|
| iPhone | Records walk A (three loops) and walk B |
| MaixCAM2 | Second camera in walk B. Tests a camera that the system has never seen. |
| ESP32-S3 board on a USB (Universal Serial Bus) cable, with the Mac | Records the WiFi scans. The Mac also receives the videos and sends frames to the Halo. |
| 10 paper sheets with large numbers, tape | Mark the floor points |
| Tape measure | Measures 2 distances between taped points. The distances set the metres of the map. |
| AMD Halo | Builds the map and locates the test frames |

## WiFi sensor (checked 2026-12-04)

- The sensor is an ESP32-S3 board on a USB cable. The board runs MicroPython.
- The board had a factory light demo on it. Nothing on the board was changed.
- The scan program runs from the board's memory. The light demo returns when the program stops.
- A backup of the two files on the board is in `m1/esp32-backup/`.
- The Mac program `m1/tools/wifi_log.py` saves the scans with Mac clock times to `m1/<walk>/wifi-<time>.csv`.
- Command: `uv run m1/tools/wifi_log.py walk-a`. Ctrl-C stops it.
- A test gave one scan about every 2.2 s. Each scan saw 12 to 18 access points, on the 2.4 GHz band only.
- Several access points are phone hotspots, for example one named "Xiaomi 15 Pro". Phones move, so the processing removes those.
- The Mac alone is a weak sensor. Its own scan gives network names but no access point addresses.
- Someone carries the open Mac with the board during the walk and stays near the camera. A closed Mac stops the scans.
- Clock match: each video starts with 3 seconds of the Mac screen. The screen shows the clock of the scan program.

## Steps

### 0. Prepare (about 15 minutes, estimate)

1. Tape the 10 numbered sheets on the floor. Spread the sheets over the whole area. Put each sheet at a column, a door edge or a wall corner. A floor plan can then be added later without a new walk.
2. Measure 2 distances with the tape measure: point 1 to point 2, and one long distance, for example point 1 to point 6. Write the distances down.

### 1. Walk A: build the map

One person films. The other person carries the open Mac with the board and stays near the camera.

1. Start the scan program on the Mac: `uv run m1/tools/wifi_log.py walk-a`.
2. Start the iPhone video: landscape, main lens (1×), 1080p. Film the Mac screen for 3 seconds.
3. Walk one slow loop through the whole area. Walk at about half the normal speed.
4. Stop for 5 s on each taped point. Say the number of the point aloud.
5. Keep walls and furniture in the picture. Turn slowly.
6. End where you started, and walk the first 5 m again.
7. Repeat steps 2 to 6 for each height. You record three loops, one video each: camera at 0.3 m, 1.2 m and 2 m.
8. Stop the scan program with Ctrl-C.
9. Send the three videos to the Mac by AirDrop. Put the videos in `m1/walk-a/`.

### 2. Process walk A on the Halo

1. The Mac extracts about 2 frames per second.
2. COLMAP builds the map on the Halo from the 1.2 m loop first.
3. The 2 measured distances set the metres. The camera path sets the floor direction.
4. You get the first picture: the map from above on the C2 outline, with the walk-A path and the 10 points.

### 3. Walk B: the test

1. Start the scan program on the Mac: `uv run m1/tools/wifi_log.py walk-b`.
2. Start each video with 3 seconds of the Mac screen.
3. Walk a different route, in the other direction.
4. Stop for 5 s on each taped point again. Say the number aloud.
5. Record walk B once with the iPhone and once with the MaixCAM2.
6. Stop the scan program with Ctrl-C.
7. Put the videos in `m1/walk-b/`.

### 4. Locate and report

1. The Halo locates each walk-B frame in the map.
2. One report page shows the walk-B dots on the map, the error at each taped point, and pass or fail.
3. After the camera layer passes, the WiFi data is processed and checked against the WiFi pass line.

## Time plan (estimate)

| Time | You | Assistant |
|---|---|---|
| 0:00 to 0:30 | Tape the points. Measure 2 distances. | Prepares the programs on the Halo |
| 0:30 to 1:00 | Record walk A: three loops, with the scan program running. Send the videos. | |
| 1:00 to 2:30 | Record walk B with the iPhone and the MaixCAM2 | Builds the map from the 1.2 m loop. Shows the map from above. |
| 2:30 to 4:00 | Check the map | Locates walk B. Writes the report. |
| 4:00 to 5:00 | Decide: pass, or repeat a walk | Processes the WiFi data if the camera layer passes |
| 5:00 to 8:00 | Reserve: a repeat in the empty venue if the map breaks, or the start of milestone 2 | |

## Data layout

```
m1/
  c2-outline.json    outer walls of building C2, from OpenStreetMap
  esp32-backup/      backup of the two files on the ESP32-S3 board
  tools/wifi_log.py  Mac program that saves the WiFi scans
  walk-a/            three videos of the map walk, wifi-*.csv
  walk-b/            videos of the test walk, one per camera, wifi-*.csv
  points.csv         point numbers and the 2 measured distances
  out/               map/, fixes.csv, report.html
```

The folder is also the test set for milestone 2.

## Halo status (checked 2026-12-04 over SSH)

- System: AMD Ryzen AI Developer Platform 1, 32 processor threads, 125 GB memory, 678 GB free disk.
- PyTorch 2.13.0 sees the Radeon 8060S with 94 GB of graphics memory.
- A small test network on a 1280×720 image took 64 ms on the graphics chip and 588 ms on the processor.
- Installed in `~/venue-loc` on the Halo: OpenCV 5.1.0, pycolmap 4.2.1, kornia 0.9.2, LightGlue. Nothing outside that folder changed.
- pycolmap has no graphics-chip support on the Halo. The map building runs on the 32 processor threads.
- pycolmap can estimate the lens of an unknown camera during the camera fix. This feature is the basis for "no setup for each camera".
- Measured: COLMAP's own picture method (SIFT) on the processor needs 0.35 s to prepare one 1280×720 picture and 0.25 s to compare two pictures. Milestone 1 uses this method.
- Measured: the faster matcher (LightGlue) fails on the graphics chip with a driver error, and needs 16 s for each picture pair on the processor. The plan does not use LightGlue.

## Risks

| Risk | Sign | Response |
|---|---|---|
| People fill the picture | COLMAP places only part of the frames | Aim the camera above the heads. Repeat walk A in the empty venue. |
| The map breaks into pieces | Two or more separate maps | Walk slower, add a second loop |
| Look-alike places | Fixes jump between two corridors | Count them. The WiFi layer handles them later. |
| Wide-angle lens on a robot camera | Fixes fail for that camera only | Calibrate that camera once with a checkerboard |
| Camera heights differ too much | Low robots fail to locate | Add the 0.3 m loop to the map |
| Furniture moves after walk A | Fixes get worse over the day | Repeat walk A before the demo |
| Phone hotspots in the WiFi data | Access points with phone names, for example "Xiaomi 15 Pro" | Remove access points whose name or address marks a phone. Keep access points seen in both walks. |

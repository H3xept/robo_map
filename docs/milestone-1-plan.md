# Milestone 1: walk and check

Status: **round 1 answered, round 2 open.** Eight questions in `milestone-1.html` remain. Each open point below shows the default that the plan assumes until you answer.

Deadline: **8 hours** from 2026-12-04 16:07.

## The question this milestone answers

Can a camera, carried through the venue, be placed on a map from above reliably enough to draw a dot per robot?

People act as the robots. Nothing is live. You record videos first. The AMD Halo processes the videos afterwards.

## Decided in round 1

| Topic | Decision |
|---|---|
| Place | The venue only. No rehearsal space exists. |
| Area | Hall C2 in the north district of OCT-LOFT, Shenzhen. You answered "2 to 4 rooms with a corridor". One venue listing says C2 is one hall of about 900 m² with a 6 m ceiling. The listing is not confirmed (Q8). |
| Map from above | The venue floor plan is the background when you find one. A web search found no plan of hall C2. Until a plan arrives, COLMAP builds the picture. COLMAP is the program that turns many pictures into a cloud of 3D points. The points, seen from above, show walls and furniture as grey dots. The recordings are the same for both backgrounds. |
| Accuracy | A dot is correct when the dot is within 1 m of the true place. |
| Robots | The set is mixed. Some robots move and some stand still. Camera heights differ. You measure the heights. |
| New cameras | A new camera must join quickly. The target is no setup for each camera. |
| Halo | The Halo is reserved for you. Jobs run at any time. The robot programs that already run on the Halo stay untouched. |
| People | Two people do the walks. |

## What the 8-hour deadline changes

- A phone records the videos by default. The MaixCAM2 recorder program is dropped from this milestone (Q4).
- The WiFi layer becomes a stretch goal (Q2). No ESP32-S3 board is connected to the Mac, and the Mac has no flashing tool.
- The answer key is simpler: the same taped point, visited in walk A and again in walk B (Q5).
- Lens calibration is dropped. The software estimates the lens from each picture (Q6).

## Pass criteria

| Layer | Pass | Stretch |
|---|---|---|
| Camera fix | At 8 of 10 taped points, the walk-B dot is within 1 m of the walk-A dot | 8 of 10 within 0.5 m |
| New camera | The same pass line holds for a second camera that the system has never seen | none |
| Wrong fixes | Counted and listed. No threshold. | none |
| WiFi (stretch) | 8 of 10 taped points in the correct zone | none |

A "wrong fix" is a camera fix that is more than 3 m off but has many matches. If the camera layer fails, the backup is AprilTags (printed square markers) on the walls.

## Out of scope

- Live dots on a screen (milestone 2).
- Robots, motors, OpenClaw, MuJoCo (milestone 3).
- Own beacons and distance ranging between ESP32-S3 boards.

## Kit

| Item | Use |
|---|---|
| Phone | Records walk A and walk B |
| Second camera | Records walk B again. Tests a camera that the system has never seen. |
| 10 paper sheets with large numbers, tape | Mark the floor points |
| Tape measure | Measures 2 distances between taped points. The distances set the metres of the map. |
| Mac | Receives the videos and sends frames to the Halo |
| AMD Halo | Builds the map and locates the test frames |

## Steps

### 0. Prepare (about 15 minutes)

1. Tape the 10 numbered sheets on the floor. Spread the sheets over the whole area. Put each sheet at a place that a floor plan shows: a column, a door edge or a wall corner. The floor plan can then be added later without a new walk.
2. Measure 2 distances with the tape measure: point 1 to point 2, and one long distance, for example point 1 to point 6. Write the distances down.

### 1. Walk A: build the map

1. Phone settings: landscape, main lens (1×), 1080p, 30 frames per second.
2. Walk one slow loop through the whole area. Walk at about half the normal speed.
3. Stop for 5 s on each taped point. Say the number of the point aloud.
4. Turn slowly. Keep walls and furniture in the picture, not the floor.
5. End where you started, and walk the first 5 m again.
6. Repeat the loop at the second height (Q7).
7. Send the videos to the Mac. Put the videos in `m1/walk-a/`.

### 2. Process walk A on the Halo

1. The Mac extracts about 2 frames per second.
2. COLMAP builds the map on the Halo.
3. The 2 measured distances set the metres. The camera path sets the floor direction.
4. You get the first picture: the map from above with the walk-A path and the 10 points.

### 3. Walk B: the test

1. Walk a different route, in the other direction.
2. Stop for 5 s on each taped point again. Say the number aloud.
3. Record walk B once with the phone and once with the second camera.
4. Put the videos in `m1/walk-b/`.

### 4. Locate and report

1. The Halo locates each walk-B frame in the map.
2. One report page shows the walk-B dots on the map, the error at each taped point, and pass or fail.

## Time plan (estimate)

| Time | You | Assistant |
|---|---|---|
| 0:00 to 0:30 | Answer round 2. Tape the points. | Prepares the programs on the Halo |
| 0:30 to 1:00 | Record walk A. Send the videos. | |
| 1:00 to 2:30 | Record walk B | Builds the map. Shows the map from above. |
| 2:30 to 4:00 | Check the map | Locates walk B. Writes the report. |
| 4:00 to 5:00 | Decide: pass, or repeat a walk | |
| 5:00 to 8:00 | Reserve: a repeat in the empty venue, the WiFi stretch, or the start of milestone 2 | |

## Data layout

```
m1/
  walk-a/    videos of the map walk
  walk-b/    videos of the test walk, one per camera
  points.csv point numbers and the 2 measured distances
  out/       map/, fixes.csv, report.html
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
- The MaixCAM2 does not answer on the network from the Mac.

## Risks

| Risk | Sign | Response |
|---|---|---|
| People fill the picture | COLMAP places only part of the frames | Aim the camera above the heads. Repeat walk A in the empty venue. |
| The map breaks into pieces | Two or more separate maps | Walk slower, add a second loop |
| Look-alike places | Fixes jump between two corridors | Count them. The WiFi layer handles them later. |
| Wide-angle lens on a robot camera | Fixes fail for that camera only | Calibrate that camera once with a checkerboard |
| Camera heights differ too much | Low robots fail to locate | Add the low walk to the map |
| Furniture moves after walk A | Fixes get worse over the day | Repeat walk A before the demo |

## Requirements to lock in round 2

| # | Question | Default until answered |
|---|---|---|
| Q1 | What must exist at the 8-hour mark? | Milestone 1 only |
| Q2 | Which layers are in the 8 hours? | Camera first. WiFi only with time left. |
| Q3 | Is the first recording now, with people present? | Yes. Repeat in the empty venue only if the map breaks. |
| Q4 | Which camera records the map walk? | A phone |
| Q5 | How is the 1 m checked? | The same taped point in walk A and walk B, plus 2 measured distances |
| Q6 | How much setup may a new camera need? | None. Calibration is the fallback. |
| Q7 | Which camera heights? | Two walks, low and high. The map uses one walk first. |
| Q8 | Does the walk wait for the floor plan? | No. Start with the COLMAP picture. Add the floor plan when you find one. |

# Architecture

robo_map answers one question: where is each camera, and so each person or robot that carries it, on the floor
plan of the venue? A dashboard shows the answer, and an OpenClaw agent reads it and commands the robots.

## The parts

```mermaid
flowchart LR
  subgraph Devices
    usb["MaixCAM2 on USB<br/>maixcam_stream.py"]
    wifi["MaixCAM2 on the body, WiFi<br/>maixcam_snapshot.py"]
    pi["Shoulder robot<br/>Orange Pi, camera on a gimbal"]
    arm["Robot arm<br/>arm_sidecar.py"]
    stick["Voice stick<br/>StickS3, stick_voice"]
  end
  subgraph Mac["Mac: the station (python3 -m robomap.station)"]
    inbox["inbox :8781, token<br/>POST /api/picture, /api/speech"]
    tracker["tracker<br/>newest picture, 60 s of answers"]
    fleet["fleet<br/>robots, tasks, STOP"]
    http["server :8780, loopback<br/>dashboard, /api, /mcp"]
    speech["speech service<br/>Parakeet, robomap/voice"]
  end
  subgraph Halo["Halo (AMD, Linux)"]
    loc1["locate service<br/>camera 1"]
    loc2["locate service<br/>camera 2"]
    map[("map: COLMAP model<br/>+ floor.json")]
  end
  usb -- "pictures, ssh" --> tracker
  wifi -- "snapshots + gravity, HTTP" --> inbox --> tracker
  pi -- "pictures, HTTP" --> inbox
  tracker <-- "picture / answer, ssh" --> loc1
  tracker <-- "picture / answer, ssh" --> loc2
  map --- loc1
  map --- loc2
  tracker --> fleet --> http
  pi -. "tracking state, ssh tunnel" .-> fleet
  fleet <-- "commands / reports, ssh" --> arm
  http --> browser["Dashboard<br/>2D map and 3D view"]
  http <-- "MCP tools" --> agent["OpenClaw agent<br/>Docker"]
  browser -- "speech" --> http
  stick -- "speech, WAV over WiFi" --> inbox --> speech
  http <-- "audio / text" --> speech
  http -. "Voice: text, wake hook" .-> agent
```

| Part | Runs on | Code | Job |
|---|---|---|---|
| Station | Mac | `robomap/station/` | One process. Takes pictures, asks the locate services, keeps the positions, serves the dashboard and the agent tools, talks to the robots. Python standard library only. |
| Locate service | Halo | `robomap/locator/` | Finds the position of one picture in the map. One process per camera. |
| Speech service | Mac | `robomap/voice/` | Turns the speech of a voice command into text with Parakeet. A child process of the station; needs parakeet-mlx and ffmpeg. |
| Map tools | Halo, Mac, fal.ai | `robomap/mapping/` | Build the map from a walk video, fit it to the floor plan, train the splat for the 3D view. Run by hand. |
| Device programs | MaixCAM2, Orange Pi, arm computer, StickS3 | `robomap/devices/` | Send pictures; move the arm; send speech. Each program is one file. |
| Agent | Docker on the Mac | `agent/` | OpenClaw Gateway with one chat agent. The agent calls the station tools. |

## From a picture to a dot

1. A camera takes a picture (1280 x 720 JPEG, 2 per second). A MaixCAM2 on the body sends a snapshot instead: the
   frame of each interval that its motion sensor found steadiest, with the direction of gravity, and the steps and
   turns of the wearer so far.
2. The picture reaches the station. A MaixCAM2 on the USB cable writes it to the ssh session that the station
   opened. Every other device sends it to the inbox with HTTP POST and the inbox token. The header
   `X-Snapshot-Age-Ms` dates the picture at its capture, `X-Gravity` carries the gravity, and `X-Odometry` the
   steps and turns.
3. The tracker keeps only the newest picture of each camera. A picture that still waits when the next one comes
   is dropped. So a slow locator makes the position less frequent, and never late.
4. The link of that camera (`station/locator.py`) sends the picture to its locate service over ssh, with the
   gravity and the body mount of the camera (`[camera.mount]`). The message format is in `robomap/wire.py`: a
   4-byte length, a JSON header, then the JPEG bytes.
5. The locate service extracts SIFT features, matches them against the map frames near the last fix of that
   camera, and solves the camera pose (`locator/localize.py`). `floor.json` turns the pose into plan metres and a
   heading. The answer has `fix` = true when the pose has at least 30 inliers. With gravity, the pose must also
   tilt the camera at most 25° away from it: a false match gives a pose that tilts the camera away. With a mount,
   `locator/mount.py` moves the position and the heading from the camera to the wearer.
6. With steps and turns, the link fuses the answer with them (`station/fusion.py`, next section).
7. The tracker keeps the answers of the last 60 s and the newest fix of each camera. It sends each answer to the
   dashboard pages as a server-sent event.

A position is "old" when its picture is more than 5 s old. The dashboard then draws the dot grey, and the agent
says the age.

### Fusing the IMU with the picture positions

A picture position is often good to some centimetres, but it has three faults. A false match puts it metres away
(walk B has one jump of 6 m in 471 fixes). A picture without enough features gives no position. A picture with
few inliers scatters by up to 0.8 m. The IMU of a worn MaixCAM2 covers all three, because it measures the motion
between two pictures.

The snapshot app counts the steps of the wearer from the vertical acceleration. It also sums the turn rate of the
gyroscope around gravity (the yaw). For each step it adds a unit vector towards the yaw of that moment. Each snapshot
carries these totals, so the station knows the path of the steps between any two pictures, also when the tracker
dropped the pictures between them:

```
X-Odometry: <run>,<steps>,<yaw_deg>,<sx>,<sy>       for example 9f3a01bc,412,-131.20,212.531,-87.004
```

`run` is a new random name at each start of the app; a new run starts every total at 0. `fusion.py` keeps one
Kalman filter per camera, with five numbers: the position of the wearer, the angle from the yaw of the board to
the plan, the step length, and the gyroscope bias.

```mermaid
flowchart LR
  steps["steps and yaw<br/>since the last picture"] --> predict["predict: move by<br/>step length x step path,<br/>turned by the angle"]
  predict --> gate{"picture fix within<br/>the uncertainty?"}
  gate -- yes --> correct["correct position,<br/>angle, step length, bias"]
  gate -- no --> refuse["refuse the fix:<br/>position from the steps"]
  correct --> answer["answer: fused pose,<br/>sigma_m"]
  refuse --> answer
```

- A picture fix moves the position towards it by its weight. A fix with many inliers weighs more (noise
  0.15 m + 12 m / inliers).
- The filter refuses a fix that lies outside 99.9 % of where the steps put the wearer: a false match. Three refused
  fixes in a row that agree with each other and with the steps between them start the filter again from them,
  because then the filter was wrong. A filter that started on a false match recovers so.
- A picture without a fix gets the position from the steps alone, for at most 10 s after the last fix and while the
  uncertainty stays under 1.5 m.
- The heading of the answer is the angle plus the yaw. So it follows the gyroscope between two fixes.
- After 30 s without a fix, or with a new run, the next fix starts the filter again.

A fused answer has `source` = `fused` (a picture fix went in) or `imu` (the steps alone), `sigma_m` (1 standard
deviation of the position), `step_m` (the learned step length), and `visual` (the pose that the locate service
found). `refused_fix` says why the filter refused the fix of the picture. The dashboard draws `sigma_m` as a dashed
ring around the dot. The steps assume a person who walks: set `fuse_imu = false` for a camera on a robot that rolls.
A camera without `X-Odometry` (on the USB cable, the shoulder robot) keeps the answers of its locate service.

On the simulated walk of tests/test_fusion.py (200 s; noise as on walk B; 5 % false matches 3 to 8 m away; 10 % of
the pictures without a fix), the fused position is off by 0.17 m (root mean square, the same for four seeds). The
picture fixes are off by 0.8 to 1.6 m, because of the false matches; without them, by 0.23 m. The fused track also
has a position for each picture without a fix.

### Why one locate service per camera

A locate service handles one picture at a time. With one service for all cameras, each camera would wait for
the pictures of the others. With one service each, the cameras do not wait for each other. A service also keeps
state per camera: the last fix (to search near it) and the focal length that it learned.

The services share the processor of the Halo, so they slow each other down. Measured with the replay of walk B
(1280 x 720 pictures, median time of the locate service per picture):

| Cameras at the same time | Time per picture | A position per camera every |
|---|---|---|
| 1 | 0.98 s | 1.0 s |
| 3 | 1.6 s | 1.7 s |

One shared service would give 3 cameras a position every 2.9 s (3 x 0.98 s).

Each service has a name (`--instance`, the camera name). Its memory copy of the map (`/dev/shm/venue-live-<name>`),
its process id file and its focal lengths (`~/venue-loc/live/<name>.json`) carry that name.

## People and robots

- A camera that no robot carries shows as a **person** with the camera name.
- The **shoulder robot** names its camera in `station.toml` (`[shoulder] camera`). The position of that camera
  is the position of the robot. The station also reads the tracking state of the robot from its own dashboard,
  through an ssh tunnel (`station/shoulder.py`). The station sends no command to this robot.
- A **camera robot** (`[[robot]]` in `station.toml`) carries a camera and takes no command. The position of
  its camera is the position of the robot. The station has no other link to it, so its link is its camera: the
  link is ok while the locator answers for a picture of that camera at least every 5 s
  (`station/camera_robot.py`).
- The **robot arm** stands in one place and has no position. The station runs `devices/arm_sidecar.py` on the
  arm computer over ssh. The sidecar holds the safety rules of the motors and ends a wave when the station is
  silent for 2 s.
- A **simulated robot** exists only in the station (`station/sim.py`). A person adds it on the dashboard
  (`POST /api/sim/add`). It walks on random paths when it has no task, and it takes `goto` (one setpoint) and
  `follow` (points in order). The station plans its way on a grid of the floor plan: cells of 0.15 m, free when
  no wall is within 0.2 m. A* finds the cells, then the robot goes straight to the farthest point that it sees.
  The robot gives its position to the tracker 4 times per second while it moves, as an answer with `"source": "sim"` under its
  own name. So the map, the trail, the 3D view and the agent show it like a camera position, without a new
  channel. The dashboard sends `goto` and `follow` through the same tools as the agent (`POST /api/command`), so
  STOP, the refusals and the event log work the same for both.

`station/agent_tools.py` holds this state (the fleet). The dashboard reads it at `GET /api/state`. The agent
reads the same state with the tool `get_state`, and commands with `wave`, `goto`, `follow`, `wait` and `stop`.
The tool list stays the same when a person adds a simulated robot, because the agent can read it only once.

STOP on the dashboard goes to the fleet directly, not through the agent. While STOP is pressed, the fleet
refuses every command.

## Voice commands

The dashboard records the speech while a person holds Talk, and sends it to `POST /api/speech`. The voice stick
(an M5Stack StickS3 with `devices/stick_voice`) records while a person holds its front button, and sends one WAV
file (16 kHz, mono) to the same path on the inbox, with the inbox token. The station gives the audio to the speech
service (`voice/transcriber.py`), which runs Parakeet. `station/voice.py` then acts on the text:

1. A text with the word "stop", "halt" or "freeze" stops every robot at once. This stop does not wait for the
   language model, and it works when the agent is down.
2. The station gives the text to the agent as `Voice: <text>`, through the wake hook of the Gateway
   (`/hooks/wake`). The agent reads it in its main session, the session of the web chat, as a chat message of
   the person. The agent answers in the chat.

The speech service is a child process because Parakeet needs MLX and ffmpeg, and the station uses the standard
library only. It talks in the frames of `wire.py`, like a locate service. It loads the model once, at the start
of the station (about 5 s). Then a 2 s command takes about 0.1 s on the M5 Max.

The station uses the wake hook, not the agent hook (`/hooks/agent`). The agent hook starts a turn without the
chat history, marks the text as untrusted outside content, and never returns the answer of the agent.

## The chat and the event log

The dashboard has a chat with the agent. The page sends each message to the station (`POST /api/chat`). The
station (`station/chat.py`) passes it to the chat completions endpoint of the Gateway (`/v1/chat/completions`)
with the Gateway token, and returns the answer of the agent. So the token never reaches the page. `agent/start.sh`
switches that endpoint on and gives the station the token. A station without the token shows the chat as off.

The station keeps an event log of the run in memory (`station/journal.py`, the newest 2000 events):

| Event | From → to | Written by |
|---|---|---|
| A chat message and its answer | person → agent, agent → person | `chat.py` |
| A voice command, and its text to the agent | person → station, station → agent | `voice.py` |
| A tool call of the agent, and a refusal with its reason | agent → station, station → agent | `Fleet.call` |
| A goto or follow from the map, and a refusal with its reason | dashboard → station, station → dashboard | `Fleet.call` |
| A simulated robot added or removed | dashboard → station | `Fleet.add_sim`, `Fleet.remove_sim` |
| STOP and Release | dashboard → station | `Fleet.press_stop`, `Fleet.release` |
| A wave, goto, follow or stop | station → robot | `Fleet.wave`, `Fleet.move`, `Fleet.halt` |
| The end of a task: done, stopped, replaced or failed | robot → station | `Fleet.end` |
| The report of a failed task to the agent | station → agent | `Fleet.end` |

The map page reads the log from its event stream (`GET /api/events?log=1`). The Log tab draws one timeline lane
per sender and per robot, and lists the events. The Chat tab shows the tool calls that the agent made for each
message. A read-only robot such as the shoulder robot gets no stop, so the log shows none for it.

## Network rules

- The server on port 8780 binds the loopback of the Mac only. It checks the `Host` header, and takes a command
  or a chat message only as `application/json`. So a web page of another site cannot reach it. Pictures
  (`image/jpeg`) and speech (`audio/...`) are the two exceptions: a page of another site cannot send these types
  without a preflight request, and the station refuses that request (it has no `OPTIONS` handler).
- The inbox on port 8781 starts when `station.toml` has a camera of the kind `push`, or `[voice]` and an inbox
  token. It takes two things, each with the inbox token: `POST /api/picture` for a camera name of `station.toml`,
  and `POST /api/speech` from a voice stick. Speech commands the robots, so the token must stay secret.
- The locate services open no network port. They talk over the ssh session and end with it.
- The agent container reaches the station tools at `host.docker.internal:8780/mcp`.

## Sessions and playback

`--record` writes a session to `data/sessions/<time>/`: `venue.json`, `answers.jsonl` and the pictures.
`--playback <session>` gives the recorded answers to the tracker with the recorded timing. The dashboard and the
agent then work without the Halo and without a camera. `venue/sample-session/` is one session in git (without
pictures): walk B of the MaixCAM2, located by the Halo.

## Folders

```
robomap/
  wire.py            message format between the station and the locate services
  station/           the station (Mac): __main__, settings, tracker, locator, fusion (the IMU and the pictures),
                     cameras, recording, acceptance, agent_tools, journal (the event log), chat (to the agent), arm,
                     motion (records the wave), motions/ (the recorded wave), shoulder, sim (the simulated robots),
                     camera_robot, voice, server, ssh, board (installs the snapshot app), web/ (the two dashboard pages)
  voice/             the speech service (Mac): transcriber.py (Parakeet)
  locator/           the locate service (Halo): service.py, localize.py, mount.py
  mapping/           map tools: pipeline, stitch, view3d, fal_remap, fal_splat, splat_clean, frames.sh
  devices/           programs for the MaixCAM2, the Orange Pi and the arm computer
agent/               OpenClaw Gateway: start.sh, compose.yml, AGENTS.md; state/ is not in git
venue/               floor.json (map to plan metres, taped points), plan.json (walls), sample-session/
data/                walks, frames, map builds, splats, sessions; not in git
tests/               unit tests; they need no hardware
docs/                this file, runbook.md, archive/ (old plans), research/ (notes with sources)
```

The data root on the Halo is `~/venue-loc/m1`. It keeps the name of the first milestone, because the map and the
image names in its database refer to it.

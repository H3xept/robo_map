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
    so101["SO-101 arm, USB<br/>so101_sidecar.py on the Mac"]
    gorino["Gorino M3<br/>Onboard Web Console"]
    stick["Voice stick<br/>StickS3, stick_voice"]
  end
  subgraph Mac["Mac: the station (python3 -m robomap.station)"]
    inbox["inbox :8781, token<br/>POST /api/picture, /api/speech, /api/stick"]
    tracker["tracker<br/>newest picture, 60 s of answers"]
    fleet["fleet<br/>robots, tasks, STOP"]
    http["server :8780, loopback<br/>dashboard, /api, /mcp"]
    speech["speech service<br/>Parakeet, robomap/voice"]
  end
  subgraph Locator["Mac: locate services (.venv-locator, Apple GPU)"]
    loc1["locate service<br/>camera 1"]
    loc2["locate service<br/>camera 2"]
    map[("map: COLMAP poses + SuperPoint points<br/>+ MegaLoc descriptors + floor.json")]
  end
  usb -- "pictures, ssh" --> tracker
  wifi -- "snapshots + gravity + IMU samples, HTTP" --> inbox --> tracker
  pi -- "pictures, HTTP" --> inbox
  tracker <-- "picture / answer, stdin / stdout" --> loc1
  tracker <-- "picture / answer, stdin / stdout" --> loc2
  map --- loc1
  map --- loc2
  tracker --> fleet --> http
  pi -. "tracking state, ssh tunnel" .-> fleet
  fleet <-- "commands / reports, ssh" --> arm
  fleet <-- "commands / reports, stdin / stdout" --> so101
  gorino -- "pictures, HTTPS" --> tracker
  fleet <-- "walk run, speed, heartbeat, HTTPS" --> gorino
  http --> browser["Dashboard<br/>2D map and 3D view"]
  http <-- "MCP tools" --> agent["OpenClaw agent<br/>Docker"]
  browser -- "speech" --> http
  stick -- "speech, WAV over WiFi" --> inbox --> speech
  stick -- "orientation, JSON over WiFi (IMU mode)" --> inbox --> fleet
  stick -. "or both over Bluetooth" .-> bridge["stick bridge<br/>voice/stick_bridge.py"] --> inbox
  http <-- "audio / text" --> speech
  http -. "chat, Voice: text, Station: reports, chat completions" .-> agent
```

| Part | Runs on | Code | Job |
|---|---|---|---|
| Station | Mac | `robomap/station/` | One process. Takes pictures, asks the locate services, keeps the positions, serves the dashboard and the agent tools, talks to the robots. Python standard library only. |
| Locate service | Mac (`.venv-locator`) | `robomap/locator/` | Finds the position of one picture in the map with SuperPoint, LightGlue and MegaLoc on the Apple GPU. One process per camera, a child of the station. |
| Speech service | Mac | `robomap/voice/` | Turns the speech of a voice command into text with Parakeet. A child process of the station; needs parakeet-mlx and ffmpeg. |
| Map tools | Mac, fal.ai | `robomap/mapping/` | Build the map from a walk video, fit it to the floor plan, give it the learned features, train the splat for the 3D view. The GPU steps run on fal.ai. Run by hand. |
| Device programs | MaixCAM2, Orange Pi, arm computer, StickS3 | `robomap/devices/` | Send pictures; move the arm; send speech. Each program is one file. |
| Agent | Docker on the Mac | `agent/` | OpenClaw Gateway with one chat agent. The agent calls the station tools. |

## From a picture to a dot

1. A camera takes a picture (1280 x 720 JPEG, 2 per second). A MaixCAM2 on the body sends a snapshot instead: the
   frame of each interval that its motion sensor found steadiest, with the direction of gravity and the IMU samples
   since the last snapshot (turn and shake, 10 per second).
2. The picture reaches the station. A MaixCAM2 on the USB cable writes it to the ssh session that the station
   opened. Every other device sends it to the inbox with HTTP POST and the inbox token. The header
   `X-Snapshot-Age-Ms` dates the picture at its capture, `X-Gravity` carries the gravity, and `X-Motion` carries
   the IMU samples.
3. The tracker keeps only the newest picture of each camera. A picture that still waits when the next one comes
   is dropped. So a slow locator makes the position less frequent, and never late.
4. The link of that camera (`station/locator.py`) sends the picture to its locate service on its standard input, with the
   gravity and the body mount of the camera (`[camera.mount]`). The message format is in `robomap/wire.py`: a
   4-byte length, a JSON header, then the JPEG bytes.
5. The locate service finds SuperPoint keypoints and a MegaLoc place descriptor of the picture (`locator/neural.py`).
   It picks the map frames with the most similar descriptor near the last fix of that camera (anywhere when the
   camera has no recent fix), matches the keypoints with LightGlue, and solves the camera pose
   (`locator/localize.py`). `floor.json` turns the pose into plan metres and a
   heading. The answer has `fix` = true when the pose has at least 30 inliers (`min_inliers` of the camera in
   `station.toml` changes the 30). After such a strong fix, a pose with 6 or more inliers that lies within 1.5 m
   of it and looks the same way is a fix too (`locator/keep.py`): a camera with a weak view keeps its fix.
   With gravity, the pose must also
   tilt the camera at most 25° away from it: a false match gives a pose that tilts the camera away. With a mount,
   `locator/mount.py` moves the position and the heading from the camera to the wearer.
6. The tracker keeps the answers of the last 60 s. A fix more than 1 m outside the walls of the venue is refused
   (`"refused": true`): no camera stands there. `station/steady.py` runs each other fix through a Kalman filter per
   camera: a fix far from the steady path is refused, and two refused fixes in a row that agree move the path to
   them. The newest steady position (`"steady"` of the answer) is the position of the camera for the dashboard, the
   agent and the robots. The tracker sends each answer to the dashboard pages as a server-sent event; the map draws
   a refused fix as a red cross, and it zooms to fit the floor and the taken positions only.
7. For a camera with IMU samples, `station/fusion.py` joins the fixes and the samples in an extended Kalman filter
   (EKF). The samples move the path between the fixes, and the filter refuses a fix that is far from the path. The
   tracker sends the fused path as a `fused` event. The dashboard draws it next to the path of the camera fixes.

A position is "old" when its picture is more than 5 s old. The dashboard then draws the dot grey, and the agent
says the age.

### Why one locate service per camera

A locate service handles one picture at a time. With one service for all cameras, each camera would wait for
the pictures of the others. With one service each, the cameras do not wait for each other. A service also keeps
the last fix of its camera, to search near it. The station gives each service the calibrated focal length of its
camera (`focal_px` in `station.toml`); the service does not change it.

The services share the GPU of the Mac (an M5 Max, through MPS), so they slow each other down. LightGlue takes most
of the time: about 53 ms for each of the 10 map frames that a picture is matched with. Measured with the replay of
walk B (1280 x 720 pictures, median time of the locate service per picture):

| Cameras at the same time | Time per picture | A position per camera every |
|---|---|---|
| 1 | 0.76 s | 0.8 s |
| 3 | 1.25 s | 1.3 s |

One shared service would give 3 cameras a position every 2.3 s (3 x 0.76 s). The replay of walk B gave a fix for
507 of 512 pictures, with a median of 728 inliers. The old SIFT service gave 471 fixes with a median of 162 inliers.
With `top_near = 5` the time drops to 0.44 s per picture, but more positions move away from the SIFT positions.

Each service has a name (`--instance`, the camera name). Its process id file (`<temp folder>/robomap-live/<name>.pid`)
carries that name.

## People and robots

- A camera that no robot carries shows as a **person** with the camera name.
- The **shoulder robot** names its camera in `station.toml` (`[shoulder] camera`). The position of that camera
  is the position of the robot. The station also reads the tracking state of the robot from its own dashboard,
  through an ssh tunnel (`station/shoulder.py`). The station sends no command to this robot.
- **Polybot** (`[polybot]`) uses a fixed SSH helper to send authenticated commands to its existing actuator
  owner. The maintained owner lives in `devices/polybot_tracker/`; installation deploys it on the Pi and keeps
  its signing key there. Face tracking is an in-memory, default-false mode. Disabled mode skips vision and
  autonomous performances, holds the calibrated boot home, and still serves explicit overrides. The MCP
  `face_tracking` tool changes the mode through authenticated actions 16/17; release/resume does not enable it.
  Fresh state carries the actual mode and calibrated home. Enable restores the prior behavioral loop, and every
  process restart returns to disabled idle. No second motor or eye owner is created.
  In **IMU mode** (`station/stick_imu.py`), the voice stick steers the gimbal: the stick posts its turn and
  elevation to `POST /api/stick` 10 times per second, and the fleet sends each new reading as a gimbal aim that
  holds 0.5 s. The `imu_mode` tool turns it on. `imu_mode` off, gimbal release or resume, face-tracking disable
  and STOP turn it off. A silent stick sends no aims, so the head returns to its selected mode.
- A **camera robot** (`[[robot]]` in `station.toml`) carries a camera and takes no command. The position of
  its camera is the position of the robot. The station has no other link to it, so its link is its camera: the
  link is ok while the locator answers for a picture of that camera at least every 5 s
  (`station/camera_robot.py`).
- **Gorino** (`[gorino]`) walks on two legs and has a camera in its head. The station is a client of the Onboard
  Web Console of the robot (`station/onboard.py`): it sends the same requests as the page of the Console. The
  Console gives the pictures of the camera, so the position of the robot comes from a locate service, as for
  every camera. The robot walks only inside a **walk run** of the Console (`station/gorino.py`). A person starts
  the walk run on the dashboard (`POST /api/gorino/run`): the robot stands and keeps its balance. Inside the walk
  run, one control thread sends the heartbeat and the speed (forward, and a turn rate) 10 times per second at
  most. `walk` sets one speed for some seconds. `walk_straight` and `walk_circle` also set one speed, and correct
  the turn with the heading of the camera, so the robot holds a heading or closes its circle. A walk by hand
  (`POST /api/gorino/drive`, the W, A, S, D keys of the dashboard) sets the speed of the held keys for 0.6 s; the
  dashboard renews it while a key is down. For `goto` and
  `follow`, the station plans the way as for a simulated robot, 0.5 m from the walls, and steers with the position
  of the camera: it turns the robot on the spot until the robot faces the next point, then it walks forward.
  Without a task, or without a position younger than 2.5 s, the speed is zero. The end of a walk run switches the
  motors of the robot off, so only
  three things end it: a person presses End walk run, the station stops, or the station lost the control of the
  run (the Console restarted, or the Console closed the session). The Console also ends the run when the
  heartbeat stops. A request without an answer has an unknown result, so the station never sends it again: it
  ends the run that it named.
- The **robot arm** stands in one place and has no position. The station runs `devices/arm_sidecar.py` on the
  arm computer over ssh. The arm waves, and it draws the graph of a function in the air: `station/graph.py` turns
  the formula into joint angles with the vendor model of the arm. The sidecar holds the safety rules of the motors
  (angle, speed and acceleration limits, a minimum height) and ends a motion when the station is silent for 2 s.
- The **SO-101 arm** also stands in one place. Its bus servo board is a serial port of the Mac, so the station runs
  `devices/so101_sidecar.py` on the Mac, with the same protocol as `arm_sidecar.py`. It only waves. The sidecar
  holds the safety rules: the calibrated range of each joint, speed and acceleration limits, and a check before
  the motors go on that no servo counts a hidden turn.
- A **simulated robot** exists only in the station (`station/sim.py`). A person adds it on the dashboard
  (`POST /api/sim/add`). It walks on random paths when it has no task, and it takes `goto` (one setpoint) and
  `follow` (points in order). The station plans its way on a grid of the floor plan: cells of 0.15 m, free when
  no wall is within 0.2 m. A* finds the cells, then the robot goes straight to the farthest point that it sees.
  The robot gives its position to the tracker 4 times per second while it moves, as an answer with `"source": "sim"` under its
  own name. So the map, the trail, the 3D view and the agent show it like a camera position, without a new
  channel. The dashboard sends `goto` and `follow` through the same tools as the agent (`POST /api/command`), so
  STOP, the refusals and the event log work the same for both.

`station/agent_tools.py` holds this state (the fleet). The dashboard reads it at `GET /api/state`. The agent
reads the same state with `get_state`, and commands with `wave`, `graph`, `goto`, `follow`, `walk`, `emotion`,
`gimbal`, `prompt`, `face_tracking`, `imu_mode`, `wait` and `stop`.
The tool list stays the same when a person adds a simulated robot, because the agent can read it only once.

A **simulated far end** stands in for a configured robot: the arm, the Polybot, the Gorino, the lamp or a
`[[robot]]`. The station adapter of the robot (`arm.py`, `polybot.py`, `gorino.py`, `lampos.py` and
`lamp_control.py`, `camera_robot.py`) runs unchanged. Only the far end changes: a local program or an in-process
server in `station/simulated/` answers in place of the ssh sidecar, the Onboard Console or the lamp kit. The
simulator of a robot that carries a camera (the Gorino, a `[[robot]]`) gives the positions of that camera with
`"source": "sim"`; the tracker (`Tracker.simulate`) then shows the camera as ready and drops the answers of its
real locator. `simulated = true` in a section of station.toml starts the robot on its simulator. The Simulated
switch on the dashboard (`POST /api/simulate`, `Fleet.simulate`) stops the running task, makes a new adapter for
the other side, starts its threads and closes the old adapter. `get_state` shows `simulated` for each robot.

STOP on the dashboard goes to the fleet directly, not through the agent. While STOP is pressed, the fleet
refuses new activity but permits safe releases, prompt cancellation and face-tracking disable. For Polybot,
STOP is not power-off: after an override it returns to its selected tracking mode. For Gorino, STOP is not
power-off either: the robot stands in its walk run and keeps its balance.

## Voice commands

The dashboard records the speech while a person holds Talk, and sends it to `POST /api/speech`. The voice stick
(an M5Stack StickS3 with `devices/stick_voice`) records while a person holds its front button, and sends one WAV
file (16 kHz, mono) to the same path on the inbox, with the inbox token. With `[stick]` in `station.toml`, the
stick uses Bluetooth Low Energy in place of WiFi: the station runs `voice/stick_bridge.py` (`station/stick_link.py`),
which connects to the stick, takes the speech as IMA ADPCM (a quarter of the WAV bytes) and the stick posts, and
posts both to the inbox for the stick. The station gives the audio to the speech
service (`voice/transcriber.py`), which runs Parakeet. `station/voice.py` then acts on the text:

1. A text that is only one stop word ("stop", "halt" or "freeze") stops every robot at once. This stop does not
   wait for the language model, and it works when the agent is down. A sentence with a stop word goes to the agent.
2. The station gives the text to the agent as `Voice: <text>`, in its conversation with the agent (see "The chat
   and the event log" below). The station attaches the state of the station to the message, the same that the tool
   `get_state` returns, at the moment that it sends the message: the agent starts the command with its first model
   call, and each model call takes 2 to 4 s. The agent does not wait for the end of a task in a voice command
   (`agent/AGENTS.md`), and the answer of each command has `robot_state`, the state of that robot after the call.
   The dashboard chat shows the message, without the state, and the answer.
3. The station collects the outcome of the command for the voice stick (`station/feedback.py`). The agent answers
   one message at a time, so each tool call of the agent between the start and the end of its answer to the voice
   command belongs to that command (`Fleet.call`). Each call other than `get_state` and `wait` is a step: accepted,
   or refused with the reason. A step that starts a task follows the task to done, failed, stopped or replaced.
   Without a step, the outcome is the answer of the agent. The answer of `/api/speech` gives the number of the
   command, and the stick asks for its outcome in its posts to `/api/stick` until the outcome is final.

A spoken function takes the same way. A person says "draw x squared from minus two to two". The agent turns the
words into the Python expression `x**2` and the range -2 to 2 (the rules are in `agent/AGENTS.md`), then calls
`graph`. The station checks the expression with its own parser (`station/graph.py`), so the agent cannot run
code on the station. The station also accepts `^`, `²` and `³`, because speech recognition can write them.

The speech service is a child process because Parakeet needs MLX and ffmpeg, and the station uses the standard
library only. It talks in the frames of `wire.py`, like a locate service. It loads the model once, at the start
of the station (about 5 s). Then a 2 s command takes about 0.1 s on the M5 Max.

Voice commands, chat messages and task reports share one conversation, so the agent can answer "do it again" or
"what did you just do?".

## The chat and the event log

The dashboard has a chat with the agent. The page sends each message to the station (`POST /api/chat`). The
station (`station/chat.py`) passes it to the chat completions endpoint of the Gateway (`/v1/chat/completions`)
with the Gateway token, and returns the answer of the agent. So the token never reaches the page. `agent/start.sh`
switches that endpoint on and gives the station the token. A station without the token shows the chat as off.

Voice commands and the reports of failed tasks take the same way, from a thread, one message at a time. Each
request starts a new agent session, with the newest 5 messages and their answers as text (`HISTORY_TURNS`). The
agent therefore reads a short history and no old tool results. A long history made each model call slower: 4 to
5 s at 140,000 tokens against about 2 s at 12,000. The OpenClaw Control UI does not show this conversation.

The station keeps an event log of the run in memory (`station/journal.py`, the newest 2000 events):

| Event | From → to | Written by |
|---|---|---|
| A chat message and its answer | person → agent, agent → person | `chat.py` |
| A voice command, and its text to the agent | person → station, person → agent | `voice.py`, `chat.py` |
| A tool call of the agent, and a refusal with its reason | agent → station, station → agent | `Fleet.call` |
| A goto or follow from the map, and a refusal with its reason | dashboard → station, station → dashboard | `Fleet.call` |
| A simulated robot added or removed | dashboard → station | `Fleet.add_sim`, `Fleet.remove_sim` |
| A robot linked to its simulator, or to the robot itself | dashboard → station | `Fleet.simulate` |
| STOP and Release | dashboard → station | `Fleet.press_stop`, `Fleet.release` |
| A wave, goto, follow or stop | station → robot | `Fleet.wave`, `Fleet.move`, `Fleet.halt` |
| The end of a task: done, stopped, replaced or failed | robot → station | `Fleet.end` |
| The report of a failed task to the agent | station → agent | `Fleet.end` |

The map page reads the log from its event stream (`GET /api/events?log=1`). The Log tab draws one timeline lane
per sender and per robot, and lists the events. The Chat tab shows the tool calls that the agent made for each
message. A read-only robot such as the shoulder robot gets no stop, so the log shows none for it.

## The live feeds

The Feeds tab of the dashboard shows the newest picture of each camera, with its age, the state of its locate
service and the last answer. The tracker keeps the newest picture of each camera (`Tracker.frame`), also after
the locator took it. For each picture it sends a `frame` event with the number and the capture time of the
picture, without the JPEG. The page then gets the picture with `GET /api/frame?camera=<name>`, only while the
Feeds tab shows. Each camera has at most one such request at a time, so a slow page skips pictures and never
falls behind. The 3D view ignores `frame` events.

The feed shows each picture that reaches the station: about 2 per second on the USB cable, one snapshot per
interval from a MaixCAM2 on WiFi. The playback of a session with pictures (`--record`) gives each picture to the
feed at the time of its answer. The sample session in git has no pictures, so its feed stays empty.

## Network rules

- The server on port 8780 binds the loopback of the Mac only. It checks the `Host` header, and takes a command
  or a chat message only as `application/json`. So a web page of another site cannot reach it. Pictures
  (`image/jpeg`) and speech (`audio/...`) are the two exceptions: a page of another site cannot send these types
  without a preflight request, and the station refuses that request (it has no `OPTIONS` handler).
- The inbox on port 8781 starts when `station.toml` has a camera of the kind `push`, or `[voice]` or `[polybot]`
  and an inbox token. It takes three things, each with the inbox token: `POST /api/picture` for a camera name of
  `station.toml`, `POST /api/speech` from a voice stick, and `POST /api/stick` (the orientation of the voice stick
  for IMU mode). Speech commands the robots and the stick aims the Polybot head, so the token must stay secret.
- The locate services open no network port. They talk over the ssh session and end with it.
- The agent container reaches the station tools at `host.docker.internal:8780/mcp`.
- The station opens connections to one device of the network by itself: the Onboard Web Console of `[gorino]`.
  It follows no redirect, uses no proxy, and checks the certificate of an `https` Console.

## Sessions and playback

`--record` writes a session to `data/sessions/<time>/`: `venue.json`, `answers.jsonl`, `motion.jsonl` (the IMU
samples of each snapshot) and the pictures. `--playback <session>` gives the recorded answers and IMU samples to the
tracker with the recorded timing. The dashboard and the agent then work without a locate service and without a camera.
`venue/sample-session/` is one session in git (without pictures): walk B of the MaixCAM2, located by the Halo.

## Folders

```
robomap/
  wire.py            message format between the station and the locate services
  station/           the station (Mac): __main__, settings, tracker, locator, cameras, recording,
                     acceptance, agent_tools, journal (the event log), chat (to the agent), arm, motion (records
                     the wave), motions/ (the recorded wave), shoulder, sim (the simulated robots), simulated/ (the
                     simulated far ends of the configured robots), camera_robot,
                     gorino (the robot on two legs), onboard (the client of its Console),
                     voice, feedback (the outcome of a voice command for the stick), server, ssh, board (installs
                     the snapshot app), web/ (the two dashboard pages)
  voice/             the speech service (Mac): transcriber.py (Parakeet)
  locator/           the locate service (Mac, .venv-locator): service.py, localize.py, neural.py, keep.py, mount.py
  mapping/           map tools: pipeline, stitch, view3d, fal_remap, fal_neural_map, fal_splat, splat_clean, frames.sh
  devices/           programs for the MaixCAM2, the Orange Pi and the arm computer
agent/               OpenClaw Gateway: start.sh, compose.yml, AGENTS.md; state/ is not in git
venue/               floor.json (map to plan metres, taped points), plan.json (walls), sample-session/
data/                walks, frames, map builds, splats, sessions; not in git
tests/               unit tests; they need no hardware
docs/                this file, runbook.md, archive/ (old plans), research/ (notes with sources)
```

The data root is `data/map`. Its `walk-*` and `venue-model` entries link to `data/walk-*` and `venue/`, so the image
names of the map (for example `walk-a/frames/loop1/00012.jpg`) resolve there.

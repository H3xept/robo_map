# Runbook

How to run each part. [architecture.md](architecture.md) explains what the parts do.

## What you need

| Thing | Needed for |
|---|---|
| Mac with Python 3.11 or newer | The station. It uses the standard library only: no install step. |
| ssh key of the Mac on the Halo | Live positions and replay. Check: `ssh pablo@192.168.117.117 true` |
| The map on the Halo (`~/venue-loc/m1/out/model`, `out/floor.json`) | Live positions and replay |
| Docker Desktop and `OPENROUTER_API_KEY` | The agent |
| `uv` | The map tools on the Mac (`splat_clean.py`, `fal_*.py`), and `uvx ruff` |
| `uv` and `ffmpeg` (`brew install ffmpeg`) | Voice commands: the speech service on the Mac |
| `arduino-cli` with the esp32 core and M5Unified | Flashing the voice stick (M5Stack StickS3) |

## Settings

Copy `station.example.toml` to `station.toml` and change it. Git ignores `station.toml`. Without the file, the
station uses one MaixCAM2 on the USB cable and the Halo at `pablo@192.168.117.117`.

Each `[[camera]]` gets its own locate service on the Halo. Camera kinds:

- `maixcam-usb`: the board is on the USB cable of the Mac. The station copies the camera program to the board
  and starts it.
- `push`: the device sends its pictures to the inbox of the station. A MaixCAM2 on a battery gets its program
  from `python3 -m robomap.station.board install`; on other devices you start the program yourself.

## Start

```
python3 -m robomap.station                 # the station; opens the dashboard at http://127.0.0.1:8780/
agent/start.sh                             # the station and the agent; the chat is in the dashboard
```

`agent/start.sh` gives its options to the station. Ctrl-C stops everything: the camera programs, the locate
services on the Halo and the Gateway.

Without hardware:

```
python3 -m robomap.station --playback venue/sample-session --loop
agent/start.sh --playback venue/sample-session --loop
```

The dashboard has two views. `/` is the map from above. `/venue3d` is the 3D view; it needs the files of
"The 3D view" below.

The panel of the map view has three tabs:

- **Fleet**: the people, the robots and the cameras.
- **Chat**: a chat with the OpenClaw agent. Under each message, the chat lists the tool calls of the agent. The chat
  works only when `agent/start.sh` started the station. The OpenClaw Control UI at http://127.0.0.1:18789/ is a
  second way to chat; the dashboard chat keeps its own conversation.
- **Log**: the events of this run, newest first. The log shows the messages to the agent, its tool calls, STOP and
  Release, the commands to the robots and the ends of the tasks. The timeline above the list has one lane per
  sender and one per robot. The log restarts with the station.

## MaixCAM2 on the USB cable

1. Connect the board to the Mac. The board gets the address `10.15.125.1`.
2. Start the station. It logs "camera maixcam: map loaded on the Halo" when the locate service is ready.

The password of the board is `sipeed`. Set `MAIXCAM_PASSWORD` in the shell when the owner changed it.

## MaixCAM2 worn on the body (WiFi, power bank)

The board runs a snapshot app that starts at boot. It joins the WiFi and posts one snapshot per interval to the
inbox of the station. Each snapshot is the steadiest frame of its interval: the frame with the smallest turn rate
of the motion sensor (IMU). The snapshot carries the direction of gravity, and the locate service refuses a pose
that tilts more than 25° away from that direction. The mount in `station.toml` turns the camera pose into the pose
of the wearer. The snapshot also carries the IMU samples since the last snapshot: the dashboard draws a fused path
from them and the camera fixes (button "IMU fused").

1. In `station.toml`: add a `[[camera]]` with `kind = "push"` (for example `name = "maixcam-body"`), its
   `[camera.mount]` and `fps`, and an `[inbox]` section with a token (`openssl rand -hex 24`).
   For a camera on the chest that looks forward: `forward_m = 0.15`. The example file explains each key.
   When a robot wears the camera, add `[[robot]]` with `name = "maixcam-body"`: the dashboard and the agent then
   show the camera as that robot, not as a person.
2. Connect the board with the USB cable and install the app. Give `--wifi` the network that the Mac uses:

   ```
   BOARD_WIFI_PASSWORD=<password> python3 -m robomap.station.board install maixcam-body --wifi <network>
   ```

   The command writes the WiFi network, copies the app, sets it to start at boot, starts it, and shows its first
   log lines. Without `BOARD_WIFI_PASSWORD`, it asks for the password. Leave out `--wifi` when the board already
   knows the network.
3. Unplug the board, power it from the battery and wear it. Start the station. It logs
   "camera maixcam-body: pictures come from <address>" at the first snapshot.

The board posts to the Bonjour name of the Mac (`scutil --get LocalHostName`, then `.local`), so a new WiFi address
of the Mac changes nothing. A network that blocks multicast DNS needs `--station <Mac address>` at the install.
The board itself is `root@<board hostname>.local` on the WiFi (`install` prints the name).

Other commands, with the board on the USB cable:

```
python3 -m robomap.station.board status     # runs or not, WiFi address, the last log lines
python3 -m robomap.station.board remove     # removes the app; the board shows its app menu at boot again
```

Install again after a change of the camera name, the inbox token, the inbox port or `fps`. The app logs to
`/maixapp/tmp/robomap_snapshot.log` on the board, one status line per minute. The station stops the app before it
uses the board as a `maixcam-usb` camera; the app starts again at the next boot.

The status line shows the snapshots, the median turn rate of the snapshots, the turn since the start, the IMU reads
per second (about 200), the motion samples per second (10) and the largest shake. Check the IMU after an install:

1. Put the board flat on a table for 1 minute. The largest shake is below 0.05 m/s², and the turn changes by less
   than about 5°.
2. Turn the board one full turn counter-clockwise, seen from above. The turn grows by 360° ± 10°.

Any other device can be a push camera. It sends one JPEG per request:

```
curl -X POST -H "Authorization: Bearer <token>" -H "Content-Type: image/jpeg" \
  --data-binary @picture.jpg "http://<Mac address>:8781/api/picture?camera=<name>"
```

The inbox answers 202 when it took the picture, 401 for a missing or wrong token, 404 for a camera name
that `station.toml` does not have, and 415 for another content type. With `&wait=1` the request waits for the
position and returns it. Three headers are optional:

- `X-Snapshot-Age-Ms`: milliseconds from the capture of the picture to the request (0 to 60000). The station
  dates the position at the capture.
- `X-Gravity`: `x,y,z`, the direction of gravity in camera axes (x right, y down, z forward).
- `X-Motion`: the IMU samples since the last snapshot, `age_ms,yaw_deg,shake` joined by `;`. `age_ms` is the time
  from the end of the sample to the request (0 to 60000), `yaw_deg` the turn about the vertical since the start
  (counter-clockwise seen from above; it never wraps), and `shake` the standard deviation of the size of the
  acceleration in the sample (m/s², 0 or more).

The inbox answers 400 for a wrong value of any of these headers.

## Polybot (controllable shoulderbot)

Use `[polybot]` for the existing Orange Pi/DualEye robot when you want commands, rather than the read-only
`[shoulder]` integration below. Do not register the same physical robot twice.

```toml
[polybot]
name = "polybot"
host = "orangepi@192.168.117.167"
host_key_alias = "10.72.138.143"  # its existing trusted host key, if known under the Datasurf address
# camera = "shoulder-camera"    # optional localization camera; omit for controls only
```

The Mac and Pi must be reachable on the same network, currently MUSZ_Welcome. SSH uses your existing key and
strict host-key checking; no Pi password or signing key belongs in `station.toml` or this repository.

Install the control helper once, and again after updating its source:

```sh
python3 -m robomap.station.polybot_install --config station.toml
python3 -m robomap.station
```

The installer asks for the Pi account's sudo password. It installs a root-owned helper and a sudo rule permitting
only `/usr/bin/python3 -I /usr/local/libexec/robomap-polybot-control.py`, not an unrestricted shell. The pairing
key stays on the Pi. Installation does not restart the camera/tracker, move motors, record speech, or modify the S3.
The helper talks only to the existing tracker owner; it never writes PWM or opens the eye serial device.

The robot appears in Fleet even without a localization camera; its position remains unknown until a real camera
supplies one. The dashboard and the agent use the first three tools; only the agent has `face_tracking`:

| Tool | Controls |
|---|---|
| `emotion` | `curious`, `delighted`, `surprised`, `love`, `sleepy`, `angry`, `sad`, `excited` |
| `gimbal` | `aim` with normalized integer pan/tilt -1000..1000 and a finite 0.1..10-second hold; `release`, `resume`, `nod`, `shake`, `scan` |
| `prompt` | `start`, `finish`, `cancel` for the existing onboard-microphone dictation override |
| `face_tracking` | `enabled: true` turns on the onboard face-following loop; `enabled: false` holds the head straight ahead |

For example, the agent calls `emotion` with `{"robot":"polybot","mode":"curious"}`. A gimbal aim is bounded:
`{"robot":"polybot","action":"aim","pan":200,"tilt":0,"seconds":0.25}`. The dashboard's held controls refresh
short holds and release when you let go, leave the page, or lose focus. Existing calibrated limits, centering,
slew and the tracker's 450-ms lease remain authoritative. A busy handheld or another owner is a refusal, not
permission to steal control. After a lost or uncertain reply, inspect state instead of blindly repeating an action.

Prompt Start deliberately activates the Pi microphone's existing dictation workflow; Finish submits its captured
text to the existing onboard agent, and Cancel drops an unsubmitted prompt. Acceptance is not completion of the
agent's work. Opening the dashboard does not start recording.

### Face tracking mode

Face tracking is off when the tracker starts. The head then holds the gimbal's boot home (the default position,
straight ahead), and the eyes keep their idle gaze. The tracker still detects faces: a face still turns the eyes
green and still opens voice listening. It starts no ambient or search head motion. Explicit emotions, gestures,
aims and prompts work in both modes. `face_tracking` with `{"robot":"polybot","enabled":true}` turns on the full
face-following loop again; a tracker restart turns it off. `get_state` reports the mode as `face_tracking`.

The station sends tracker actions 16 (on) and 17 (off). The tracker on the Pi needs a matching change:
[polybot-tracker-face-tracking.patch](polybot-tracker-face-tracking.patch) patches
`/usr/local/sbin/cerberus-face-tracker` and `/home/orangepi/DualEye/stick_control.py`. An unpatched tracker
rejects these actions, and the tool reports the refusal.

**STOP is not motor power-off for Polybot.** It ends station overrides and blocks new station commands until
Release STOP. Releasing an override returns control to the existing onboard autonomy, which follows faces when
face tracking is on. Use the robot's physical/operator safety controls for an emergency. The transport-inhibit marker
`/etc/cerberus-motors-disabled` is never bypassed or cleared by this integration.

### Verify without moving or recording

```sh
python3 -m unittest tests.test_polybot_settings tests.test_polybot_control tests.test_polybot_station tests.test_station tests.test_voice -v
curl --fail http://127.0.0.1:8780/api/state
```

The configured robot should report `link: "ok"` and `state_live: true`; without a localization camera its
`pose` remains null. MCP `tools/list` exposes `emotion`, `gimbal`, `prompt` and `face_tracking`. Opening, refreshing or leaving an
untouched control panel must send no `/api/command` requests. A supervised `gimbal` request with
`action: "release"` checks real tracker acknowledgment without sending ARM/AIM or starting dictation.
Physical aiming, emotions and microphone capture require separate operator-supervised acceptance; software
tests do not establish actuator movement or completion. No service restart is needed to verify the bridge.

## The shoulder robot (Orange Pi)

The shoulder robot is a camera on a gimbal (yaw and pitch) that a person wears. Its program on the Orange Pi
(`robot-control-gui.service`) serves a dashboard on port 8765 of the Pi loopback.

1. In `station.toml`: add a push `[[camera]]` for its camera and a `[shoulder]` section with the ssh address of
   the Pi and the name of that camera. For commands, give the camera to `[polybot] camera` instead (see Polybot).
2. Start the camera sender on the Pi. It needs OpenCV (`sudo apt install python3-opencv`):

   ```
   scp robomap/devices/camera_push.py orangepi@<Pi>:
   ssh orangepi@<Pi> 'nohup python3 -u camera_push.py --device http://127.0.0.1:8765/stream/gimbal.mjpg \
     --post "http://<Mac address>:8781/api/picture?camera=shoulder-camera" --token <token> \
     > camera_push.log 2>&1 < /dev/null &'
   ```

   The face tracker of the robot holds the USB camera, so the sender reads the stream of the robot dashboard.
   That stream is 640x480, and `--width` and `--height` do not change it.

   The Halo keeps the focal length of this camera in `~/venue-loc/live/shoulder-camera.json`: 513 px at 640x480,
   learned from a 4-minute walk on 2026-12-05. Keep that file. A new camera or a new picture size starts at 1.2 times
   the picture width (768 px at 640x480) and needs a walk through the mapped venue first.
3. The station opens an ssh tunnel to the Pi and reads `GET /gimbal/tracking/state`. The dashboard shows the
   robot at the position of its camera, with the tracking state.

The station sends no command to this robot.

## The robot arm

Add the `[arm]` section to `station.toml`. The station then runs `robomap/devices/arm_sidecar.py` on the arm
computer over ssh. The agent can make the arm wave ("wave" in the chat) and draw the graph of a function in the air
("graph x squared", by chat or by voice).
The current voice StickS3 can also control the base and forearm through the IMU mode below.

The wave is a motion that a person recorded on the teleoperation rig of the Halo:
`robomap/station/motions/wave.json`. The arm plays it from its own rest pose. Each joint moves by the change that
the recording shows. Joints that stand still in the recording stay off, and the gripper never moves.

Stand next to the arm, with its power switch in reach, each time the arm can move. STOP on the dashboard takes the
arm back to its rest pose, then the motors switch off. The sidecar does the same when the station is silent for 2 s.
When a motor goes off or a joint does not follow its target, all motors switch off at once. A raised arm then falls.

### The limits of every motion

The sidecar refuses a wave or a graph before a motor switches on when the motion breaks one of these limits. The
values are in `arm_sidecar.py`.

| Limit | Value |
|---|---|
| Angle of each joint (`LIMITS_DEG`) | J1 −140 to 140°, J2 and J3 −180 to 2°, J4 −75 to 85°, J5 and J6 −80 to 80° |
| Speed of each joint (`TOP_DEG_S`) | J1 and J2 90°/s, J3 120°/s, J4 to J6 180°/s |
| Acceleration of each joint over 0.1 s (`TOP_DEG_S2`) | J1 and J2 300°/s², J3 400°/s², J4 to J6 900°/s² |
| Height of the elbow, the wrist and the tip of the gripper (`FLOOR_M`) | at least 5 cm above the foot of the arm |
| Time of the motion (`MAX_S`) | 40 s |

The height check uses the vendor model of the arm (`CHAIN`, from `ReBot_Arm_DM.urdf` of Seeed-Projects/reBot-DevArm).

### StickS3 IMU control (Seeed arm)

This uses the current voice-to-server firmware, not the old direct-UDP Polybot controller.
Keep a person by the arm's power switch and clear its workspace before enabling it.
The arm needs its existing `[arm]` SSH configuration; the Stick needs its existing WiFi/station/inbox
token setup and this branch's firmware. No extra arm SDK is required.

1. With the arm stationary and its motors off, say **"enable IMU control for arm"** through the voice
   Stick or chat. Use the configured arm name. The agent calls
   `fleet__imu_control({"robot":"arm","enabled":true})`.
2. The sidecar captures the actual current pose; enabling sends no new motion target. An idle connected
   Stick observes the server selection and enters arm IMU mode after both buttons are released.
3. Hold **A** as the clutch. Turning the Stick controls **J1 (base rotation)**; up/down pitch controls
   **J3 (elbow/forearm flexion)**. Positive pitch decreases J3, raising the forearm in the normal working
   pose. J2, wrists J4–J6 and gripper J7 are never enabled or targeted by IMU.
4. Release **A** to return to the enable-time pose while leaving the mode selected. A new clutch uses
   the same original pose, never a recaptured offset.
5. Press **B** to disable the selection and return to voice mode, or say **"disable IMU control for arm"**
   through chat/dashboard voice (`enabled:false`). Disabling returns to the captured original pose,
   not zero/home. Read `get_state` → arm `imu`: `returning` is in progress; only `restored:true` after
   completion confirms the return. Wave/graph are refused while IMU is enabled or returning.

Manual offsets are bounded to ±30° base / ±15° forearm, further restricted by the existing joint limits
and vendor-model floor check. The arm sidecar limits manual speed to 8°/s and steering acceleration
to 40°/s²; its cosine return also limits speed and acceleration. These are operator bounds, not a
claim of collision-free workspace. J3 remains a joint rotation, not Cartesian tip-height control.

IMU samples use authenticated `POST /api/imu` (also the lamp's common endpoint), fresh single-use
tokens and one clutch owner. Normal station pings cannot keep stale IMU input alive. STOP, input loss
after 500 ms, SSH closure or the 40 s hold limit ends the session and initiates original-pose return.
No reconnection or reboot resumes old motion; a boot observes the current selection without adopting it.
Motor/CAN faults or unexpected passive-joint movement switch motors off and report unconfirmed return,
not fake restoration. This is not emergency motor-off; a motor fault can allow a raised arm to fall.

Verification: **115 focused tests passed** across arm hardware-loop/transport, fleet, inbox,
Stick native C++ state/packet/provisioning checks, and existing arm/lamp/station regressions:

```sh
python3 -m unittest tests.test_arm_imu_hardware tests.test_arm_imu_fleet tests.test_arm_imu_inbox \
  tests.test_stick_imu tests.test_arm_sidecar tests.test_lamp_imu tests.test_lamp_inbox tests.test_station
```

The CAN tests execute the actual motor loop and MIT encoder against a deterministic transport, not
real motors. No arm actuation, deployment or Stick flashing was performed. Full ESP32/M5Unified
compilation, on-device display, physical gyro orientation and physical return remain unverified;
`arduino-cli` is unavailable. Build/flash only when ready for a supervised hardware check.

### Graphs of functions

The agent turns the spoken function into a formula ("x squared" becomes `x**2`) and calls the `graph` tool. The
station (`robomap/station/graph.py`) scales the curve to fill the board: a vertical rectangle in front of the arm,
30 cm wide and 20 cm high by default, centred 40 cm in front of the base joint and 42 cm above the foot of the arm.
For a person who faces the arm, x grows to the right and y grows up. `board_left_m` moves the board to the left of
that person (a negative value moves it to the right). The tip of the gripper stays level and draws
the curve at 10 cm/s at most. It slows down in sharp turns. The station slows the whole drawing down when a joint
would need more than half of its speed or acceleration limit.

The arm moves from its rest pose to the left end of the curve at 30°/s, draws the curve once, and goes back to the
rest pose. A graph takes about 15 s in total. STOP takes the arm back to the rest pose from any point of the curve.

See a plan without the arm, with the board of `station.toml`:

```
python3 -m robomap.station.graph "x**2" -2 2
python3 -m robomap.station.graph "sin(x)" -6.28 6.28 --y-range -1.5 1.5
```

The plan prints the time and, for each joint, the range, the top speed and the top acceleration next to the limits.

The first time on a new arm:

1. Clear the space within 80 cm of the arm: that is its reach. Keep the power switch in reach.
2. Make the board smaller for the first run, for example `board_width_m = 0.10` and `board_height_m = 0.06`, then
   restart the station.
3. Ask the agent to "graph x squared". Check that the arm rises to the front, that the gripper points forward and
   level, and that the tip draws a parabola open at the top.
4. When the arm moves another way (for example the gripper points down, or the curve is upside down), press STOP.
   The model of the arm in `CHAIN` then does not match the zero or the direction of a motor.
5. Set the board back to its full size.

The motors hold the arm with a stiffness and no gravity compensation, so the extended arm sags a little: the curve
can sit 1 to 2 cm lower than the board.

### Record a new wave

The rig is the reBot Arm 102 leader on `/dev/ttyUSB0` of the Halo. Through Roborun it drives a second B601-DM, the
follower, on `can0` of the Halo. The follower has the same motors and the same zero as the robot arm.

1. On the Halo, start the leader run: `~/.config/roborun/leader/run.sh`. The follower now follows the leader.
2. Put the leader in the rest pose.
3. On the Mac: `python3 -m robomap.station.motion wave --seconds 12`. The Mac counts down aloud.
4. Raise the arm, wave, and bring it back to the rest pose before the take ends. Ctrl-C ends the take early.
5. The tool prints the range and the top speed of each joint. Answer `y` to keep the take, then restart the station.

The tool only listens to `can0`. Every take also goes to `data/motions/`. The sidecar refuses a wave that turns a
joint faster than `TOP_DEG_S` in `arm_sidecar.py`, and it keeps each joint inside `LIMITS_DEG`.

## Simulated robots

A simulated robot needs no hardware. It needs the floor plan only, so the playback works:
`python3 -m robomap.station --playback venue/sample-session --loop`.

1. Press **+ Sim robot** in the Robots section of the dashboard. A robot appears on a random point of the free floor
   as a square marker, with the name `sim-1`, `sim-2` and so on. A station takes up to 6.
2. Without a command, the robot walks on random paths. It stays at least 0.2 m from the walls of the floor plan.
3. To send it to one point, press **Go to** on its card, then click the floor. To give it a path, press **Draw
   path**, click the points in order, then press **Send path**. A dashed line shows its way to the end of the task.
4. The agent sends the same commands with the tools `goto` and `follow`, for example "send sim-1 to point 6".
5. After a task ends, the robot stands still for 15 s, then walks at random again. STOP stops every simulated robot
   too, and none moves until Release STOP.
6. **Remove** on its card takes the robot off the station. The robots end with the station.

A point inside a wall becomes the nearest free floor within 1.5 m. The station refuses a point outside the floor
plan, or a point that walls close off from the robot, and the dashboard shows the reason.

## lampOS (Autonomous lamp)

This is the current Rust lampOS on upstream's **lamp-voice**, not the old V1 OS on its `main`.
The source contract is pinned to
[`bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af`](https://github.com/autonomous-ai/lampOS/tree/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS):
[`wire.md`](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/dev/reference/wire.md),
[`services.md`](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/dev/reference/services.md),
and the official [`Python kit`](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/dev/python/README.md).

1. Install only the client in the station's Python environment: `python3 -m pip install -e '.[lamp]'`.
   This declares the official `lampos-kit` 0.1.51 wheel (`websockets>=15,<17`); do not install or deploy lampOS.
2. Add `[lamp]`, `name = "lamp"`, `host = "lamp-340d.local"` to private `station.toml`.
   `340d` is the four-hex **device-label suffix**, not a WiFi password or pairing secret.
   The source-supported endpoint is `ws://lamp-340d.local:8765`, Foxglove JSON subprotocol
   `foxglove.websocket.v1`; IDs are discovered per connection by the kit, never hardcoded.
3. When ready for real hardware, the owner enables **Connect SDK** in the app on the same WiFi.
   The bridge has no password: any client on that WiFi can reach it while enabled.
4. Start the station normally. `fleet__get_state` lists the lamp, its link and readback with age/old flags.
   `body/joint_states` positions are **radians**, not degrees or floor-plan coordinates.
   Ages are since receipt; a kept bridge value can already be old when first received.

The agent can request `fleet__lamp_gesture` (nod, headshake, greeting, laugh, shy, stretching),
`fleet__lamp_light` (set or release; ten named colours, integer levels 1–5, .1–30 seconds),
and `fleet__lamp_say` (exact nonblank text, at most 900 UTF-8 bytes).
Gestures use `body/mood` at **skill** priority, source `skill:robomap`; `sent: true` is only datagram
acceptance. Read the `body/gesture` event for what the body reported. Speech returns the actual
`voice/say` outcome, including refused/dropped/expired, not invented success.
Lights use the kit's unique borrowed claims and automatic timed return; never write `light/state`,
the person's setting. `shown: null` means unknown; `light/drawn` is current display, not a promise.

STOP gives back only this station's borrowed light and refuses new commands until the person releases
dashboard STOP. **The bridge cannot cancel an already accepted gesture or speech**, and stopping the
client doesn't cancel it. This is not an emergency motor-off. Timeouts mean unknown, never retry or
raise priority to force an action. Reconnects restore read-only subscriptions, never replay commands.
The separate Stick IMU mode below uses the paired body's real lease, not bridge gaze.

The integration is source-inferred and offline-fixture tested only. No lamp was contacted, SDK access
enabled, dependencies installed, or movement/speech verified as part of this change.

## Voice commands

A person holds **Hold to talk** on the dashboard (or the T key), speaks, and lets go. The station turns the
speech into text with Parakeet on the Mac, and gives the text to the agent. The agent answers in the chat.

1. Add `[voice]` to `station.toml` (see `station.example.toml`). The defaults run Parakeet with `uv`.
2. Start with `agent/start.sh`. It gives the station the hook token (`CLAW_HOOK_TOKEN`) for the Gateway.
3. Wait for the station log line `voice commands: ready`. The first start downloads the model (2.4 GB). Later
   starts take about 5 s.
4. Press Talk once. The browser asks for the microphone. Allow it.

What the station does with the text:

- A text with the word "stop", "halt" or "freeze" stops every robot at once, before the agent reads the text. This
  stop is the same as the agent tool `stop`: it does not press the STOP button of the dashboard.
- The station gives the text to the agent as the message `Voice: <text>`, through the wake hook of the Gateway.
  The answer of the agent is in the chat at http://127.0.0.1:18789/.
- The dashboard shows the text that the station heard, and whether the agent got it.

Without a microphone, send a recording:

```
say -o /tmp/where.aiff "Where is everyone?"
curl -s -H 'Content-Type: audio/aiff' --data-binary @/tmp/where.aiff http://127.0.0.1:8780/api/speech
```

The answer is `{"text": "Where is everyone?", "stopped": false, "sent": true}`. Any format of ffmpeg works: WAV,
WebM, Ogg, MP4, AIFF.

## The voice stick (M5Stack StickS3)

The stick is a handheld Talk button. Hold the front button (A), speak, and let go. The stick sends the recording
over WiFi to the inbox of the station, and the station handles it like Talk on the dashboard. The screen shows
the text that the station heard: green "Sent" when the agent got it, orange "STOPPED" for a stop word, and red
with the reason for an error. The side button (B) clears the last answer. The answer of the agent is in the chat.

The stick joins 2.4 GHz WiFi only. The stick and the Mac must be on the same network, and the stick must reach
port 8781 of the Mac.

1. In `station.toml`: add `[voice]`, and an `[inbox]` section with a token (`openssl rand -hex 24`). The station
   then starts the inbox also without a push camera, and logs `inbox for the voice devices`.
2. Install the build tools once:

   ```
   brew install arduino-cli
   arduino-cli core install esp32:esp32
   arduino-cli lib install M5Unified
   ```

3. Connect the stick with USB-C and flash it (about 1 minute):

   ```
   arduino-cli compile --upload -p /dev/cu.usbmodem101 \
     --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=8M,PartitionScheme=default_8MB \
     robomap/devices/stick_voice
   ```

4. Give the stick the WiFi, the address of the station and the token. The program asks for the WiFi password,
   and takes the token and the inbox port from `station.toml`:

   ```
   python3 robomap/devices/stick_setup.py --ssid "<WiFi name>"
   ```

   The stick keeps these settings in its flash, also through a new firmware. Run the command again when the
   address of the Mac changes: the stick sends to the address that the Mac had at setup.
5. Test without a person: the stick records for 4 s while the Mac speaks.

   ```
   python3 robomap/devices/stick_setup.py --talk 4 & sleep 1; say "Where is everyone?"
   ```

   The stick prints `[stick] sent ... the station answered 200` with the text. `--show` prints the settings and
   the WiFi state.

A recording is at most 30 s; at 30 s the stick sends what it has. A press shorter than 0.4 s sends nothing. The
stick logs the level of each recording (`peak`, `rms`, `clipped`) on its USB serial port: `clipped` above 0 means
that the person spoke too close or too loud.

### StickS3 IMU lamp mode (explicit opt-in)

The bridge's gaze/mood services cannot supply a cancellable manual hold. IMU uses the **current Rust
lamp-control** protocol v1, not the old V1 OS:
[`control.md`](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/docs/control.md)
and [`lampos` SDK 0.2.0](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/sdk/python/README.md),
at the same pinned revision above. The separate endpoint is **`wss://lamp-340d.local:7731/v1`**,
with certificate pinning and owner pairing; the label suffix is NOT its eight-digit code or SHA-256 pin.
There is no bridge gaze, deploy, SSH or direct servo fallback.

When ready for real hardware (none of these hardware steps were run for this change):

1. `python3 -m pip install -e '.[lamp,lamp-imu]'` in the station environment.
   `lamp-imu` declares the official source-pinned SDK, whose dependencies are `websockets>=13` and
   `cryptography>=42` (tomli only below Python 3.11; robo_map requires 3.11+). Installing a client is not
   installing lampOS. No extra Arduino library is needed: IMU is already in M5Unified/M5GFX with esp32 core.
2. In the owner app enable developer access and request an **owner pairing with the body grant**.
   Run `python3 -m robomap.station.lamp_pair --config station.toml`.
   Enter the app's eight-digit one-time code and full 64-hex certificate fingerprint at its private
   prompts, never in shell history or TOML. The SDK pins the certificate before sending the proof.
   This command pairs only; it requests no motion.
3. The dedicated private identity is `~/.config/robomap/lamp-imu/` (SDK permissions 0700/0600);
   it does not share the official CLI's default keyring or another program's body lease.
   Set `[lamp] manual = true` and an `[inbox]` token, as for voice. `[voice]` is not required for IMU.
   If multiple pairings match this host, set `[lamp] pairing` to the actual exact lamp ID.
   Missing pairing/body grant gives explicit `unpaired`/refused setup guidance. Startup/status never
   pair, move or capture audio.
4. Build the existing Stick sketch with the tools/FQBN above and flash only when separately ready.
   Provision WiFi/station/token as for voice. Then, **with A released**:

   ```sh
   python3 robomap/devices/stick_setup.py --lamp lamp --mode lamp --show
   ```

   `--lamp` persists only the exact station robot name. `--mode lamp` is volatile, shows **LAMP** and
   disables the microphone. Every reboot starts in voice mode; `--mode voice` restores push-to-talk.
   Serial `mode lamp` / `mode voice` do the same. Entering mode sends no motion.
5. Hold A as a dead-man clutch. Engagement zeros relative gyro and captures live lamp yaw/pitch,
   takes only our 500 ms body lease, and sends **no target**. Gyro Z maps to yaw and gyro X to pitch.
   Letting go releases only this session's lease. No home sweep, calibration or standing-zero assumption.

Targets are yaw/pitch **degrees from the lamp's found home**, centered on engage readback, not bridge
joint-state radians. Local operator bounds are ±10° yaw / ±5° pitch from that center, 4°/s, at most five
requests/second, with no catch-up after blocked exchanges. These are not invented device reach:
lamp-body's calibrated **pose-specific** reach remains authoritative. Do not clamp a standing head to
the folded `body_info` min/max. `joints` names our lease and `within_ms=200`; the body's own easing
governs motion. Acceptance is not arrival: read real body state.

Only fresh input (IMU age ≤100 ms, single-use station token younger than 500 ms) renews the short lease.
Firmware builds complete requests in a fixed 512-byte buffer; overlong packets or malformed session
challenges are refused, never truncated or sent. Robot JSON quoting is cached per engagement.
The SDK's auto-renewing lease helper is deliberately not used. Body limits must be known and body state
younger than 500 ms, including its source UTC timestamp; Mac/lamp clock disagreement fails closed.
One HTTP request is outstanding, with 200 ms stick connect/read deadlines and no retries. STOP, release,
stale input, WiFi/paired-link failure, refusal or suspended/lost body lease exits the session.
A later held event or reconnection never resumes old targets: release A and press again.
If release cannot arrive, the remote lease expires subject to lamp-control's scheduler.
Another operator's session is busy; wrong sessions cannot release it. No force-take, global stop or
priority escalation is attempted. Release/expiry returns the lamp to its own pose/autonomous life,
**not emergency motor-off**.

Offline checks: `python3 -m unittest tests.test_lampos tests.test_lamp_imu tests.test_lamp_inbox tests.test_lamp_pair`.
Fixtures cover consumer outcomes, targets, replay/freshness/ownership failures, inbox authentication,
STOP races and provisioning without optional packages or hardware. No Arduino compile or live timing,
gyro orientation/drift, actuation, audio, SDK enablement, pairing, flashing or lampOS installation was
performed. The voice mode's earlier hardware test does not verify this IMU mode.
Final local verification: the four lamp suites above plus `tests.test_station` passed **76 tests**;
entrypoint/provisioning Python syntax and project/example/private TOML parsing passed. `arduino-cli`
was not available on PATH, so the sketch was not compiled and no build dependencies were installed.
The shared packet formatter was separately compiled and executed as native C++11: engage/sample/release
produced valid JSON, while truncation, malformed secrets and nonfinite samples were rejected.

## Record and play back

```
python3 -m robomap.station --record                     # writes data/sessions/<time>/ with every picture
python3 -m robomap.station --playback data/sessions/<time> [--speed 2] [--loop]
```

To put a session in git, copy only `venue.json`, `answers.jsonl` and `motion.jsonl`. `venue/sample-session/` is
such a copy without `motion.jsonl`: the walk had no IMU samples. The playback of a session with pictures shows them
in the Feeds tab of the dashboard; a copy without pictures shows none.

## Acceptance test (replay)

The replay sends recorded pictures through the live path and compares the result with the batch result of the
same pictures (`pipeline locate`, kept on the Halo as `out/fixes-walk-b_frames_maixcam.csv`).

```
python3 -m robomap.station --no-browser --replay walk-b/frames/maixcam
python3 -m robomap.station --no-browser --replay walk-b/frames/maixcam --replay-cameras 3 --step 8
```

The pictures are in `data/walk-b/frames/maixcam` on the Mac. The report goes to `data/out/replay-<camera>.txt`.

- Test 1 passes when at least 85% of the pictures get a live fix, and at least 90% of the live positions are
  within 0.3 m of the batch position.
- Test 2 passes when the median time of the locate service is at most 2 s per picture, and the median time from
  picture to position is at most 3 s.

`--replay-cameras 3` runs three cameras at once, each with its own locate service. It shows the rate with
several cameras.

## Unit tests and lint

```
python3 -m unittest discover -s tests -t .
uvx ruff check robomap tests
```

The tests need no hardware and no network.

## The Halo

- Data root: `~/venue-loc/m1`. The map is `out/model` (COLMAP) with `out/floor.json`. Never write `out/model` by
  hand: the map tools make it.
- Python environment: `~/venue-loc/.venv` (pycolmap, numpy, OpenCV).
- Code: the station copies `robomap/` to `~/venue-loc/app` at each start. Do not edit there.
- State of each locate service: `~/venue-loc/live/<camera>.json` (the focal lengths that it learned) and
  `<camera>.pid`. A service that finds a live process in its pid file ends that process first.
- Focal lengths of the old live map are in `~/venue-loc/live/cameras.json`. A new service learns its focal
  length again in the first pictures. To keep the old value, copy the entry of the camera to
  `~/venue-loc/live/<camera>.json`.

## Build a map

Run these by hand, in this order. Each tool explains its options at the top of its file.

1. Record walk A (the map walk) as video. Extract frames on the Mac: `robomap/mapping/frames.sh walk-a 2`.
   Copy `data/walk-a/frames` to `~/venue-loc/m1/walk-a/frames` on the Halo.
2. On the Halo, in `~/venue-loc/app` with the environment active:
   `python -m robomap.mapping.pipeline map --root ~/venue-loc/m1 --frames walk-a/frames/<loop>`.
   For a large venue, `robomap/mapping/fal_remap.py` builds the map on a rented GPU instead.
3. When the walk has breaks (the camera pans along a blank wall): `python -m robomap.mapping.stitch --root ~/venue-loc/m1`.
4. Fit the map to the floor plan and the taped points:
   `python -m robomap.mapping.pipeline floor --root ~/venue-loc/m1 --fps 2 ...`. This writes `out/floor.json`.
   Keep a copy in `venue/floor.json`.
5. Check with a second walk: `pipeline locate` then `pipeline report`.
6. A walk with the MaixCAM2: `robomap/devices/maixcam_record.sh walk-b`.

## The 3D view

1. Train the splat on fal.ai: `uv run --python 3.10 robomap/mapping/fal_splat.py` (needs `FAL_KEY` in `.env`).
   The result goes to `data/splat/<run>/`.
2. Build the files of the view: `uv run robomap/mapping/splat_clean.py`. They go to `data/venue3d/` (62 MB).
3. Open `http://127.0.0.1:8780/venue3d`. The page loads three.js and Spark from a CDN, so the browser needs the
   internet.

## When something fails

| You see | Cause | Do this |
|---|---|---|
| Camera state `loading` for more than 20 s | The locate service did not start on the Halo | Read the `[halo <camera>]` lines of the station log. Check ssh to the Halo. |
| Camera state `lost` | The link to the Halo or to the camera broke | The station tries again by itself. Check the cable or the WiFi. |
| Camera `ready`, no dot | No picture has a fix: the camera sees a place that the map does not have | Point the camera at the room, not at a wall or the floor. |
| The dot is grey | The newest position is older than 5 s | The same causes as the two rows above. |
| Inbox answers 401 | Missing or wrong token | Use the token of `[inbox]` in `station.toml`. |
| The agent says that it has no tools | The Gateway has the old tools address | Start with `agent/start.sh`: it sets the address at each start. |
| No Talk button on the dashboard | `station.toml` has no `[voice]` | Add `[voice]` and start the station again. |
| "The agent did not get it: The station has no CLAW_HOOK_TOKEN" | The station did not start through `agent/start.sh` | Start with `agent/start.sh`. A stop word still stops the robots without the agent. |
| The stick shows "No station" | The stick cannot reach the inbox: another address of the Mac, the station is not running, or the macOS firewall blocks Python | Run `stick_setup.py --ssid ...` again. Check that the station logs `inbox for the voice devices`. |
| The stick shows "Wrong token" | The token on the stick is not the `[inbox]` token | Run `stick_setup.py --ssid ...` again. |
| The stick shows "Voice off" | `station.toml` has no `[voice]` | Add `[voice]` and start the station again. |
| The status line of the stick says `no <WiFi name>` | The stick does not see the network | The stick joins 2.4 GHz networks only. |
| "the speech service did not start" | `uv` or `ffmpeg` is missing, or the model download failed | Read the `[voice]` lines of the station log. |
| `/venue3d` says that the files are missing | `data/venue3d/` does not exist | See "The 3D view". |

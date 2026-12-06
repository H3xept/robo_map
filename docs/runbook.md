# Runbook

How to run each part. [architecture.md](architecture.md) explains what the parts do.

## What you need

| Thing | Needed for |
|---|---|
| Mac with Python 3.11 or newer | The station. It uses the standard library only: no install step. |
| `.venv-locator` (`just locator-venv`) | Live positions and replay: the locate services run in it on the Mac (Apple GPU through MPS) |
| The map in `data/map/out/` (`neural/`, `model/`, `floor.json`) | Live positions and replay. See "Build a map". |
| Docker Desktop and `OPENROUTER_API_KEY` | The agent |
| `uv` | The map tools on the Mac (`splat_clean.py`, `fal_*.py`), and `uvx ruff` |
| `uv` and `ffmpeg` (`brew install ffmpeg`) | Voice commands: the speech service on the Mac |
| `ffmpeg` | The camera of a Gorino, when its Console sends raw pictures (NV12) |
| `arduino-cli` with the esp32 core and M5Unified | Flashing the voice stick (M5Stack StickS3) |

## Settings

Copy `station.example.toml` to `station.toml` and change it. Git ignores `station.toml`. Without the file, the
station uses one MaixCAM2 on the USB cable and the map in `data/map`.

Each `[[camera]]` gets its own locate service, a process on the Mac. `[locator]` names the map and the Python of
the services. Camera kinds:

- `maixcam-usb`: the board is on the USB cable of the Mac. The station copies the camera program to the board
  and starts it.
- `push`: the device sends its pictures to the inbox of the station. A MaixCAM2 on a battery gets its program
  from `python3 -m robomap.station.board install`; on other devices you start the program yourself.
- `gorino`: the camera in the head of the Gorino robot. The station reads its pictures from the Onboard Web
  Console that `[gorino]` names.

## Start

```
python3 -m robomap.station                 # the station; opens the dashboard at http://127.0.0.1:8780/
agent/start.sh                             # the station and the agent; the chat is in the dashboard
```

`agent/start.sh` gives its options to the station. Ctrl-C stops everything: the camera programs, the locate
services and the Gateway.

The model of the agent does not reason before each step: a voice command must be fast. `CLAW_THINKING=low
agent/start.sh` makes it reason (off, minimal, low, medium or high); each step then takes longer. The setting
holds until the next start.

Without hardware:

```
python3 -m robomap.station --playback venue/sample-session --loop
agent/start.sh --playback venue/sample-session --loop
```

The dashboard has two views. `/` is the map from above. `/venue3d` is the 3D view; it needs the files of
"The 3D view" below.

The panel of the map view has three tabs:

- **Fleet**: the people, the robots and the cameras.
- **Chat**: a chat with the OpenClaw agent. Under each message, the chat lists the tool calls of the agent. Voice
  commands and their answers show here too. The chat works only when `agent/start.sh` started the station. The
  OpenClaw Control UI at http://127.0.0.1:18789/ is a second way to chat, in a conversation of its own.
- **Log**: the events of this run, newest first. The log shows the messages to the agent, its tool calls, STOP and
  Release, the commands to the robots and the ends of the tasks. The timeline above the list has one lane per
  sender and one per robot. The log restarts with the station.

## MaixCAM2 on the USB cable

1. Connect the board to the Mac. Each board has an address of its own on the cable (`10.15.125.1`,
   `10.96.137.1`). The station and `robomap.station.board` find it: macOS names the network port of the board
   `maixcam2`, and the board is `.1` of its subnet. Give `host` (or `--board`) for a board that you reach otherwise.
2. Start the station. It logs "camera maixcam: map loaded" when the locate service is ready. The station starts
   also without the board: the camera shows `lost` ("no MaixCAM2 on the USB cable; the station tries again") until
   you connect it.

The password of the board is `sipeed`. Set `MAIXCAM_PASSWORD` in the shell when the owner changed it.

The station reconnects to the board by itself. When the stream ends (a loose cable, a crashed camera program) or
sends no picture for 10 s (20 s for the first picture after a start), the station ends the ssh session, sets the
camera `lost` with a message that ends in "The station tries again.", and tries again every 3 s: it finds the
board again (a reconnected board may get another network port), copies the camera program and starts it. The
console prints one line per cause of the outage ("the camera stream from the board ended", "no MaixCAM2 on the
USB cable"), not one per try, and "pictures again from <address>" when the pictures flow. A board that was off
needs its boot time, about 20 s, before macOS shows its network port; positions resume a few seconds after that.
A `lost` that the locate service set stays until the locate service is ready again.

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

Install the updated control bridge and tracker once, and again after updating their sources:

```sh
python3 -m robomap.station.polybot_install --config station.toml
python3 -m robomap.station
```

The installer asks for the Pi account's sudo password. It installs a root-owned helper and a sudo rule permitting
only `/usr/bin/python3 -I /usr/local/libexec/robomap-polybot-control.py`, not an unrestricted shell. The pairing
key stays on the Pi. It also installs the maintained tracker from `robomap/devices/polybot_tracker/` and its
support modules, backs up the previous files, and restarts only the tracker with face tracking enabled.
This is a supervised hardware deployment: the head can move to track faces and run its behavioral loop. If
`/etc/cerberus-motors-disabled` exists, the tracker remains stopped; the installer never clears that marker.
It does not restart the camera, record speech, or modify the S3. The helper still uses the tracker's existing
guarded PWM/eye ownership rather than writing actuators itself.

The tracker also sets the camera controls for its mode. With face tracking on it uses gain 50, brightness 12 and
backlight compensation 2: the face detector needs them in a dim room. In forward idle it uses the camera
defaults (gain 0, brightness 0, backlight compensation 1), because the sensitive settings clip a bright hall to
white and the station then cannot locate the robot. The installer removes the older drop-in
`robot-control-gui.service.d/camera-sensitivity.conf`, which set the sensitive values at each start of the robot
dashboard, and keeps a copy with the other previous files.

Face tracking is **enabled on every tracker start, restart and boot**. The existing face-steering,
greetings, expressions/search and cutaway behavioral loop runs automatically. Explicitly disabling tracking
holds the calibrated boot home reported by `gimbal-hardware-pwm home` (the commissioned robot: pan 1500 µs,
tilt 900 µs), with autonomous behaviors off. Explicit gimbal, emotion and prompt overrides remain available.

Call `face_tracking` with `{"robot":"polybot","enabled":true}` to restore the existing behavioral loop, or
`{"robot":"polybot","enabled":false}` to cancel its motion and return forward. The flag is not saved across
process restarts: a restart re-enables tracking. Release/resume/STOP preserve the selected mode. `face_tracking_enabled`, `idle_pan_us` and
`idle_tilt_us` in fresh robot state show the actual selected mode and default; a command receipt alone does
not prove that the head has reached that position. An older tracker without mode support must be upgraded.

The robot appears in Fleet even without a localization camera; its position remains unknown until a real camera
supplies one. The dashboard and agent use the same tools:

| Tool | Controls |
|---|---|
| `emotion` | `curious`, `delighted`, `surprised`, `love`, `sleepy`, `angry`, `sad`, `excited` |
| `gimbal` | `aim` with normalized integer pan/tilt -1000..1000 and a finite 0.1..10-second hold; `release`, `resume`, `nod`, `shake`, `scan` |
| `prompt` | `start`, `finish`, `cancel` for the existing onboard-microphone dictation override |
| `face_tracking` | `enabled: true` restores the behavioral loop; `enabled: false` returns to static forward idle; default true, including after restart |
| `imu_mode` | `enabled: true` lets the voice stick steer the gimbal; `enabled: false` ends it and releases the gimbal |

For example, the agent calls `emotion` with `{"robot":"polybot","mode":"curious"}`. A gimbal aim is bounded:
`{"robot":"polybot","action":"aim","pan":200,"tilt":0,"seconds":0.25}`. The dashboard's held controls refresh
short holds and release when you let go, leave the page, or lose focus. Existing calibrated limits, centering,
slew and the tracker's 450-ms lease remain authoritative. A busy handheld or another owner is a refusal, not
permission to steal control. After a lost or uncertain reply, inspect state instead of blindly repeating an action.

Prompt Start deliberately activates the Pi microphone's existing dictation workflow; Finish submits its captured
text to the existing onboard agent, and Cancel drops an unsubmitted prompt. Acceptance is not completion of the
agent's work. Opening the dashboard does not start recording.

**STOP is not motor power-off for Polybot.** It ends station overrides and blocks new station commands until
Release STOP. Releasing an override returns to the selected mode: forward idle by default, or onboard autonomy
only after explicit face-tracking enable. Disable face tracking when you want it to stop steering. Use the
robot's physical/operator safety controls for an emergency. The transport-inhibit marker
`/etc/cerberus-motors-disabled` is never bypassed or cleared by this integration.

### IMU mode: the voice stick steers the head

In IMU mode, the [voice stick](#the-voice-stick-m5stack-sticks3) aims the Polybot head with its motion sensor. It
can aim the lamp head instead ([paired control of the lamp](#paired-control-of-the-lamp-moves-and-imu-mode)); IMU
mode steers one robot at a time.
The stick needs the `[inbox]` token of `station.toml`; the station then logs `inbox for the IMU mode of the voice stick`.

1. Press **IMU mode on** on the dashboard, or ask the agent. The agent calls `imu_mode` with
   `{"robot":"polybot","enabled":true}`.
2. Within 1 s, the stick shows the title "IMU mode" and "IMU" in its status line.
3. Hold the stick flat, with the screen up and the top of the screen toward the head's forward: the head looks
   forward. Turn the stick right or left, and the head pans. Tilt the top of the screen up or down, and the head
   tilts. The turn of the stick at the first reading is the centre of the pan; a flat stick always aims at tilt 0.
4. Press the side button (B) to make the present turn the new centre of the pan.
5. Turn IMU mode off: **IMU mode off**, `imu_mode` with `enabled: false`, gimbal release or resume,
   face tracking disable, or STOP.

A turn of 40° to one side aims at pan ±1000, and an elevation of 30° aims at tilt ∓1000. Each aim holds
0.5 s. When the stick is silent for 0.6 s, the station sends no more aims, and the head returns to its selected
mode after the hold. IMU mode stays on, and the next reading aims again. While IMU mode is on, the station refuses
gimbal aims, and a prompt can get the answer busy. An emotion, nod, shake or scan pauses the aims: the station
releases the gimbal, plays the expression, and aims again when the expression ends. `imu_mode` in the robot state
shows the stick (`live` or `silent`), `paused`, the last accepted aim and the last problem. The stick drifts slowly
about the vertical: press B to centre again.

Expressions play one at a time, with or without IMU mode. The tracker plays an emotion for about 7 s, and a new
expression would cut it short. So a second `emotion` (or nod, shake, scan) call waits until the expression of the
first ends, up to 50 s, and then starts. Calls that arrive together play in the order of arrival.

### Verify without moving or recording

```sh
python3 -m unittest tests.test_polybot_tracking tests.test_polybot_settings tests.test_polybot_control tests.test_polybot_station tests.test_station tests.test_voice -v
curl --fail http://127.0.0.1:8780/api/state
```

The configured robot should report `link: "ok"` and `state_live: true`; without a localization camera its
`pose` remains null. MCP `tools/list` exposes `emotion`, `gimbal`, `prompt`, `face_tracking` and `imu_mode`. Opening, refreshing or leaving an
untouched control panel must send no `/api/command` requests. A supervised `gimbal` request with
`action: "release"` checks real tracker acknowledgment without sending ARM/AIM or starting dictation.
Physical aiming, emotions and microphone capture require separate operator-supervised acceptance; software
tests do not establish actuator movement or completion. No service restart is needed to verify the bridge.

For operator-supervised mode acceptance, enable tracking, disable it, and wait for fresh mode state to become
false and both PWM positions to match the reported idle home. Repeat a tracker-process restart while enabled:
the new process must start disabled and park at that home without loading vision. Check physical PWM readback,
not just an acceptance receipt. A process-restart check does not claim that a full robot reboot was exercised.

## The shoulder robot (Orange Pi)

The shoulder robot is a camera on a gimbal (yaw and pitch) that a person wears. Its program on the Orange Pi
(`robot-control-gui.service`) serves a dashboard on port 8765 of the Pi loopback.

1. In `station.toml`: add a push `[[camera]]` for its camera and a `[shoulder]` section with the ssh address of
   the Pi and the name of that camera. For commands, give the camera to `[polybot] camera` instead (see Polybot).
2. Install the camera sender on the Pi as a service. It needs OpenCV (`sudo apt install python3-opencv`). The
   service starts at boot and starts again after each end. The Pi reboots by itself, and a sender started with
   `nohup` does not come back: the dashboard then shows no picture of the robot.

   ```
   scp robomap/devices/camera_push.py robomap/devices/camera-push.service orangepi@<Pi>:
   ssh -t orangepi@<Pi> 'printf "POST=%s\nTOKEN=%s\n" \
       "http://<Mac address>:8781/api/picture?camera=shoulder-camera" "<token>" \
     | sudo install -m 600 /dev/stdin /etc/robomap-camera-push.env \
     && sudo install -m 644 camera-push.service /etc/systemd/system/ \
     && sudo systemctl daemon-reload && sudo systemctl enable --now camera-push'
   ```

   Read its log with `journalctl -u camera-push`. When the address of the Mac changes, change `POST` in
   `/etc/robomap-camera-push.env` and run `sudo systemctl restart camera-push`.

   The face tracker of the robot holds the USB camera, so the sender reads the stream of the robot dashboard.
   That stream is 640x480, and `--width` and `--height` do not change it.

   The calibrated focal length of this camera is 513 px at 640x480: `focal_px = 513.0` in its `[[camera]]`.
   It comes from a 4-minute walk on 2026-12-05. A new camera or a new picture size needs its own value: see
   [Calibrate a camera](#calibrate-a-camera).

   The pictures of this camera give 10 to 20 inliers where a MaixCAM2 gives 50 to 100. Set `min_inliers = 12` in
   its `[[camera]]`, and read [No fix for a camera](#no-fix-for-a-camera).
3. The station opens an ssh tunnel to the Pi and reads `GET /gimbal/tracking/state`. The dashboard shows the
   robot at the position of its camera, with the tracking state.

The station sends no command to this robot.

## The robot arm

Add the `[arm]` section to `station.toml`. The station then runs `robomap/devices/arm_sidecar.py` on the arm
computer over ssh. The agent can make the arm wave ("wave" in the chat) and draw the graph of a function in the air
("graph x squared", by chat or by voice).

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
3. On the Mac: `python3 -m robomap.station.motion wave --seconds 12 --host pablo@192.168.117.117` (the ssh address of the rig). The Mac counts down aloud.
4. Raise the arm, wave, and bring it back to the rest pose before the take ends. Ctrl-C ends the take early.
5. The tool prints the range and the top speed of each joint. Answer `y` to keep the take, then restart the station.

The tool only listens to `can0`. Every take also goes to `data/motions/`. The sidecar refuses a wave that turns a
joint faster than `TOP_DEG_S` in `arm_sidecar.py`, and it keeps each joint inside `LIMITS_DEG`.

## The SO-101 arm

The SO-101 is the Seeed Studio SO-ARM101 follower arm of LeRobot: six Feetech STS3215 servos on one bus, with a bus
servo board on the USB cable of the Mac. The station runs `robomap/devices/so101_sidecar.py` on the Mac. The
sidecar has the protocol of `arm_sidecar.py` and needs only the Python standard library. The agent can make the arm
wave ("wave with the so101" in the chat). The SO-101 draws no graphs.

1. Assemble and calibrate the arm once with LeRobot, as the
   [Seeed Studio guide](https://wiki.seeedstudio.com/lerobot_so100m_new/) shows (`lerobot-calibrate`). The
   calibration writes the homing offset and the range of each joint into its servo. The sidecar reads the range
   from the servos, so it needs no file of LeRobot.
2. Find the serial port: `ls /dev/cu.usbmodem*`.
3. Add `[so101]` with `port = "/dev/cu.usbmodem..."` to `station.toml`, then restart the station. The SO-101 shows
   in the Robots section of the dashboard with the angle and the temperature of each joint.

Stand next to the arm, with its power plug in reach, each time it can move. STOP on the dashboard takes the arm back
to the pose where the wave started, then the motors switch off. The sidecar does the same when the station is silent
for 2 s. When a servo reports a fault or a joint does not follow its target, all motors switch off at once. A raised
arm then falls. A voltage fault must last 0.1 s first (`VOLTAGE_S`): the servos at the end of the bus (J5, J6) read
single samples below their limit of 4.0 V on a good 5 V supply. A voltage fault that lasts means a weak supply or
a loose cable on the bus.

### The limits of a wave on the SO-101

The sidecar refuses a wave before a motor switches on when the wave breaks one of these limits. The values are in
`so101_sidecar.py`.

| Limit | Value |
|---|---|
| Angle of each joint | the range that the LeRobot calibration wrote into the servo, plus at most 3° (`SLACK_DEG`) for a joint at its end stop |
| Speed of each joint (`TOP_DEG_S`) | J1 to J3 120°/s, J4 to J6 180°/s |
| A turn across ±180° in the wave | refused: the servo cannot follow it |
| A servo that counts a hidden turn | the sidecar clears the count; when the count stays, it refuses the wave |

A hidden turn comes from a joint that a hand turned across ±180° while the motors were off. Only the wrist roll (J5)
can turn that far. The STS3215 then keeps an extra turn in its count, and its position controller uses that count:
with the motors on, it drives a whole turn away from a goal at its own position
([LeRobot issue 5324](https://github.com/huggingface/lerobot/issues/5324)). Before each wave the sidecar reads the
count, and a short switch to velocity mode clears it. When the sidecar refuses with "count a turn", switch the power
of the arm off and on.

### Record a wave on the SO-101

The SO-101 needs no leader arm: a person moves it by hand, with the motors off, and the tool records the angles.

1. Stop the station: one program at a time can use the serial port.
2. Run `python3 -m robomap.station.so101 so101-wave --seconds 12`. The Mac counts down aloud.
3. Lift the arm, wave with the wrist (J4), and bring the arm back to its start pose before the take ends. Do not
   turn the wrist roll (J5) across ±180°. Ctrl-C ends the take early.
4. The tool slows down a take that is too fast for `TOP_DEG_S`, prints the range and the top speed of each joint,
   and asks to keep the take. Answer `y`, then start the station.

Every take also goes to `data/motions/`.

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

## Simulated far ends

A configured robot can run on a simulator of the station, so a person can debug the station, the dashboard and the
agent with no robot online. The station adapter of the robot stays the same; only the far end is simulated:

| Robot | Simulator (`robomap/station/simulated/`) |
|---|---|
| `[arm]` | `arm.py`: a local program that speaks the protocol of `arm_sidecar.py` and plays the wave and the drawings in real time |
| `[so101]` | `so101.py`: a local program that speaks the protocol of `so101_sidecar.py`, with the ranges of a calibrated SO-101, and plays the wave in real time |
| `[polybot]` | `polybot.py`: the control code of `polybot_sidecar.py` with a simulated tracker |
| `[gorino]` | `gorino.py`: an Onboard Console on 127.0.0.1 with a simulated body that walks on the floor plan |
| `[lamp]` | `lamp.py`: a simulated bridge and control link of the lamp |
| `[[robot]]` | a simulated robot of `sim.py` that walks at random on the floor plan |

1. To start a robot on its simulator, add `simulated = true` to its section of station.toml.
2. To switch at run time, use the **Simulated** switch on the card of the robot in the Robots section. The switch
   stops the running task of the robot. The card of a simulated robot has a dashed border, and its kind ends in
   "simulated". The event log shows each switch.
3. The station refuses the switch of a Gorino during its walk run (end the walk run first), and of a lamp during a
   `lamp_move`.
4. The simulator of the Gorino and of a `[[robot]]` gives the positions of the camera of that robot. Their marker is
   a square, as for the other simulated robots. While the switch is on, the station drops the answers of the real
   locator of that camera. The Gorino and a `[[robot]]` need the floor plan, so the playback or a locator must run.
5. `get_state` shows `"simulated": true` for a simulated robot, so the agent can tell a person that it did not
   move the real robot.

## Gorino (a robot that walks on two legs)

The Gorino M3 walks on two legs and has a camera in its head. Its Onboard software serves the Onboard Web Console
(<https://mimicverse.github.io/gorino/onboard.html>). The station uses that Console: it reads the pictures of the
camera, and it sends the walk speed. The Console has no interface for other programs, so the station sends the
same requests as the page of the Console, as release `m3-linux-v0.2.1` has them. After an update of Onboard, check
the steps below with the robot on its stand.

**State: the station part passes its tests against a fake Console. Nobody tested it on the robot yet.** For the
first sessions, keep the robot on its stand or on its safety line, and keep a person at the robot.

A robot whose software has no such Console walks with the program `m3` from a terminal. For that robot, see
"A robot without the Onboard Web Console" below.

### Set it up

1. Start Onboard on the robot. Open the Console in a browser on the Mac. When the browser warns about the
   certificate, the station refuses the Console too: save the certificate of the Console as a file, and give the
   file as `ca_file`.
2. Add the camera and the robot to `station.toml`:
   ```toml
   [[camera]]
   name = "gorino-head"
   kind = "gorino"
   focal_px = 600.0                      # measure it: see "Calibrate a camera"

   [gorino]
   console = "https://gorino.local:8443"   # the address of the Console, without a path
   camera = "gorino-head"
   ```
   `station.example.toml` lists the other settings: the speed (0.2 m/s), the turn rate (20 degrees per second) and
   the distance from the walls (0.5 m).
3. Start the station. The card of the robot shows `link ok` and `console: Board runtime`. The Feeds tab shows the
   pictures of the head camera. The station sends no motion yet.
4. Measure `focal_px` with a recorded walk ("Calibrate a camera"). Carry the robot, or move it on its stand, for
   that walk: the station does not need a walk run for the pictures.

### Walk

1. Prepare the robot for the walk skill (`bipedal_walk`) as the Onboard documentation says. Keep free floor around
   the robot.
2. Press **Start walk run** on the card of the robot and confirm. The robot takes its own weight and stands. The
   card shows `walk run: stands, ready for a task` within 30 s.
3. Press **Go to**, then click the floor. Or press **Draw path**, click the points in order, and press **Send
   path**. A dashed line shows the way. The agent sends the same commands (`goto`, `follow`), `walk` for a short
   move, for example "gorino, two steps forward", `walk_straight` for "walk two metres straight", and
   `walk_circle` for "walk in a circle of one metre".
   To walk the robot by hand, without a position: press **Drive with keys** on the card, then hold **W**
   (forward), **S** (back), **A** or **D** (turn left or right). Or hold the W, A, S, D buttons of the pad. The
   robot walks at `speed_m_s` and `turn_deg_s` of `[gorino]` while a key is down, and it stands when you let go.
   The page renews the keys 5 times per second, and the station keeps each renewal for 0.6 s: a closed page or a
   lost network makes the robot stand. STOP switches the keys off; press Drive with keys again after Release STOP.
4. **STOP**, a spoken "stop" (the word alone) and the stop tool make the robot stand. The robot keeps its balance and the walk run
   goes on. After Release STOP, the robot takes the next task.
5. To end, hold the robot or put it on its stand. Then press **End walk run** and confirm. The robot switches its
   motors off. The card shows `walk run: not started` when the robot confirmed it.

### What ends a walk run

The end of a walk run switches the motors of the robot off: the robot does not balance any more. These things end
a walk run:

| Cause | Who ends it |
|---|---|
| A person presses End walk run | The station cancels the run at the Console |
| The station stops (Ctrl-C) | The station cancels the run, and waits up to 15 s until the robot confirms |
| The Console started again, or the Console closed the session of the station | The station cancels the run: it does not control the run any more |
| The answer to the start of the run did not arrive | The station cancels the run: it does not know if the robot has the run |
| The station crashed, the Mac sleeps, or the network broke | The Console cancels the run when the heartbeat of the station stops |
| Cancel skill in the Console, or a fault of the robot | The Console or the robot |

So put the robot on its stand before you stop the station, and keep the Mac awake and on a stable network.

### Limits

- The station sees the walls of the floor plan only. It sees no furniture, no people and no stairs. A person
  watches the robot and presses STOP.
- The position of the robot is the position of its head camera. The station steers only with a position that is
  younger than 2.5 s. Without one, the robot stands. After 20 s without one, the task fails.
- The robot turns on the spot until it faces the next point within 30 degrees, then it walks forward. It stops
  within 0.3 m of the end point.
- A walk policy turns a little by itself, so a walk with zero turn rate is not straight. `walk_straight` and
  `walk_circle` correct the turn with the heading of the camera: the planned heading is the heading at the start,
  plus the turn rate times the time. One part of the correction grows with the heading error. The other part, the
  trim, grows with the error over time, so it learns the steady turn of the walk policy. Without a current
  position, the robot walks on without the correction. The time of the walk gives its length: the station does
  not measure the distance.
- The robot takes its speed in steps, so `walk_circle` uses the speed with the nearest radius (forward speed /
  turn rate), and of those the fastest. With the steps of the walk program `m3` and the default settings, the
  radius is 0.33, 0.5, 0.67, 1 or 2 m. One circle of 1 m takes 32 s. A straight or circle walk takes 180 s at
  most.
- The Console gives the range of the speed that the robot takes. The station keeps each speed inside that range
  and inside the settings.
- To try the station without the robot, run Onboard with its MuJoCo simulator and set `target = "simulation"`.
  The simulator has no position in your venue, so `goto` and `follow` are refused: use `walk`. The station
  starts no walk run when the Console is not the one that `target` names.

### A robot without the Onboard Web Console (`target = "m3"`)

Some Gorino robots have no Onboard Web Console that can start a walk. A person starts the walk program `m3`
(`mg-infer-python` of MimicVerse) in a terminal on the robot, and steers the robot with keys. For such a robot,
the program `robomap/devices/gorino_sidecar.py` runs on the robot. It answers the requests of the station as a
Console does, and it presses the keys of the walk program. The dashboard, the agent and the steps of "Walk" stay
the same.

**State: the sidecar passes its tests against a stand-in walk program (`tests/fake_m3.py`). On the robot, it ran
with the stand-in program and the real head camera. Nobody walked the robot with it yet.** For the first
sessions, keep the robot on its stand or on its safety line, and keep a person at the robot.

The sidecar needs two programs on the robot. They are not in this repository:

- `/opt/teleop/m3-session.sh`: the walk session, as a person starts it in a terminal. It pauses Onboard, starts
  `m3` with the task `walk` and the keyboard input, and starts Onboard again when `m3` ends. `--session` names
  another command.
- `/opt/teleop/camrec.py`: the recorder of the head camera. It writes each picture as `frame_<number>.jpg` into
  the folder after `--out`. `--camera` names another command, and `--camera ""` runs the sidecar without the
  camera.

The sidecar needs Python 3.9 or newer, and no other package.

Install it one time, over USB (`adb`) or with `scp`:

```sh
adb push robomap/devices/gorino_sidecar.py /opt/teleop/gorino_sidecar.py
adb push robomap/devices/gorino-sidecar.service /etc/systemd/system/gorino-sidecar.service
adb shell systemctl daemon-reload
```

For each session:

1. Put the robot on its stand in the start pose of the walk program, as for a walk from the terminal.
2. Start the sidecar: `ssh root@<robot> systemctl start gorino-sidecar`. It listens on port 8480 of the robot,
   for programs on the robot only.
3. Open the way from the Mac to that port, and keep this command running: `just gorino-tunnel <robot>`. It
   forwards port 18090 of the Mac to the sidecar through `ssh`. ssh ends when the robot does not answer for 15 s;
   the command prints one line and starts ssh again 2 s later, so a short WiFi drop needs nobody. Ctrl-C ends
   it. With the USB cable: `adb forward tcp:18090 tcp:8480`.
4. Name the sidecar in `station.toml`, and start the station:
   ```toml
   [gorino]
   console = "http://127.0.0.1:18090"
   camera = "gorino-head"
   target = "m3"
   ```
   The card of the robot shows `link ok` and `console: m3 walk session`. The Feeds tab shows the pictures of the
   head camera. No motor moves yet.
5. Press **Start walk run**. The sidecar starts the walk session: Onboard pauses, and the motors go to the HOME
   pose. When the walk program reads keys, the sidecar waits 3 s and presses `v`: the walk policy starts, and the
   robot takes its own weight. The card shows `walk run: stands, ready for a task`. When that takes more than
   30 s, the card shows a note, and the note goes away when the robot stands.
6. Use the robot as "Walk" says. **End walk run** presses `q`: the walk program switches the motors off, and
   Onboard starts again.
7. After the session, stop the sidecar: `ssh root@<robot> systemctl stop gorino-sidecar`.

What is different from a robot with the Console:

- The walk program takes the speed in steps: 0.1 m/s forward, and 0.1 rad/s (5.7 degrees per second) of turn. The
  station sends the next step towards zero, so the robot is never faster than the task and the settings ask. A
  speed below one step becomes one step. With the default settings, the robot walks at 0.2 m/s or 0.1 m/s, and
  it turns at 0.3 rad/s (17 degrees per second) or slower. The range is 0.4 m/s forward and backward, and
  1.0 rad/s of turn.
- The card shows the speed that the walk program printed, not the speed that the station sent.
- The sidecar is the program that ends a walk run when the station is silent:

  | Cause | What the sidecar does |
  |---|---|
  | No heartbeat of the station for 1.5 s (`--stand-after`) | It sets the speed to zero: the robot stands in the walk, and the walk run goes on |
  | No heartbeat of the station for 20 s (`--end-after`), for example the Mac sleeps or the `just gorino-tunnel` command ended | It ends the walk run: the motors switch off. The card shows the reason when the station has the link again |
  | The walk program ended by itself, for example the joints were too far from the start pose | The walk run is over. The card shows the last line of the walk program |
  | The sidecar stops (`systemctl stop`) | It ends the walk run, and it waits until the walk program stopped |
  | The sidecar dies | Its terminal closes: the walk program gets a hang-up and switches the motors off |

- The link between the Mac and the robot carries the heartbeat (two per second) and the pictures (about 230 kB
  each). Check it with `ping <robot>`: the answers must stay below 200 ms. With a weak WiFi signal at the robot,
  the heartbeat is late and the robot stands again and again, and the camera of the robot is `lost`. Then use
  the USB cable, or put an access point near the robot. To make the pictures smaller, give the recorder a lower
  quality in `ExecStart` of the service: `--camera "/usr/bin/python3 /opt/teleop/camrec.py --quality 60"`.
- The sidecar cannot see that the robot fell: the walk program prints nothing then. A person watches the robot
  and presses End walk run.
- The output of the walk program of the newest walk run is at <http://127.0.0.1:18090/api/sidecar/log>. The log
  of the sidecar is `journalctl -u gorino-sidecar` on the robot.
- To check a robot without its motors, start the sidecar by hand with the stand-in walk program:
  `python3 /opt/teleop/gorino_sidecar.py --port 8481 --session "python3 /tmp/fake_m3.py"` (copy
  `tests/fake_m3.py` to `/tmp` first). Start walk run, a `walk` task and End walk run then work on the dashboard,
  and nothing moves.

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
Moves and IMU mode ([below](#paired-control-of-the-lamp-moves-and-imu-mode)) use the real lease of the paired
body, not bridge gaze.

The integration is source-inferred and offline-fixture tested only. No lamp was contacted, SDK access
enabled, dependencies installed, or movement/speech verified as part of this change.

### Paired control of the lamp: moves and IMU mode

With the paired control link, the agent can move the lamp (`fleet__lamp_move`), and the voice stick can aim
the lamp head in IMU mode.

The developer bridge has no cancellable body lease, so the control link uses the **current Rust lamp-control**
protocol v1: [`control.md`](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/docs/control.md)
and the [`lampos` SDK](https://github.com/autonomous-ai/lampOS/blob/bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af/lampOS/sdk/python/README.md).
The endpoint is `wss://<lamp host>:7731/v1`, with certificate pinning and owner pairing. There is no
bridge gaze, SSH or direct servo fallback.

1. Run `python3 -m pip install -e '.[lamp,lamp-control]'` in the station environment.
2. In the owner app, enable developer access and request an **owner pairing with the body grant**. Then run
   `python3 -m robomap.station.lamp_pair --config station.toml`. Type the eight-digit one-time code and the
   64-hex certificate fingerprint at its private prompts, never in shell history or TOML. The command pairs
   only; it sends no motion. The private identity is in `~/.config/robomap/lamp-control/`. If more than one
   pairing matches the host, set `[lamp] pairing` to the exact lamp ID.
3. Set `[lamp] control = true` in `station.toml`, and start the station. The lamp then lists `lamp_move` in
   `can`; with an `[inbox]` token it also lists `imu_mode`. Startup and status never pair, move or take a lease.
   The first move or IMU mode on connects with the pairing and checks that the body knows its limits. A missing
   pairing refuses the command with `unpaired` and the setup command. Connecting sends no motion.

#### Moves

Ask the agent, for example "lamp, look to your left, then up". The agent calls `fleet__lamp_move` with one to
six poses: `yaw_deg` from -30 to 30 (positive is the lamp's own right) and `pitch_deg` from -15 to 15 (positive
looks up), in degrees from the standing pose, and `hold_s` from 0 to 2 for each pose. The lampos SDK turns the
poses into one `move` that eases through them and back to the standing pose, within the speeds of the body. A
move lasts 1.5 to 10 s; the SDK refuses longer poses before anything is sent. The body still holds each joint
to its own reach.

The station takes its own body lease for the length of the move, sends the move, waits for the `done` of the
body, and releases the lease. The call answers how the move ended: `finished`, `cut_short` or `dropped`. A lamp
that does not report the end gets the length of the move as its wait. The station refuses a move during STOP,
while IMU mode is on, and while another move plays; it refuses `lamp_gesture` while a move plays. STOP sends
the lamp-control `stop` op, which ends the station's own move at once, and closes the link.

#### IMU mode

The command is the same as for the Polybot: `imu_mode` with `{"robot":"lamp","enabled":true}`, or **IMU mode
on** on the dashboard. IMU mode steers one robot at a time: the station refuses `imu_mode` on the lamp while it
steers the Polybot, and the reverse. Aim with the stick as for the Polybot: turn it for yaw, tilt the top of
the screen for pitch, and press B to centre the yaw again. Turn IMU mode off: **IMU mode off**, `imu_mode` with
`enabled: false`, or STOP.

The first fresh aim takes this station's own 500 ms body lease and captures the live head pose as the centre;
it sends no target. Each later aim renews the lease and sends a `joints` target. A full stick aim (pan or tilt
±1000) is 10° yaw or 5° pitch from the centre. The head moves at most 4°/s, with at most five targets per
second and no catch-up. These bounds are the station's envelope, not the calibrated reach of the lamp; the
body's own reach and easing stay in charge. Acceptance is not arrival: read real body state.

When the stick is silent for 0.5 s, or body state is older than 0.5 s, the station releases the lease. The
lamp then returns to its own pose and life. IMU mode stays on, and the next fresh aim takes a new lease around
the new live pose. A refusal (for example `busy` from another operator), a transport failure, or the loss of
the lease ends the link, and the station turns IMU mode off. Nothing is retried or replayed, and the station
never takes or releases another operator's lease. While IMU mode is on, the station refuses `lamp_gesture` and
`lamp_move`; speech and lights still work. STOP releases the lease and ends IMU mode. Release is **not
emergency motor-off**. The robot state shows the link as `control_link`.

Offline checks: `python3 -m unittest tests.test_lampos tests.test_lamp_control tests.test_lamp_fleet tests.test_lamp_pair`.
Moves and IMU mode of the lamp are fixture-tested only; they were not tested on a lamp.

## Voice commands

A person holds **Hold to talk** on the dashboard (or the T key), speaks, and lets go. The station turns the
speech into text with Parakeet on the Mac, and gives the text to the agent. The agent answers in the chat.

1. Add `[voice]` to `station.toml` (see `station.example.toml`). The defaults run Parakeet with `uv`.
2. Start with `agent/start.sh`. It gives the station the Gateway token (`OPENCLAW_GATEWAY_TOKEN`).
3. Wait for the station log line `voice commands: ready`. The first start downloads the model (2.4 GB). Later
   starts take about 5 s.
4. Press Talk once. The browser asks for the microphone. Allow it.

What the station does with the text:

- A text that is only a stop word ("stop", "halt" or "freeze", also repeated: "Stop, stop!") stops every robot at once,
  before the agent reads the text. A sentence with a stop word, such as "Halt the arm." or "sing Don't Stop
  Believing", goes to the agent as a normal request. This stop is the same as the agent tool `stop`: it does not
  press the STOP button of the dashboard.
- The station gives the text to the agent as the message `Voice: <text>`, after the message that the agent answers
  now. It attaches the state of the station, so the agent can command at once. The dashboard chat shows the message
  and the answer of the agent. The agent answers when the command started, not when the task ended: the voice
  stick shows the end of the task.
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
over WiFi, or over [Bluetooth](#the-stick-over-bluetooth), to the inbox of the station, and the station handles it
like Talk on the dashboard. The screen shows
the text that the station heard: green "Sent" when the agent got it, orange "STOPPED" for a stop word, and red
with the reason for an error. The side button (B) clears the last answer. The full answer of the agent is in the
chat.

After "Sent", the screen shows the outcome of the command. "The agent answers an earlier message first" means
that the agent still works on an older message. Then the screen shows each station tool that the agent called for
the command, and whether the station took it. Green "Accepted" means that the station or the robot took every
command; green "Done" means that every task (a wave, a graph, a goto, a follow or a walk) ended well. Red "Refused"
and "Failed" give the reason, and orange "Stopped" means that STOP or a new task ended a task. Grey "Answered"
shows the answer of the agent when it called no robot tool, for example because it answered a question. Red "No
answer" means that the agent did not answer. The station counts a tool call for a voice command while the agent
answers that command (`station/feedback.py`). The stick asks for the outcome in its posts to `POST /api/stick`, so
it shows a change within about 1 s; it needs its IMU for these posts.

Over WiFi, the stick joins 2.4 GHz networks only. The stick and the Mac must be on the same network, and the stick
must reach port 8781 of the Mac.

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
   the state of the link.

### The stick over Bluetooth

Use Bluetooth where the WiFi is weak. On MUSZ_Welcome, the stick heard the access points at -72 to -78 dBm: at
most 3 of 10 posts of the stick reached the Mac, and a recording of 4 s did not arrive in 33 s. Over Bluetooth
Low Energy, the same recording arrives in 0.5 s. The stick then needs no WiFi, no address of the Mac and no token.
It must stay near the Mac (in the same room).

1. In `station.toml`: add `[stick]`, next to `[voice]` and the `[inbox]` token. The station then runs the Bluetooth
   bridge (`robomap/voice/stick_bridge.py`) and logs `[stick] searching for the voice stick over Bluetooth`. At the
   first start, `uv` downloads the package bleak, and macOS asks to allow Bluetooth for the terminal.
2. Flash the stick as in step 3 above, then change its link. The stick restarts:

   ```
   python3 robomap/devices/stick_setup.py --link ble
   ```

   The status line of the stick shows `Bluetooth...` while no bridge is connected, and `Bluetooth` when the bridge
   is connected. The station logs `[stick] the voice stick is connected over Bluetooth`.
3. Test as in step 5 above. The stick prints `[stick] sent ... over Bluetooth (<bytes> in <time> ms)`, and the
   station logs `[stick] speech: 4.1 s of audio came in 0.44 s`. For a connected stick, `--show` prints the state
   of the Bluetooth link: `ble_interval_ms` (the time between two radio exchanges; macOS gave 30 ms), `ble_rssi`
   (the signal in dBm), `ble_phy` (2 is the 2 Mbit/s radio mode) and `ble_mtu` (the packet size; 517 is the largest).

`--link wifi` goes back to WiFi; the stick keeps its WiFi settings. The stick uses one link at a time: with the
link `ble`, its WiFi stays off. The bridge connects to the first voice stick that it finds, so use one stick over
Bluetooth per station. The Bluetooth link has no pairing and no encryption: a computer in Bluetooth range can
connect to the stick in place of the bridge, and then gets the recordings. The inbox token stays on the Mac.

A recording is at most 30 s; at 30 s the stick sends what it has. A press shorter than 0.4 s sends nothing. The
stick logs the level of each recording (`peak`, `rms`, `clipped`) on its USB serial port: `clipped` above 0 means
that the person spoke too close or too loud.

The stick also steers the head of the Polybot or the lamp in [IMU mode](#imu-mode-the-voice-stick-steers-the-head). For this, it
posts its orientation to `POST /api/stick` on the inbox: once per second while IMU mode is off, and up to 10 times
per second while it is on. Each post waits for the answer, so the link sets the rate: on the WiFi MUSZ_Welcome, a
ping to the stick takes 160 ms on average, and the stick sends about 5 readings per second. While IMU mode is on,
the WiFi of the stick does not sleep, so the battery lasts less. `--show` prints `imu=on|off`, the turn and the elevation of
the top of the screen, and `up`: the up direction in the axes of the IMU (`0,0,1` when the stick lies flat, screen
up; `0,1,0` when the top of the screen points up).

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
same pictures (`pipeline locate`, in `data/map/out/fixes-walk-b_frames_maixcam.csv`).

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

## The locate service

- Data root: `data/map`. The map is `out/neural` (made by `fal_neural_map.py`) with `out/floor.json`. `out/model`
  is the COLMAP map with SIFT features that the neural map takes its camera poses from. Never write them by hand:
  the map tools make them.
- Model weights: `data/map/weights` (about 1 GB: SuperPoint, LightGlue, MegaLoc). `just locator-venv` downloads
  them once from pinned addresses (`WEIGHTS` in `robomap/locator/neural.py`). A locate service loads them from this
  folder only, so it starts without the network. Without the folder it stops and names the missing files.
- Python environment: `.venv-locator`, made by `just locator-venv`. torch and pycolmap each bring their own OpenMP
  library (`libomp.dylib`). Two of them in one process stop it with `OMP: Error #15` or crash it, so the recipe
  links the one of pycolmap to the one of torch. Run the recipe again after an update of pycolmap.
- Each picture: SuperPoint keypoints and a MegaLoc descriptor; LightGlue matches with the `top_near` map frames
  with the most similar MegaLoc descriptor within `radius` metres of the last fix, or with the `top_lost` most
  similar map frames of the whole map while the camera has no fix; then the pose from the 2D-3D matches.
- The SuperPoint weights are for non-commercial use only.
- State of each locate service: `<temp folder>/robomap-live/<camera>.pid`. A service that finds a live process in
  its pid file ends that process first.
- The locate service uses the calibrated focal length that the station gives it (`focal_px` of the camera in
  `station.toml`) and learns nothing.

### Calibrate a camera

A focal length in pixels holds for one picture size. Measure it again after a change of camera, lens or size.

1. Walk through the mapped venue with the camera. `python3 -m robomap.station --record` keeps every picture of a
   live session in `data/sessions/<time>/`. Copy the pictures to a folder under `data/map`, for example
   `walk-c/frames/<camera>`.
2. Run the batch locate on that folder:
   ```
   .venv-locator/bin/python -m robomap.mapping.pipeline locate --frames walk-c/frames/<camera>
   ```
3. The line `[locate] focal length: ... estimated <N> px from <M> frames` gives the value. Use it as `focal_px`
   when M is at least 50.

Calibrated values: MaixCAM2 at 1280x720 745 px (USB stream) and 748 px (body snapshots); the Polybot camera
through its dashboard stream at 640x480 513 px. The head camera of the Gorino has no calibrated value yet.

### No fix for a camera

The dashboard shows the inliers and the matches of each answer. A strong fix needs a pose with at least
`min_inliers` inliers (`station.toml`, default 30).

- Matches under 12 and no strong fix before: the locate service solves no pose, and `min_inliers` changes nothing.
  The picture shares too little with the map. Point the camera at fixed parts of the venue (walls, signs,
  shelves). People, chair backs and the ceiling give no matches. A lower limit than 12 is not safe: false matches
  then give poses with up to 50 inliers that are kilometres from the venue.
- A fix that comes and goes: the view is weak, and the pose has enough inliers in one picture and too few in the
  next. After a strong fix, the locate service keeps the fix for a pose with 6 or more inliers that lies within
  1.5 m of that strong fix and looks within 15° of its heading (`locator/keep.py`). The answer of a kept fix has
  `kept` = true. On 24 pictures of a Polybot that stood still at a weak view, this gave 13 fixes where the strong
  fixes alone gave 5. A picture with 0 to 5 matches still gives no fix: only a better view helps there.
- Matches of 12 to 40 and inliers of 12 to 29: the pose is correct, and the limit of 30 rejects it. Set
  `min_inliers = 12` for that camera. On walk B the poses with 12 to 29 inliers were 0.1 to 1.2 m from their
  neighbours, and the poses with 30 or more were 0.2 m (median). Keep 30 for a MaixCAM2.
- No fix at all for the Polybot camera, with matches of 0 to 5: its settings for face tracking are on.
  The Polybot camera with the settings for face tracking (gain 50, brightness 12, backlight compensation 2)
  clips the bright parts of the hall to white, and gives 0 to 5 matches. The camera defaults gave 4 to 17 matches
  on the same view. The tracker sets the defaults in forward idle, so turn face tracking off for a fix. A robot
  with an older tracker keeps the sensitive settings: run the installer of the
  [Polybot section](#polybot-controllable-shoulderbot) again.

## Build a map

Run these by hand, in this order. Each tool explains its options at the top of its file.

1. Record walk A (the map walk) as video. Extract frames on the Mac: `robomap/mapping/frames.sh walk-a 2`.
   The frames go to `data/walk-a/frames`; `data/map/walk-a` links to them.
2. Build the COLMAP map with SIFT features: `robomap/mapping/fal_remap.py` on a rented GPU, or for a small venue
   `.venv-locator/bin/python -m robomap.mapping.pipeline map --frames walk-a/frames/<loop>`. The map goes to
   `data/map/out/model`.
3. When the walk has breaks (the camera pans along a blank wall): `python -m robomap.mapping.stitch`.
4. Fit the map to the floor plan and the taped points:
   `python -m robomap.mapping.pipeline floor --fps 2 ...`. This writes `out/floor.json`.
   Keep a copy in `venue/floor.json`.
5. Give the map the learned features on fal.ai (needs `FAL_KEY` in `.env`, and `out/model` and its frames uploaded
   as `/data/venue/model.tar` and `/data/venue/frames.tar`):
   `uv run --python 3.10 robomap/mapping/fal_neural_map.py`. The camera poses stay; only the 3D points are made
   again. The result goes to `data/map/out/neural`. `--smoke` checks the setup on 200 frames first.
6. Check with a second walk: `pipeline locate` then `pipeline report`.
7. A walk with the MaixCAM2: `robomap/devices/maixcam_record.sh walk-b`.

## The 3D view

1. Train the splat on fal.ai: `uv run --python 3.10 robomap/mapping/fal_splat.py` (needs `FAL_KEY` in `.env`).
   The result goes to `data/splat/<run>/`.
2. Build the files of the view: `uv run robomap/mapping/splat_clean.py`. They go to `data/venue3d/` (62 MB).
3. Open `http://127.0.0.1:8780/venue3d`. The page loads three.js and Spark from a CDN, so the browser needs the
   internet.

## When something fails

| You see | Cause | Do this |
|---|---|---|
| Camera state `loading` for more than 30 s | The locate service did not start | Read the `[locator <camera>]` lines of the station log. Check `.venv-locator` and `data/map/out/neural`. |
| Camera state `lost` | The locate service or the camera stopped | The station tries again by itself. Check the cable or the WiFi. |
| Camera `ready`, no dot | No picture has a fix: the camera sees a place that the map does not have | Point the camera at the room, not at a wall or the floor. |
| The dot is grey | The newest position is older than 5 s | The same causes as the two rows above. |
| Inbox answers 401 | Missing or wrong token | Use the token of `[inbox]` in `station.toml`. |
| The agent says that it has no tools | The Gateway has the old tools address | Start with `agent/start.sh`: it sets the address at each start. |
| No Talk button on the dashboard | `station.toml` has no `[voice]` | Add `[voice]` and start the station again. |
| "The agent did not get it: The station has no OPENCLAW_GATEWAY_TOKEN" | The station did not start through `agent/start.sh` | Start with `agent/start.sh`. A stop word still stops the robots without the agent. |
| The stick shows "No station" | The stick cannot reach the inbox: another address of the Mac, the station is not running, or the macOS firewall blocks Python | Run `stick_setup.py --ssid ...` again. Check that the station logs `inbox for the voice devices`. |
| The stick shows "Wrong token" | The token on the stick is not the `[inbox]` token | Run `stick_setup.py --ssid ...` again. |
| The stick shows "Voice off" | `station.toml` has no `[voice]` | Add `[voice]` and start the station again. |
| The status line of the stick says `no <WiFi name>` | The stick does not see the network | The stick joins 2.4 GHz networks only. |
| The status line of the stick stays at `Bluetooth...` | No bridge is connected: `station.toml` has no `[stick]`, the station is not running, Bluetooth of the Mac is off, or the terminal has no Bluetooth permission | Read the `[stick]` lines of the station log. Allow Bluetooth for the terminal in System Settings, Privacy & Security. |
| Sending takes many seconds, or the stick shows "No station" on a weak WiFi | The WiFi loses the packets of the stick | Use [Bluetooth](#the-stick-over-bluetooth). |
| The stick does not show "IMU mode" after IMU mode on | The station has no `[inbox]` token, or the stick runs older firmware | Add the token, start the station again, and flash the stick. |
| IMU mode is on, but the head moves late or `imu_mode` shows `stick: silent` | The WiFi delays the posts of the stick (USB log: `IMU mode off (the station answered -11)`) | Move the stick nearer to the access point. `ping <address of the stick>` should average below 200 ms. |
| "the speech service did not start" | `uv` or `ffmpeg` is missing, or the model download failed | Read the `[voice]` lines of the station log. |
| Gorino card: "does not answer as expected" or link lost | The Mac does not reach the Console, or does not trust its certificate | Open the address of `[gorino] console` in a browser on the Mac. Set `ca_file`. |
| Gorino card: the Console says 'MuJoCo simulation' | The Console runs the simulator, but `target = "robot"` | Start Onboard with the robot, or set `target = "simulation"`. |
| Gorino card: "The walk run did not start" | The Console refused the run, for example an older run is not over | Read the reason on the card. End the older run with Cancel skill in the Console. |
| Gorino card: "The robot ended the walk run: ..." (`target = "m3"`) | The sidecar or the walk program ended the run | Read the reason on the card, and the output of the walk program at `/api/sidecar/log` of the sidecar. |
| Gorino card: "needs 'm3 walk session'" | `console` is the address of an Onboard Console, not of the sidecar | Start the sidecar and `just gorino-tunnel`, and name the forwarded port in `console`. |
| Gorino card: "did not confirm the end of the walk run" | The robot did not give its motors back in 30 s | Look at the robot, and at Run details in the Console. The station asks again. |
| Camera of the Gorino is `lost`: "gives no picture" | The Console has no camera stream, or the Mac has no `ffmpeg` | Check the camera in the Console. `brew install ffmpeg`. |
| `/venue3d` says that the files are missing | `data/venue3d/` does not exist | See "The 3D view". |

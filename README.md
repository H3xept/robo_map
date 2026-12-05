# robo_map: a live map of the people and robots in a venue

OpenClaw hackathon project. Each person or robot carries a camera. robo_map finds the position of each camera
on the floor plan, about once per second, and shows all of them on one dashboard. An OpenClaw chat agent reads
the same positions ("where is everyone?") and commands the robots ("wave"), by chat or by voice. The dashboard has
the live picture of each camera, the chat with the agent, and an event log of the commands that the station
received and sent to the robots.

The position comes from the picture alone. A walk through the venue with a camera gives a map (COLMAP, SIFT
features). Each new picture is matched against that map, which gives the camera pose. A fit to the floor plan
turns the pose into metres and a heading.

```mermaid
flowchart LR
  cam["Body cameras<br/>MaixCAM2 on USB or WiFi,<br/>shoulder robot, Gorino"] -- pictures --> station
  subgraph mac["Mac"]
    station["Station<br/>python3 -m robomap.station"]
    agent["OpenClaw agent<br/>(Docker)"]
  end
  station <-- "picture / position" --> halo["Halo: one locate service<br/>per camera, with the map"]
  station --> dash["Dashboard<br/>2D map and 3D view"]
  station <-- tools --> agent
  station <-- commands --> robots["Robot arm,<br/>shoulder robot, Gorino"]
```

## Try it without hardware

You need Python 3.11 or newer. Nothing to install.

```
python3 -m robomap.station --playback venue/sample-session --loop
```

The dashboard opens at http://127.0.0.1:8780/. It plays a recorded walk: one person with a MaixCAM2, located by
the Halo.

## Run it

```
cp station.example.toml station.toml       # then set your cameras and robots
python3 -m robomap.station                 # the station and the dashboard
agent/start.sh                             # the station and the chat agent (needs Docker, OPENROUTER_API_KEY)
```

With [just](https://github.com/casey/just): `just demo` runs the whole stack on the sample walk, and `just up`
runs it with `station.toml`. When the shell has no `OPENROUTER_API_KEY`, both read it from
`~/.config/zsh-local/secrets.zsh` (or the file in `ROBOMAP_SECRETS`). When the checkout has a `.venv` (for
example with `python3 -m venv .venv && .venv/bin/pip install -e '.[lamp]'`), both run in it. `just station` runs the
station without the agent, and `just board install <camera>` puts the snapshot app on a MaixCAM2 that is worn on the
body.

[docs/runbook.md](docs/runbook.md) has the steps for each camera and robot, the acceptance test, and how to
build a map.

For Polybot controls, add `[polybot]` to `station.toml` and deploy its bridge and default-off tracker with
`python3 -m robomap.station.polybot_install --config station.toml`. This restarts the tracker into calibrated forward idle.
See the [Polybot setup](docs/runbook.md#polybot-controllable-shoulderbot).

For the Autonomous lamp, add `[lamp]` with `host = "lamp-340d.local"` and install only the optional
client with `python3 -m pip install -e '.[lamp]'`. The label suffix is a device identity, not a password.
See [lampOS setup and safety](docs/runbook.md#lampos-autonomous-lamp) before enabling SDK access.

## What it supports

| Device | How it connects | State |
|---|---|---|
| MaixCAM2 on the USB cable of the Mac | The station starts the camera program over ssh | Works |
| MaixCAM2 worn on the body, on a power bank | A snapshot app on the board starts at boot and posts the steadiest frame with gravity and IMU samples over WiFi; `python3 -m robomap.station.board install` sets it up | Gives the position and heading of the wearer, and an IMU fused path at 10 positions per second |
| Shoulder robot (`[shoulder]`, read-only; Orange Pi, camera on a gimbal) | Pictures over WiFi; the station reads its tracking state | Position and state only; use `[polybot]` below for controls |
| Polybot / shoulderbot | A fixed SSH control bridge uses the existing tracker owner and its authenticated protocol | Forward-facing idle by default; MCP face-tracking enable/disable, eight emotions, bounded gimbal override/gestures, prompt controls, and IMU mode (the voice stick steers the head) |
| Robot arm (reBot Arm B601-DM) | The station runs a sidecar on the arm computer | Optional; the agent can make it wave, and draw the graph of a spoken function such as "x squared" in the air |
| Gorino M3 (`[gorino]`; walks on two legs, camera in its head) | The station uses the Onboard Web Console of the robot: it reads the camera pictures and sends the walk speed | Optional; a person starts and ends each walk run on the dashboard, then the dashboard and the agent send `goto`, `follow`, `walk`, `walk_straight` and `walk_circle`. A robot without that Console gets `robomap/devices/gorino_sidecar.py`: it answers as a Console and presses the keys of the walk program `m3`. Tested against a fake Console and a stand-in walk program only: nobody walked the robot with the station yet. See the [Gorino setup](docs/runbook.md#gorino-a-robot-that-walks-on-two-legs) |
| Autonomous lamp (current Rust lampOS) | Official developer kit, Foxglove JSON bridge on port 8765; a paired lamp-control link for moves | Agent state, skill-priority gestures, borrowed ring and exact speech; with `[lamp] control` and a body pairing, agent moves (look left, up, turn) through `lamp_move`. Source/fixture verified only, no live hardware test |
| Voice commands (microphone of the Mac) | Hold Talk on the dashboard; Parakeet on the Mac writes the text for the agent | Optional (`[voice]`); the spoken word "stop" alone stops the robots at once |
| Voice stick (M5Stack StickS3) | Hold the front button and speak; the stick sends the audio to the station over WiFi | Optional (`[voice]` and an `[inbox]` token); tested on the stick. In IMU mode it also aims the head of one robot: the Polybot (`[polybot]`) or the lamp (`[lamp] control` and a body pairing); both need an `[inbox]` token and are not yet tested on the robot |
| Simulated robots | Press + Sim robot on the dashboard; the station moves them on the floor plan | Up to 6; each walks at random until the dashboard or the agent sends goto (a setpoint) or follow (a path) |

## Where things are

| Path | Content |
|---|---|
| `robomap/station/` | The station: one process on the Mac. Pictures in, positions out, dashboard, agent tools, robots. |
| `robomap/locator/` | The locate service that runs on the Halo, one per camera |
| `robomap/voice/` | The speech service for voice commands (Parakeet), a child process of the station |
| `robomap/mapping/` | Tools that build the map and the 3D view |
| `robomap/devices/` | Programs that run on the MaixCAM2, on the Orange Pi, on the arm computer and on the voice stick |
| `agent/` | The OpenClaw Gateway (Docker) and the instructions of the agent |
| `venue/` | The floor plan, the map-to-plan fit, and one sample session |
| `tests/` | Unit tests without hardware: `python3 -m unittest discover -s tests -t .` |
| `docs/architecture.md` | How the parts work together, and why |
| `docs/runbook.md` | How to run each part |
| `docs/research/` | Seven notes with sources, from the start of the project |
| `docs/archive/` | Old plans. They describe earlier designs, not the code of today. |
| `data/` | Walk videos, frames, map builds, splats, sessions. Not in git. |

## History

The tag `hackathon-snapshot` is the state at the end of the hackathon, before the cleanup. It also holds what
the cleanup removed: the simulated robots with their walk commands, the MuJoCo simulation, the swarm
controller, and the WiFi signal tools (`m1/tools/wifi_*`). Read an old file with
`git show hackathon-snapshot:<path>`.

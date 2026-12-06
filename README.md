<div align="center">

# robo_map

**A live map of every person and robot in a venue, located from camera pictures alone, and an AI agent that can see the map and command the robots.**

[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Python](https://img.shields.io/badge/python-%E2%89%A53.11-3776ab.svg)](https://www.python.org)
[![Dependencies](https://img.shields.io/badge/station%20dependencies-none-brightgreen.svg)](#requirements)
[![OpenClaw](https://img.shields.io/badge/agent-OpenClaw-e8590c.svg)](https://docs.openclaw.ai)
[![Built at](https://img.shields.io/badge/built%20at-OpenClaw%20hackathon-6e5494.svg)](#history)

</div>

Each person or robot carries a camera. robo_map finds the position of each camera on the floor plan, about
once per second, and shows all of them on one dashboard. An [OpenClaw](https://docs.openclaw.ai) chat agent
reads the same positions ("where is everyone?") and commands the robots ("wave"), by chat or by voice.

<div align="center">
  <img src="docs/images/dashboard.png" alt="The robo_map dashboard playing the sample walk: the floor plan with twelve taped reference points, one located person with a heading cone, and the fleet panel with people, robots and cameras" width="100%">
</div>

The position comes from the picture alone. There are no beacons, no markers and no WiFi fingerprints. A walk
through the venue with a camera gives a map, and each new picture is matched against that map.

## Features

- **Positions from pictures.** A COLMAP map with SuperPoint keypoints gives the pose of each new picture: MegaLoc
  picks the most similar map frames and LightGlue matches the keypoints. A fit to the floor plan turns the pose into
  metres and a heading.
- **One dashboard.** A 2D floor plan and a 3D view of the venue, the live picture of each camera, the chat with
  the agent, and an event log of every command that the station received and sent.
- **An agent with real tools.** The OpenClaw agent reads the state of the fleet and calls `goto`, `follow`,
  `walk`, `stop`, `emotion`, `gimbal`, `wave`, `graph` and more. Each robot lists the commands it accepts.
- **Voice commands.** Hold Talk on the dashboard, or the button of a StickS3 voice stick. Parakeet writes the
  text on the Mac. The spoken word "stop" alone stops every robot at once.
- **Mixed fleets.** Body cameras, a shoulder robot, a robot arm, a robot that walks on two legs, a desk lamp
  and simulated robots, all on one map. See [What it supports](#what-it-supports).
- **A hard stop.** The red STOP button (or `Esc`) on the dashboard stops all robots.
- **No dependencies for the station.** The station and the device programs use the Python standard library.
  The optional clients are extras in `pyproject.toml`.
- **Playback.** A recorded session plays back with no camera, no robot and no map server.

<div align="center">
  <img src="docs/images/venue-3d.jpg" alt="The 3D view: a Gaussian splat of the venue in walk view, with the plan walls and the live positions panel" width="100%">
</div>

## Requirements

- Python 3.11 or newer. That is all for the [quick start](#quick-start).
- For a live venue:
  - A Mac that runs the station and the dashboard.
  - The locate services run on the same Mac, one per camera, on its GPU (Apple silicon): `just locator-venv`
    makes their environment `.venv-locator` (`pip install -e '.[locator]'` with torch, LightGlue and pycolmap).
  - A [fal.ai](https://fal.ai) key (`FAL_KEY`) for the GPU steps of the map build.
  - Docker and an [OpenRouter](https://openrouter.ai) key (`OPENROUTER_API_KEY`) for the chat agent.
  - The cameras and robots of [What it supports](#what-it-supports).

[docs/runbook.md](docs/runbook.md) lists every tool that each part needs.

## Quick start

Play a recorded walk on the dashboard. Nothing to install:

```bash
git clone https://github.com/H3xept/robo_map.git
cd robo_map
python3 -m robomap.station --playback venue/sample-session --loop
```

The dashboard opens at http://127.0.0.1:8780/. It plays one person with a MaixCAM2, located on an earlier day. The
3D view needs a splat build in `data/venue3d/`, which is not in git (see
[the runbook](docs/runbook.md)).

## Usage

```bash
cp station.example.toml station.toml       # then set your cameras and robots
python3 -m robomap.station                 # the station and the dashboard
agent/start.sh                             # the station and the chat agent (needs Docker, OPENROUTER_API_KEY)
```

### With just

The [justfile](justfile) wraps the common commands for [just](https://github.com/casey/just):

| Recipe | What it does |
| --- | --- |
| `just demo` | The whole stack (station, OpenClaw Gateway, chat) on the sample walk |
| `just up` | The whole stack with `station.toml` |
| `just station` | The station and the dashboard, without the agent |
| `just board install <camera>` | Put the snapshot app on a MaixCAM2 that is worn on the body |
| `just gorino-tunnel <robot>` | The ssh tunnel from the Mac to the sidecar of a Gorino |

When the shell has no `OPENROUTER_API_KEY`, `just demo` and `just up` read it from
`~/.config/zsh-local/secrets.zsh`, or from the file in `ROBOMAP_SECRETS`. When the checkout has a `.venv`
(for example from `python3 -m venv .venv && .venv/bin/pip install -e '.[lamp]'`), both recipes run in it.

### Optional devices

- **Polybot.** Add `[polybot]` to `station.toml`, then deploy its bridge and tracker with
  `python3 -m robomap.station.polybot_install --config station.toml`. The install restarts the tracker with
  face tracking enabled. See the [Polybot setup](docs/runbook.md#polybot-controllable-shoulderbot).
- **Autonomous lamp.** Add `[lamp]` with `host = "lamp-340d.local"`, and install only the optional client with
  `python3 -m pip install -e '.[lamp]'`. The label suffix is a device identity, not a password. Read
  [lampOS setup and safety](docs/runbook.md#lampos-autonomous-lamp) before you enable SDK access.
- **SO-101 arm.** Plug its bus servo board into the Mac, calibrate it once with LeRobot, then add `[so101]` with its
  serial port, for example `port = "/dev/cu.usbmodem5B790811081"`. See the
  [SO-101 setup](docs/runbook.md#the-so-101-arm).

[docs/runbook.md](docs/runbook.md) has the steps for each camera and robot, the acceptance test, and how to
build a map.

## What it supports

| Device | How it connects | State |
| --- | --- | --- |
| MaixCAM2 on the USB cable of the Mac | The station starts the camera program over ssh | Works |
| MaixCAM2 worn on the body, on a power bank | A snapshot app on the board starts at boot and posts the steadiest frame with gravity and IMU samples over WiFi; `python3 -m robomap.station.board install` sets it up | Gives the position and heading of the wearer, and an IMU fused path at 10 positions per second |
| Shoulder robot (`[shoulder]`, read-only; Orange Pi, camera on a gimbal) | Pictures over WiFi; the station reads its tracking state | Position and state only; use `[polybot]` below for controls |
| Polybot / shoulderbot | A fixed SSH control bridge uses the existing tracker owner and its authenticated protocol | Face tracking enabled by default, including after restart; MCP face-tracking enable/disable, eight emotions, bounded gimbal override/gestures, prompt controls, and IMU mode (the voice stick steers the head) |
| Robot arm (reBot Arm B601-DM) | The station runs a sidecar on the arm computer | Optional; the agent can make it wave, and draw the graph of a spoken function such as "x squared" in the air |
| SO-101 arm (Seeed Studio SO-ARM101 follower of LeRobot, `[so101]`) | On the USB cable of the Mac; the station runs a sidecar on the Mac that drives the six Feetech servos | Optional; the agent can make it wave. Tested on the arm: a wave recorded by hand plays from start to end |
| Gorino M3 (`[gorino]`; walks on two legs, camera in its head) | The station uses the Onboard Web Console of the robot: it reads the camera pictures and sends the walk speed | Optional; a person starts and ends each walk run on the dashboard, then the dashboard and the agent send `goto`, `follow`, `walk`, `walk_straight` and `walk_circle`, and the W, A, S, D keys of the dashboard walk it by hand. A robot without that Console gets `robomap/devices/gorino_sidecar.py`: it answers as a Console and presses the keys of the walk program `m3`. Tested against a fake Console and a stand-in walk program only: nobody walked the robot with the station yet. See the [Gorino setup](docs/runbook.md#gorino-a-robot-that-walks-on-two-legs) |
| Autonomous lamp (current Rust lampOS) | Official developer kit, Foxglove JSON bridge on port 8765; a paired lamp-control link for moves | Agent state, skill-priority gestures, borrowed ring and exact speech; with `[lamp] control` and a body pairing, agent moves (look left, up, turn) through `lamp_move`. Source/fixture verified only, no live hardware test |
| Voice commands (microphone of the Mac) | Hold Talk on the dashboard; Parakeet on the Mac writes the text for the agent | Optional (`[voice]`); the spoken word "stop" alone stops the robots at once |
| Voice stick (M5Stack StickS3) | Hold the front button and speak; the stick sends the audio to the station over WiFi, or over Bluetooth (`[stick]`) where the WiFi is weak | Optional (`[voice]` and an `[inbox]` token); tested on the stick over WiFi and over Bluetooth. In IMU mode it also aims the head of one robot: the Polybot (`[polybot]`) or the lamp (`[lamp] control` and a body pairing); both need an `[inbox]` token and are not yet tested on the robot |
| Simulated robots | Press + Sim robot on the dashboard; the station moves them on the floor plan | Up to 6; each walks at random until the dashboard or the agent sends goto (a setpoint) or follow (a path) |
| Simulated far ends | The Simulated switch on the card of a robot links the station to a simulator of that robot in the station (`robomap/station/simulated/`) | The arm, the SO-101 arm, the Polybot, the Gorino, the lamp and each `[[robot]]`; `simulated = true` in station.toml starts a robot on its simulator. The station adapter runs unchanged, so the agent, the tools, STOP and the event log work as with the robot. See [Simulated far ends](docs/runbook.md#simulated-far-ends) |

## How it works

```mermaid
flowchart LR
  cam["Body cameras<br/>MaixCAM2 on USB or WiFi,<br/>shoulder robot, Gorino"] -- pictures --> station
  subgraph mac["Mac"]
    station["Station<br/>python3 -m robomap.station"]
    agent["OpenClaw agent<br/>(Docker)"]
  end
  station <-- "picture / position" --> locator["Locate services on the Mac:<br/>one per camera, with the map"]
  station --> dash["Dashboard<br/>2D map and 3D view"]
  station <-- tools --> agent
  station <-- commands --> robots["Robot arm,<br/>shoulder robot, Gorino"]
```

1. **Map.** A walk through the venue with a camera gives a COLMAP map. A GPU job on fal.ai gives it SuperPoint
   keypoints and MegaLoc descriptors. A fit to the floor plan (`floor.json`) maps the coordinates of the map to
   metres on the plan.
2. **Locate.** The station sends each new picture to the locate service of its camera, a process on the Mac. The
   service matches the picture against the most similar map frames near the last fix, and answers with the camera
   pose.
3. **Show.** The station turns each pose into a position and a heading on the plan, and serves the dashboard on
   the loopback of the Mac.
4. **Act.** The OpenClaw agent calls the station tools over MCP (Model Context Protocol) at `POST /mcp`. The
   station sends each command to the robot and writes it to the event log. STOP on the dashboard goes to the
   robots directly, not through the agent.

[docs/architecture.md](docs/architecture.md) explains how the parts work together, and why. It covers the
path from a picture to a dot, why each camera gets its own locate service, voice commands, the live feeds, the
network rules, and playback.

## Where things live

| Path | What |
| --- | --- |
| `robomap/station/` | The station: one process on the Mac. Pictures in, positions out, dashboard, agent tools, robots. |
| `robomap/locator/` | The locate service, one process per camera on the Mac |
| `robomap/voice/` | The speech service for voice commands (Parakeet), a child process of the station |
| `robomap/mapping/` | Tools that build the map and the 3D view |
| `robomap/devices/` | Programs that run on the MaixCAM2, on the Orange Pi, on the arm computer and on the voice stick |
| `agent/` | The OpenClaw Gateway (Docker) and the instructions of the agent |
| `venue/` | The floor plan, the map-to-plan fit, and one sample session |
| `tests/` | Unit tests without hardware |
| `docs/architecture.md` | How the parts work together, and why |
| `docs/runbook.md` | How to run each part |
| `docs/research/` | Seven notes with sources, from the start of the project |
| `docs/archive/` | Old plans. They describe earlier designs, not the code of today. |
| `data/` | Walk videos, frames, map builds, splats, sessions. Not in git. |

## Development

The tests need no hardware, no GPU and no network:

```bash
python3 -m unittest discover -s tests -t .
uvx ruff check .
```

`tests/fake_m3.py` stands in for the walk program of the Gorino, so the Gorino tests run without the robot.

## History

robo_map started at the OpenClaw hackathon. The tag `hackathon-snapshot` is the state at the end of the
hackathon, before the cleanup. It also holds what the cleanup removed: the simulated robots with their walk
commands, the MuJoCo simulation, the swarm controller, and the WiFi signal tools (`m1/tools/wifi_*`). Read an
old file with `git show hackathon-snapshot:<path>`.

## Contributing

Issues and pull requests are welcome at [github.com/H3xept/robo_map](https://github.com/H3xept/robo_map).
Before you open a pull request, run the tests and `ruff check` above.

## License

[MIT](LICENSE) © Leonardo Cascianelli

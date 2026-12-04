# Plan: one clean repository for the live venue map

Status: **proposal, waiting for approval.** Written 2026-12-05. The questions are in `restructure-plan.html`, which exports the answers as Markdown.

## 1. Goal of the demo

People wear cameras. One dashboard shows the venue from above, with one dot per person, live. The same dashboard has a 3D view of the venue. An OpenClaw agent answers questions such as "where is everyone?".

Walking robots are out: the ones we had broke. Every part that exists only for walking robots leaves the repository.

## 2. Words used in this plan

| Word | Meaning |
|---|---|
| Station | The one program on the Mac. Today it is two programs: the relay (`live.py`) and the fleet hub (`hub.py`). |
| Locator | The service on the Halo computer that turns one picture into a position. Today: `live_service.py`. |
| Camera | A device that sends pictures. A camera has a name; the name is the label of its dot. |
| Fix | A position that at least 30 matched points support. |
| Venue | The floor plan walls, the 12 taped points ("places"), and the transform from map units to metres. |
| Dashboard | The web page of the station. |
| Agent | The OpenClaw chat agent. It reads the station through tools. |

## 3. Survey: what the repository holds today

### Where the work is

| Location | Content | In git? |
|---|---|---|
| `main` | Plans, research notes, `claw/` (fleet hub, robot arm, OpenClaw container) | yes |
| Branch `live-map-maixcam` | The live map (5 files of `m1/tools/`), and `swarmclaw/`, a second fleet controller by a teammate | yes, not merged |
| Branch `gorino-playground` | `sim/`: a MuJoCo world for the Gorino walking robot | yes, not merged |
| Working folder only | The programs that built the map (`stitch.py`, `view3d.py`, `frames.sh`), the 3D splat tools, the WiFi tools, `floor.json`, `plan.json`, two changed plan documents | **no** |

The largest risk today: the programs that built the venue map exist only on this Mac and on the Halo.

### Parts and their state

| Part | Files | State |
|---|---|---|
| Map building (once, on the Halo) | `pipeline.py`, `stitch.py`, `view3d.py`, `frames.sh` | Works. The map exists on the Halo. |
| Locator (Halo) | `live_service.py`, uses functions of `pipeline.py` | Works. Acceptance tests 1 and 2 passed. |
| Camera program (MaixCAM2) | `live_camera.py`, `maixcam_record.py/.sh` | Works with one board on a USB cable. |
| Relay and 2D page (Mac, port 8780) | `live.py`, `live_page.html` | Works for one camera. |
| Fleet hub and fleet page (Mac, port 8790) | `claw/hub.py`, `fleet_page.html` | Works. Reads the relay 2 times per second. Half of it steers simulated robots. |
| Robot arm | `claw/arm_sidecar.py`, part of `hub.py` | Works: the arm waves. |
| OpenClaw agent | `claw/start.sh`, `compose.yml`, `AGENTS.md` | Works. |
| 3D splat | `fal_splat.py`, `fal_remap.py`, `splat_view.py` (port 8781) | Works. A third server that forwards the events of the relay. |
| WiFi positioning | `wifi.py`, `wifi_log.py`, `esp32-backup/`, clock pages | Measured and rejected (8.5 m median error). |
| `swarmclaw/` (branch) | Gorino simulator adapter, Cerberus shoulder robot reader, own dashboard on port 8790 | Reads no positions. Its port collides with `hub.py`. |
| `sim/` (branch) | Gorino in MuJoCo | Walking robot only. |

### Problems to fix

1. **Code outside git.** See above.
2. **Three servers and three pages on the Mac** (ports 8780, 8781, 8790). Two of them only read the first one. A fourth dashboard sits on a branch.
3. **Two fleet controllers** (`claw/` and `swarmclaw/`) with the same job.
4. **Folder names follow the timeline, not the function.** `m1/` means "milestone 1" but holds the milestone 2 code. `m1/tools/` mixes programs for four computers. Code and 1.3 GB of recordings share one folder.
5. **Two sources for the venue.** The relay gets the walls from the Halo. The hub reads `m1/out/floor.json` and `m1/venue-model/plan.json` from the Mac. Git has neither file, so a fresh clone cannot start the hub.
6. **Dead robot code**: simulated robots, `goto`, `walk`, `posture`, steering, arrival reports.
7. **The README describes a system that was not built**: WiFi, a particle filter, a MuJoCo mirror.
8. **One camera only.** The relay starts exactly one board on a USB cable. Several people with cameras need several sources.
9. **Copies**: the ssh password helper (Python and bash), the map-to-metres function, the HTTP reply code, the SVG map code in two pages, the length-prefixed message code in three files, two clock pages.
10. **No tests, no project file, no lint setup.**
11. **7 GB of DJI footage** in `3rd-person/`. Git ignores only the `.MP4` files of it, not the `.LRF` and `.WAV` files.

## 4. Target architecture

One station on the Mac replaces the relay, the hub and the splat server. It has one state, one web server and one dashboard.

```mermaid
flowchart LR
  subgraph Cameras
    usb["MaixCAM2 on USB<br/>(ssh stream)"]
    push["Any device on the network<br/>(HTTP POST of a JPEG)"]
    replay["Replay folder or<br/>recorded session"]
  end
  usb --> tracker
  push --> tracker
  replay --> tracker
  subgraph Station["Station on the Mac (Python standard library only)"]
    tracker["tracker<br/>newest picture wins,<br/>state of each camera"]
    server["server<br/>dashboard, events,<br/>picture inbox, agent tools"]
    arm["arm (optional)"]
    tracker --> server
    arm --> server
  end
  tracker <-->|"one picture, one answer<br/>ssh, no port"| locator["Locator on the Halo<br/>(pycolmap)"]
  server --> dash["Dashboard<br/>2D plan + 3D splat"]
  server <-->|"MCP tools"| agent["OpenClaw agent<br/>(Docker)"]
  mapping["Map building (once)<br/>Halo and fal.ai"] -.->|"model, floor.json"| locator
```

### Repository layout

Folders are named after the place where the code runs.

```
README.md                    what the system does today, quick start, layout
pyproject.toml               project name, Python version, lint and test settings
station.example.toml         hosts and cameras of one setup (the real station.toml stays out of git)
robomap/
  wire.py                    the length-prefixed message format (station and locator share it)
  station/                   runs on the Mac. Python standard library only.
    __main__.py              `python3 -m robomap.station`: reads the settings, starts and stops everything in order
    settings.py              station.toml and the command line
    ssh.py                   one helper for ssh sessions (key or password)
    locator.py               client of the locator: copy the code, start, ask, stop and check
    cameras.py               picture sources: MaixCAM2 on USB, replay folder
    tracker.py               the core: newest picture wins, state and trail of each camera, events
    recording.py             save a session; play a session back with no Halo and no camera
    acceptance.py            the replay report (acceptance tests 1 and 2)
    agent_tools.py           the tools of the agent (Model Context Protocol)
    arm.py                   the robot arm (only with [arm] in the settings)
    server.py                one HTTP server: dashboard, event stream, picture inbox, agent tools
    web/index.html           the dashboard: 2D plan, people, status
    web/venue3d.html         the 3D view of the same state
  locator/                   runs on the Halo, in ~/venue-loc/.venv
    service.py               the live service (was live_service.py)
    localize.py              picture to position: extract, match, solve, to_floor (was part of pipeline.py)
  mapping/                   builds the map once. Halo, fal.ai and the Mac.
    pipeline.py              map, floor, locate, report
    stitch.py  view3d.py  frames.sh
    fal_remap.py  fal_splat.py
    splat_clean.py           makes the splat files of the 3D view (was the first half of splat_view.py)
  devices/                   programs that run on the small computers
    maixcam_stream.py        sends pictures: to the ssh stream, or with --post to the station
    maixcam_record.py  maixcam_record.sh
    arm_sidecar.py
agent/                       the OpenClaw Gateway: start.sh, compose.yml, AGENTS.md, state/ (not in git)
venue/                       small files of this venue, in git: floor.json, plan.json, a sample session
data/                        large files, not in git: walk-a/, walk-b/, out/, splat/, footage/
tests/                       tests of the station that need no hardware
docs/
  architecture.md            the parts, the contracts between them, the coordinates
  runbook.md                 demo day: start, checks, what to do when a part fails
  archive/                   the plans, the PRD, the test summaries, as written during the hackathon
  research/                  the seven research notes
```

### Where each file goes

| Today | Change | Target |
|---|---|---|
| `m1/tools/live.py` (571 lines) | split | `station/__main__`, `ssh`, `locator`, `cameras`, `tracker`, `recording`, `acceptance`, `server` |
| `claw/hub.py` (676 lines) | merge the people state, the agent tools and the arm; remove the robots | `station/tracker`, `agent_tools`, `arm`, `server` |
| `live_page.html`, `fleet_page.html` | merge | `station/web/index.html` |
| `splat_view.py` | split | `mapping/splat_clean.py` (build step, needs numpy) and `station/web/venue3d.html` |
| `live_service.py` | move | `locator/service.py` |
| `pipeline.py` (761 lines) | split | `locator/localize.py` (what the live service uses) and `mapping/pipeline.py` |
| `stitch.py`, `view3d.py`, `frames.sh`, `fal_remap.py`, `fal_splat.py` | move | `mapping/` |
| `live_camera.py` | move, add `--post` | `devices/maixcam_stream.py` |
| `maixcam_record.py`, `.sh`, `claw/arm_sidecar.py` | move | `devices/` |
| `claw/start.sh`, `compose.yml`, `AGENTS.md`, `state/` | move, shorten | `agent/` |
| `m1/out/floor.json`, `m1/venue-model/plan.json` | add to git | `venue/` |
| `m1/walk-a`, `walk-b`, `out`, `preview`, `venue.glb`, `3rd-person/` | move, not in git | `data/` |
| `docs/*.html`, `docs/*.md`, `research/` | move | `docs/archive/`, `docs/research/` |
| `wifi.py`, `wifi_log.py`, `esp32-backup/`, WiFi logs, `clock/`, `clock.html`, `c2-outline.json` | remove from the tree | kept in the tag `hackathon-snapshot` |
| Simulated robots, `goto`, `walk`, `posture`, arrival reports | remove | kept in the tag |
| `swarmclaw/`, `sim/` (branches) | not in the tree of `main` | kept in the tag |

### The contracts between the parts

These stay as they are today. They were tested.

- **Camera to station.** Two adapters, one meaning: "camera `name` took this JPEG". The USB board sends a 4-byte length and the JPEG on its ssh stream. Every other device sends `POST /api/picture?camera=<name>` with the JPEG as body.
- **Station to locator.** One ssh session, no port on the Halo. A message is a 4-byte length, then JSON; a request adds the JPEG. The first message of the locator is `hello` with the walls, the places and the floor transform. The answer holds `fix`, `x`, `y`, `heading_deg` in plan metres.
- **Station to dashboard.** `GET /api/events` is a Server-Sent Events stream. `GET /api/state` gives the same state once.
- **Station to agent.** `POST /mcp` (Model Context Protocol). The tool `get_state` lists each person with the nearest place, the distance and the age of the position.

New parts of the contracts:

- **One venue source.** The `hello` of the locator is the only source of the walls and the places while the station is live. The station reads no venue file. A recorded session stores the `hello`, so playback needs no Halo.
- **Pictures from the network.** The station listens on the Mac only (127.0.0.1), as today. When the settings name a push camera, the picture inbox also listens on the network and asks for a token. The dashboard and the agent tools stay on 127.0.0.1.

### Why these seams

- **Tracker.** All rules about pictures and positions sit behind `submit(camera, jpeg)` and `snapshot()`. The server, the agent tools and the recorder read the same state. The 2 Hz polling between hub and relay disappears.
- **Locator client.** The station sees `ask(camera, jpeg) -> answer`. Two adapters exist: the Halo over ssh, and a recorded session. The tests use the second one.
- **`localize.py`.** The live service and the batch tool call the same functions, so a live position equals a batch position. This is true today; the split makes the shared part visible and the batch tool leaves the live deployment.

## 5. Git plan

1. Merge `live-map-maixcam` and `gorino-playground` into `main`. Add every program and small data file of the working folder as it is. Tag this commit `hackathon-snapshot`. From then on nothing exists outside git, and every removed part can be restored from the tag.
2. One commit per step of section 6.
3. Push `main` only after you approve the result. Deleting the two old branches on GitHub is a separate question.

The Halo keeps its data folder `~/venue-loc/m1` unchanged. The station copies the locator code to a new folder `~/venue-loc/app`. The old `~/venue-loc/m1/tools` stays until you remove it.

## 6. Steps

| # | Step | Check after the step |
|---|---|---|
| 0 | Snapshot commit and tag | `git status` is clean; the tag holds all code |
| 1 | New folders, pure moves, `pyproject.toml`, `.gitignore`, `venue/`, `data/` | Lint passes; every program starts with `--help` |
| 2 | `wire.py`, `locator/localize.py` split from `pipeline.py` | The locator starts on the Halo and sends `hello` |
| 3 | Station: split `live.py` into modules, same behaviour | Replay of walk B on the Halo: tests 1 and 2 pass as before (94.9 % within 0.3 m, median 0.9 s) |
| 4 | Merge the hub into the station: people state, agent tools, arm; remove the robots; one dashboard | Tests of the tracker and the server; screenshot of the dashboard |
| 5 | `station.toml`, several cameras, picture inbox with token, `--post` in the camera program | Replay with two camera names at once: two dots; measured time between positions per camera |
| 6 | Record and playback | Playback of the sample session drives the dashboard with no Halo |
| 7 | 3D view inside the dashboard | Screenshot of the 3D view with a live dot |
| 8 | `agent/`: shorter instructions, start script starts the station | Chat: "where is everyone?" names each person and the nearest place |
| 9 | Tests and lint in one command | `python3 -m unittest` and `ruff check` pass |
| 10 | New README, `docs/architecture.md`, `docs/runbook.md`, archive | A fresh clone starts the playback demo with one command |

Tests defend these contracts and need no hardware: newest picture wins; the camera that waited longest goes next; a position older than 5 s is marked old; the trail holds 60 s; the message format round-trips; the picture inbox rejects a bad name and a missing token; `get_state` has the documented shape; a session that was recorded plays back with the same positions.

### What I cannot check alone

- **MaixCAM2 live.** The board is not on the USB cable now (10.15.125.1 does not answer). The live walk (test 4) and the stop check (test 5) need you and the board.
- **Arm.** The computer of the arm answers. I will check the link and the joint report. I will not start a wave unless you stand next to the arm and tell me.
- **A push camera over the venue WiFi.** I can test the HTTP path from this Mac. The test with a real device on the WiFi needs the device.

## 7. Open questions

The HTML page holds the options and my recommendation for each.

1. Which devices are the body cameras, how many, and how do they reach the Mac?
2. One station on the Mac (recommended), or keep the relay and the hub as two programs?
3. Does the OpenClaw agent stay?
4. Does the robot arm stay as an optional part?
5. Simulated robots: remove (recommended), or keep as extra dots?
6. `swarmclaw/` and `sim/`: out of the tree of `main` (recommended)? Is the Cerberus shoulder robot part of the demo?
7. WiFi tools and old plans: tag only, or an archive folder in the tree?
8. The 3D view: second view of the one dashboard (recommended), separate, or dropped?
9. Playback without the Halo as a demo fallback: build it (recommended)?
10. Update rate with several cameras: one locator process (recommended first), or one per camera?
11. Git: push `main`? Delete the old branches on GitHub?

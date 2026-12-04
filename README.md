# robo_map: a live venue map of our robots

OpenClaw hackathon project. The goal is one screen that shows the venue from above, with one dot per robot.

Each robot finds its own position from two sources:

1. **Camera.** A robot photo is matched against a picture map of the venue. The match is precise (often under 1 m), but two places that look alike can give a wrong answer.
2. **WiFi signal strength.** The robot measures the strength of each venue access point. This gives the zone (2 to 5 m), and rejects wrong camera matches.

A particle filter on the main computer combines both answers.

```mermaid
flowchart LR
  walk["Walkthrough video<br/>(once)"] --> colmap["COLMAP<br/>picture map"]
  walk --> radio["WiFi signal map"]
  robot["Robot: MaixCAM2 photo<br/>+ ESP32-S3 WiFi scan"] --> hloc["hloc: match photo<br/>to picture map"]
  colmap --> hloc
  hloc --> pf["Particle filter<br/>on the AMD Halo"]
  radio --> pf
  pf --> screen["Map screen:<br/>one dot per robot"]
  pf --> claw["OpenClaw get_pose<br/>+ MuJoCo mirror"]
```

## Where to start

Read in this order. The HTML pages do not render on GitHub: clone the repository and open them in a browser.

| # | File | What you get | Time |
|---|---|---|---|
| 1 | This README | The idea, the status, the layout | 3 min |
| 2 | [`docs/plan.html`](docs/plan.html) | The plan on one page: three steps, three milestones, beacons | 5 min |
| 3 | [`docs/milestone-1-plan.md`](docs/milestone-1-plan.md) | The current work: steps, pass criteria, kit, Halo status, risks | 10 min |
| 4 | [`docs/guide.html`](docs/guide.html) | The full guide: verdict, options per layer, build order, risks, sources | 20 min |
| 5 | [`research/`](research/) | Seven deep-dive notes with primary sources | as needed |

[`docs/milestone-1.html`](docs/milestone-1.html) is the question form for milestone 1. It holds the round-2 questions and exports the answers as Markdown.

[`docs/claw-controller.html`](docs/claw-controller.html) is the plan for the OpenClaw swarm controller: one chat agent commands all robots. Steps 1 and 2 of 6 are built. Run `claw/start.sh` and type a command in the chat, for example "send robot 1 to point 3". The script needs Docker Desktop and `OPENROUTER_API_KEY` in the shell. When the live map (`python3 m1/tools/live.py`) runs too, the agent also knows where the person with the camera is: ask "where is everyone?". With `claw/start.sh --arm root@192.168.116.102` the agent also commands the real robot arm: type "wave". Stand next to the arm, with its power switch in reach, when you do that.

## Milestones

| Milestone | What happens | Done when |
|---|---|---|
| **1. Walk and check** (current) | People act as the robots. Walk A records the map, walk B is the test. The Halo processes the videos afterwards. Nothing is live. | At 8 of 10 taped floor points, the walk-B position is within 1 m of the walk-A position |
| 2. One live dot | One person carries a MaixCAM2 and an ESP32-S3. The Halo moves one dot on the map screen. | The dot follows the person through the venue |
| 3. Robots and beacons | Real robots send the same reports. OpenClaw and MuJoCo read the same positions. | A new robot shows up as a new dot with no change on the Halo |

## Hardware

| Part | Job |
|---|---|
| AMD Halo (Ryzen AI Max+ 395, Radeon 8060S, 125 GB memory) | The main computer. Builds the maps, locates each robot, serves the map screen. The Python environment lives in `~/venue-loc` on the Halo. |
| Sipeed MaixCAM2 | The camera of a robot. Takes the photos and sends the reports. |
| ESP32-S3 | The WiFi scanner of a robot. A spare board can act as a beacon. |
| Phone | Records the walk videos in milestone 1 |
| Mac | Receives the videos, extracts frames, sends the frames to the Halo |

## Repository layout

```
README.md                 this file
docs/
  plan.html               the plan on one page (start here after the README)
  guide.html              the full guide with sources
  milestone-1-plan.md     milestone 1: steps, pass criteria, risks, open questions
  milestone-1.html        milestone 1 question form (exports answers as Markdown)
  claw-controller.html    the plan of the claw controller, with the test results of each built step
claw/                     the claw controller: an OpenClaw agent commands the robots
  start.sh                one command: starts the fleet hub and the OpenClaw Gateway (in Docker)
  hub.py                  fleet hub: robot state, simulated robots, the tools of the agent, STOP
  arm_sidecar.py          the program that the hub runs on the computer of the robot arm (the wave)
  fleet_page.html         map page of the hub with the STOP button (http://127.0.0.1:8790/)
  compose.yml             the OpenClaw Gateway container
  AGENTS.md               the instructions of the agent
  state/                  OpenClaw settings, chat history and tokens (git ignores this folder)
research/                 deep-dive notes, one topic per file
  01-visual-slam-and-mapping.md
  02-visual-relocalisation.md
  03-wifi-radio-localisation.md
  04-vision-radio-fusion.md      includes the particle-filter pseudocode
  05-mujoco-openclaw-integration.md
  06-esp32-and-amd-halo.md
  07-maixcam2.md
m1/                       milestone 1 data
  c2-outline.json         outline of Hall C2 (OCT-LOFT, Shenzhen) in metres, from OpenStreetMap way 532810255
  walk-a/                 map-walk videos (not in git)
  walk-b/                 test-walk videos, one per camera (not in git)
sim/                      MuJoCo playground: the Gorino M3 robot and its walk policies (see sim/README.md)
  run.py                  starts a walk policy in the MuJoCo viewer
  m3.py                   the robot world and the ONNX policy wrapper
  assets/                 robot model and policies, downloaded on first run (not in git)
```

Videos, extracted frames and COLMAP databases are large. `.gitignore` keeps them out of git. Share them outside the repository, and keep the folder names from the layout above.

## Conventions in the research notes

- Every fact links to the primary source that owns it.
- `[inference]` marks a design conclusion drawn from cited facts.
- `[unverified]` marks a claim with no primary source or no test.

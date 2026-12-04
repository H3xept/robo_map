# MuJoCo and OpenClaw integration for venue robots

Researched 2026-12-04. Every claim links to the primary source that owns it. Claims marked `[inference]` are design conclusions drawn from the cited facts, not statements made by a source.

## Summary

- OpenClaw is an agent gateway. Devices join the gateway as **nodes** and expose commands such as `camera.snap` and `location.get` ([Nodes](https://docs.openclaw.ai/nodes)).
- The built-in `location.get` command returns latitude and longitude from the operating system, with `source: gps|wifi|cell` ([Location command](https://docs.openclaw.ai/nodes/location-command)). The command does not return a pose in a venue map. The venue localiser must be built separately `[inference]`.
- A node can publish its own tools through a **node-hosted MCP server** (MCP = Model Context Protocol) configured under `nodeHost.mcp.servers` in `openclaw.json` ([MCP and skills](https://docs.openclaw.ai/nodes/mcp-and-skills)). A localiser that exposes `get_pose` as an MCP tool is the smallest integration surface `[inference]`.
- `camera.snap` is a snapshot interface, not a video stream. The macOS node waits a default 2000 ms before capture, and photos are recompressed to stay under 5 MB of base64 ([Camera capture](https://docs.openclaw.ai/nodes/camera)). Run the localiser next to the camera and send only the pose through OpenClaw `[inference]`.
- ROSClaw connects OpenClaw to ROS 2 (Robot Operating System 2) robots through `rosbridge` on `ws://<robot-ip>:9090` and supports several robots through namespaces ([ROSClaw repo](https://github.com/rosclaw/rosclaw), [paper](https://arxiv.org/abs/2603.26997)). Use ROSClaw only if the robots already run ROS 2 `[inference]`.
- MuJoCo renders camera images from any camera attached to a simulated body, including depth and segmentation ([renderer source](https://github.com/google-deepmind/mujoco/blob/main/python/mujoco/rendering/classic/renderer.py)). A simulated robot can therefore feed the same localiser as a real robot `[inference]`.
- MuJoCo collision uses the convex hull of a mesh ([Overview](https://mujoco.readthedocs.io/en/stable/overview.html)). A scanned venue mesh works as a visual, but walls need separate box geoms or a convex decomposition for collision `[inference]`.
- MuGS composites a Gaussian-splat scan behind MuJoCo renders, so a simulated camera sees photorealistic venue images ([MuGS](https://github.com/Renforce-Dynamics/MuGS)).

## Concepts

- **OpenClaw Gateway**: the long-running service that hosts the AI agent, the chat channels, and the tool registry. Channel messages land on the gateway, not on nodes ([Nodes](https://docs.openclaw.ai/nodes)).
- **Node**: a companion device (macOS, iOS, Android, or a headless Linux host) that connects to the gateway with `role: "node"` and exposes a command surface through `node.invoke` ([Nodes](https://docs.openclaw.ai/nodes)).
- **MCP (Model Context Protocol) server**: a process that publishes named tools with typed arguments to an agent. A node host starts command-based MCP servers, lists their tools, and publishes the descriptors to the gateway ([MCP and skills](https://docs.openclaw.ai/nodes/mcp-and-skills)).
- **Skill**: a `SKILL.md` instruction file. A node publishes skills from `~/.openclaw/skills`, and the gateway adds them to the agent while the node stays connected ([MCP and skills](https://docs.openclaw.ai/nodes/mcp-and-skills)).
- **MuJoCo**: a physics simulator. A model is an MJCF (MuJoCo XML format) file that lists bodies, geoms, joints, cameras, and actuators ([Overview](https://mujoco.readthedocs.io/en/stable/overview.html)).
- **Digital twin**: a simulated copy of the venue whose robot bodies mirror the real robot poses `[inference: term used in this project]`.
- **3DGS (3D Gaussian Splatting)**: a scene representation made of coloured 3D blobs that renders photorealistic views of a scanned place. MuGS loads 3DGS `.ply` files from COLMAP or Nerfstudio ([MuGS](https://github.com/Renforce-Dynamics/MuGS)).

## Options

| Name | Year | What it does | Needs | License | URL |
|---|---|---|---|---|---|
| OpenClaw node `camera.snap` / `camera.clip` | 2026 | One JPEG or one MP4 clip of at most 60 s per call | iOS, Android, macOS, or Linux node; iOS and Android must be in the foreground | see repo | [docs](https://docs.openclaw.ai/nodes/camera) |
| OpenClaw node `location.get` | 2026 | OS latitude and longitude with `accuracyMeters` and `source` | Location permission; off by default | see repo | [docs](https://docs.openclaw.ai/nodes/location-command) |
| OpenClaw node-hosted MCP server | 2026 | Publishes custom tools from the node machine | `nodeHost.mcp.servers` entry; restart `openclaw node run` after changes | see repo | [docs](https://docs.openclaw.ai/nodes/mcp-and-skills) |
| ROSClaw (`@openclaw/rosclaw`) | 2026 | OpenClaw plugin that exposes ROS 2 topics, services, and actions as agent tools | ROS 2 Humble or newer, `rosbridge_server`, Node.js 18+ | Apache-2.0 | [repo](https://github.com/rosclaw/rosclaw), [paper](https://arxiv.org/abs/2603.26997) |
| MuJoCo classic renderer (`mujoco.Renderer`) | maintained | Offscreen RGB, depth, and segmentation images from a named camera | OpenGL context (EGL or OSMesa on headless Linux) | Apache-2.0 | [source](https://github.com/google-deepmind/mujoco/blob/main/python/mujoco/rendering/classic/renderer.py), [docs](https://mujoco.readthedocs.io/en/stable/programming/rendering.html) |
| MuJoCo Filament renderer (`mujoco.mjrf`) | 2026 | Physically based renderer; the docs recommend it for new applications | OpenGL, Vulkan, Metal, or WebGL | Apache-2.0 | [docs](https://mujoco.readthedocs.io/en/stable/programming/rendering.html) |
| MuGS | 2026 | MuJoCo foreground composited over a 3DGS background | 3DGS `.ply`, `gsplat` on a GPU, a `world_T_gs` 4x4 alignment transform | "Other" (read LICENSE) | [repo](https://github.com/Renforce-Dynamics/MuGS) |
| DISCOVERSE | 2025 | 3DGS-based simulator on MuJoCo physics with a real-to-sim pipeline | GPU | see repo | [site](https://air-discoverse.github.io/), [Real2Sim](https://github.com/discoverse-dev/DISCOVERSE-Real2Sim) |
| Community MuJoCo MCP servers | 2025-2026 | Load a model, step physics, read state, render through MCP tools | Python 3.10+, MuJoCo | varies | [mujoco-mcp-server](https://github.com/Rongxuan-Zhou/mujoco-mcp-server), [mujoco-mcp](https://github.com/Lecoeurdelest/mujoco-mcp) |

## Details

### OpenClaw nodes as robot sensors

A phone, a Mac, or a headless Linux board becomes a node. The Linux node host captures from `/dev/video*` through FFmpeg and needs `camera: { enabled: true }` in the `linux-node` plugin entry ([Camera capture](https://docs.openclaw.ai/nodes/camera)). `camera.snap` and `camera.clip` are classed as dangerous commands on Linux, and the operator must add them to `gateway.nodes.commands.allow` ([Camera capture](https://docs.openclaw.ai/nodes/camera)).

Limits that matter for localisation:

- The interface returns one base64 JPEG per call. No streaming command exists in the camera docs ([Camera capture](https://docs.openclaw.ai/nodes/camera)).
- iOS and Android reject `camera.*` when the app is in the background (`NODE_BACKGROUND_UNAVAILABLE`) ([Camera capture](https://docs.openclaw.ai/nodes/camera)).
- No WiFi scan command appears in the node command list ([Nodes](https://docs.openclaw.ai/nodes)). A WiFi scan needs a custom tool `[inference]`.

### Custom localiser as a node-hosted MCP server

The node host starts a command-based MCP server from `openclaw.json`, lists the tools, and publishes the descriptors to the gateway. A config change needs a restart of `openclaw node run` ([MCP and skills](https://docs.openclaw.ai/nodes/mcp-and-skills)).

Proposed tool surface `[inference]`:

- `get_pose()` returns `{x, y, heading, sigma_m, source, age_ms}` in the venue frame.
- `wifi_scan()` returns `[{bssid, rssi_dbm, channel}]`.
- `list_robots()` returns each robot with its last pose.
- `goto(x, y)` sends a drive target to one robot.

The localiser loop runs continuously beside the camera. The agent reads the latest pose on demand. This split keeps the slow agent turn out of the fast estimation loop `[inference]`.

### ROSClaw

ROSClaw is a set of repositories: `rosclaw-ros2` (robot side), `rosclaw-plugin` (OpenClaw side), and `rosclaw-signaling` (remote sessions). The default path is `OpenClaw Gateway -> @openclaw/rosclaw -> rosbridge -> rosclaw_bringup -> Robot` ([ROSClaw repo](https://github.com/rosclaw/rosclaw)). The paper reports deployment on wheeled, quadruped, and humanoid platforms with four foundation-model backends ([arXiv 2603.26997](https://arxiv.org/abs/2603.26997)). Several robots are separated with `robot_namespace:=/robot1` on the robot and a matching `robot.namespace` in the plugin ([ROSClaw repo](https://github.com/rosclaw/rosclaw)).

Setup cost: ROS 2 Humble or newer on Linux, `colcon`, `rosdep`, `vcstool` ([ROSClaw repo](https://github.com/rosclaw/rosclaw)). ROS 2 has no first-class macOS support, so an Apple Silicon laptop needs Docker or a Linux machine `[unverified]`.

### MuJoCo as simulator and as digital twin

Two uses, and both need the same venue model `[inference]`:

1. **Test bench before hardware.** Place a robot body with a camera in the venue model. Render frames with `renderer.update_scene(data, camera="robot_cam")` then `renderer.render()` ([renderer source](https://github.com/google-deepmind/mujoco/blob/main/python/mujoco/rendering/classic/renderer.py)). Feed the frames to the localiser. Compare the estimate with the ground-truth pose in `data.qpos`.
2. **Live mirror.** Write each real robot's fused pose into the matching body in MuJoCo. The agent and the operator then see all robots in one scene.

Venue geometry:

- MuJoCo loads OBJ and binary STL meshes, and collision uses the convex hull of each mesh ([Overview](https://mujoco.readthedocs.io/en/stable/overview.html)). One mesh of a whole room collides as a solid block `[inference]`.
- Build walls as box geoms traced from the floor plan, and attach the scan as a visual-only mesh `[inference]`.
- For photorealistic camera input, MuGS renders a 3DGS background and composites the MuJoCo robot on top. MuGS needs one rigid transform `world_T_gs` from the MuJoCo world frame to the splat frame ([MuGS](https://github.com/Renforce-Dynamics/MuGS)). The 3DGS frame comes from COLMAP and has no metric scale by default, so the alignment step also fixes scale `[inference]`.

### MuJoCo behind OpenClaw

Community MCP servers expose `load_model`, `step`, `get_state`, and render tools ([mujoco-mcp](https://github.com/Lecoeurdelest/mujoco-mcp), [mujoco-mcp-server](https://github.com/Rongxuan-Zhou/mujoco-mcp-server)). The maturity of these servers is `[unverified]`. A 100-line custom MCP server that wraps one venue model is lower risk than a general server with 65 tools `[inference]`.

## Recommendation for a 1-3 day hackathon

1. **Write one Python process per robot** that owns the camera, the WiFi scan, and the localiser. Expose `get_pose` and `wifi_scan` through a node-hosted MCP server. Reason: the docs give no streaming camera command and no WiFi command, so the fast loop must live outside OpenClaw.
2. **Write one small "venue" MCP server on the laptop** that holds the MuJoCo model, accepts `set_robot_pose(name, x, y, heading)`, and returns a rendered top-down PNG. Reason: one tool call gives the agent a picture of all robots.
3. **Model the venue with box geoms first.** Add the scan mesh or the splat as a visual only after the localiser works.
4. **Use the sim camera as robot zero.** A simulated robot that passes rendered frames to the localiser proves the full chain before a real robot exists.
5. **Avoid ROS 2 unless the robot kit ships with it.** ROSClaw is the correct bridge for ROS 2 robots, but the ROS 2 install costs hours on a non-Linux laptop.
6. **Avoid routing camera frames through `camera.snap` for localisation.** Use `camera.snap` only when the agent must look at a scene.

## Open questions

- Which robots the venue provides, and whether they run ROS 2.
- Whether the OpenClaw phone apps can stay in the foreground on a moving robot for hours.
- Whether MuGS runs on Apple Silicon. The README lists `gsplat`, which targets CUDA `[unverified]`.
- Whether the venue WiFi permits device-to-device traffic between robots and the gateway. Many event networks enable client isolation `[unverified]`.
- The license of the OpenClaw core repository was not checked in this pass.

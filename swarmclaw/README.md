# SwarmClaw

SwarmClaw is the fleet control and monitoring component of [Robo Map](../README.md).
It provides a stdio MCP server for OpenClaw and a separate read-only web
dashboard. Both use the same robot IDs and adapters. Robo Map owns venue
localization; SwarmClaw does not consume pose estimates or draw the venue yet.

| Adapter | Reads | Writes |
| --- | --- | --- |
| `gorino-sim` | Installed skills, Task preflight, Console feedback when configured, original run and handback | Allowlisted managed skills in a qualified MuJoCo profile |
| `cerberus-shoulder` | The Orange Pi dashboard's `/gimbal/tracking/state` | None |

## Quick start: live fleet dashboard

Install [uv](https://docs.astral.sh/uv/) and Python 3.11+. From the repository root:

```sh
cd swarmclaw
uv sync --locked
uv run --locked swarmclaw-dashboard --config fleet.example.toml
```

Open [http://127.0.0.1:8790](http://127.0.0.1:8790). With no robot endpoints
running, both example entries show as unavailable. For a real installation,
copy `fleet.example.toml` to `fleet.local.toml`, set the loopback origins of
your services or SSH tunnels, and pass `--config fleet.local.toml`.
The dashboard shows fresh adapter observations, unreachable endpoints and
sample details. It refreshes every three seconds after a completed survey
while visible. It does not scan the LAN, issue commands, or require OpenClaw
to be running. The dashboard and MCP read the same fleet config and adapter
contract. For a dashboard running on a remote host, tunnel its loopback port
over SSH instead of publishing it.

Venue localization will need timestamped estimates keyed by robot ID in a
shared, named coordinate frame. Network reachability and motion receipts
are not position evidence.

## Start GoRino in MuJoCo

Use the [MimicVerse M3.2 simulation guide](https://github.com/mimicverse/onboard/blob/2af1377e8621bfe3f02fc850fc6e08985d35a227/docs/simulation.md)
and a matching, approved Linux x86-64 bundle (`mujoco-runtime.tar.gz` and
`SHA256SUMS`). It needs the qualified profile, Control/Skill/Console executables,
scene, initial pose, Skill Library, and the selected ONNX policies.

The [M3 Robot Models release](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.1.0)
contains geometry and policies, not the runnable Onboard bundle. Track
[MimicVerse Onboard issue #2](https://github.com/mimicverse/onboard/issues/2)
for the full installer or assembly inputs. The raw MJCF and a standalone
MuJoCo policy viewer do not expose the Console task API this adapter needs.

Robot models, received CAD, and local connection settings are not included
in this directory. Keep any private assets under the ignored `assets/`.

On a Linux x86-64 host, follow the guide to verify and install the bundle. Keep
its launcher running; use the `Console origin` it prints. Verify the model and
initial pose in the Web Console before enabling motion. Use a simulator local
to the MCP process or forward **that same Console port** over a private SSH
loopback tunnel. Onboard validates the exact HTTP host and origin (including
port). The adapter rejects Consoles not labeled `MuJoCo simulation`; never
point `gorino-sim` at a physical robot or a tunnel to one.

Make a copy of the example config as described in the quick start, on the host
that runs the OpenClaw gateway.

Set each `origin` in `fleet.local.toml`. The example ships with motion off.
Run `robot_observe` on `gorino` to check Task preflight and see the installed
skills. Add an installed **manual** skill appropriate to the simulator's
starting pose to `allowed_skills`, then open a new MCP session. The adapter uses
only the preset target in the profile; it cannot set speed, pose, or torques.

## Register with OpenClaw

Run from `robo_map/swarmclaw/` on the gateway host as the gateway user
(`jq` only constructs the registration JSON):

```sh
openclaw mcp set swarmclaw "$(jq -nc --arg root "$PWD" '{
  command: ($root + "/.venv/bin/swarmclaw"),
  args: ["--config", ($root + "/fleet.local.toml")],
  toolFilter: {include: ["robot_list", "robot_survey", "robot_observe", "robot_run_status"]},
  requestTimeoutMs: 50000,
  supportsParallelToolCalls: true
}')"
# Run the live probe with the gateway stopped; it does not command robots.
openclaw mcp probe swarmclaw
```

Install the [SwarmClaw skill](openclaw/skills/swarmclaw/SKILL.md) by copying
the `openclaw/skills/swarmclaw/` directory into the demo agent's workspace
`skills/` directory. Check with `openclaw skills info swarmclaw` and open a new
agent session. Try: “Survey the fleet. Tell me which robots are unavailable
and what we could do without moving anything.” `robot_survey` checks each
endpoint independently and preserves the observations of robots that respond.

Registration above exposes read-only tools. For an isolated **simulator-only**
agent, explicitly expose `robot_run_skill` and `robot_stop` too:

```sh
openclaw mcp tools swarmclaw --include robot_list,robot_survey,robot_observe,robot_run_status,robot_run_skill,robot_stop
```

That filter is a server-wide tool ceiling for this OpenClaw registration, not
per-user approval; don't widen it on a shared gateway. See the
[OpenClaw registry guide](https://docs.openclaw.ai/cli/mcp/registry) for tool
visibility and approval settings. To verify from a simulator-enabled session:

1. Call `robot_survey`, then refresh `robot_observe` for the target. Do not run a
   skill unless preflight and the observations required by your demo are available.
2. Call `robot_run_skill` for GoRino with one `runnable_skills` entry and a
   short hold, e.g. `seconds: 1`. Watch the actual MuJoCo Web Console.
3. A run starts the installed skill, pulses the Console lease, and requests
   cancellation when the hold ends. `robot_stop` can end the current call early
   **in the same MCP process**. It acknowledges a stop request, not release.
4. If handback is unconfirmed, use `robot_run_status` with the returned
   `run_ref` and inspect the original run in the Console. Do not send another
   motion command while handback is unconfirmed. Start/Submit are not replayed
   on lost replies. The upstream lease also expires if the MCP process dies.

The hold window starts at Start acknowledgement. It is not a guaranteed
physical stop time. A Start receipt does not prove motion; a cancellation
receipt does not prove device release. Use observation and handback separately.
OpenClaw owns sequencing and concurrent calls across robot IDs; there is no
fleet-wide transaction, hard synchronization, or background autonomous executor.

### Run live checks

With the qualified profile running and its Web Console open, run:

```sh
uv run --locked python scripts/check_gorino.py fleet.local.toml bipedal_walk
```

The check calls the same MCP tools as OpenClaw: discovery/preflight, refusal
of an unlisted skill, two independent executions of the selected skill, and
readback of each original cancellation receipt and device handback. It stops
on unconfirmed handback. Watch the canvas during each run: look for translation
in a walk or the expected posture change in a transition, then return to
support. Repeat for `quadrupedal_walk`, `bipedal_to_quadrupedal`, and
`quadrupedal_to_bipedal` only with their respective qualified start poses and
a hold appropriate to the profile (`--seconds`, at most 10). Never rerun a
profile in a new world to clear unresolved handback from an earlier trial.

## Cerberus and additional robots

The shoulder robot is Cerberus (Orange Pi 5 Pro and DualEye). Its existing
`robot-control-gui.service` binds port 8765 on Pi loopback. When ready for the
embodied phase, forward it privately (e.g. `ssh -N -L
127.0.0.1:8765:127.0.0.1:8765 <pi-ssh-host>`), then call `robot_observe` on
`cerberus`. Do not expose the dashboard publicly: the same listener has
operator motion routes. This adapter reads dashboard tracking state only, not
face lock, live servo feedback, or gimbal ownership. It does not use the OMP
phone-agent bridge or write to the hardware. Do not start/restart robot services
as part of verifying this read; use an already supervised dashboard.

For another robot, add its configuration variant in `swarmclaw/config.py`,
implement `Observer` and optionally `Motion`, and register it in `Fleet` in
`swarmclaw/fleet.py`. Keep vendor endpoints and action restrictions in the
adapter. An embodied GoRino adapter needs its own explicit mode and acceptance
checks, including local operator stop, limits, loss-of-link behavior, and
physical handback. Do not reuse the simulator config for it.

## Tests and layout

| Path | Purpose |
| --- | --- |
| [`fleet.example.toml`](fleet.example.toml) | Example robot IDs, adapter types, and loopback endpoints |
| [`swarmclaw/`](swarmclaw/) | MCP tools, fleet adapters, and web dashboard |
| [`openclaw/skills/swarmclaw/`](openclaw/skills/swarmclaw/) | OpenClaw operator skill |
| [`scripts/check_gorino.py`](scripts/check_gorino.py) | Live simulator acceptance checks |
| [`tests/`](tests/) | Local regression tests that do not require a robot |

Run the local tests from this directory:

```sh
uv run --locked python -m unittest discover -s tests -v
```

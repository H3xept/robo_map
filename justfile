set positional-arguments

# Where OPENROUTER_API_KEY comes from when the shell does not have it.
secrets := env("ROBOMAP_SECRETS", home_directory() / ".config/zsh-local/secrets.zsh")

# List the recipes.
default:
    @just --list

# The whole stack: the station, the OpenClaw Gateway and the chat. Options go to the station.
up *args:
    #!/usr/bin/env bash
    set -euo pipefail
    # The project environment has the optional clients, such as the lamp extras ('.[lamp,lamp-control]').
    if [ -f .venv/bin/activate ]; then
      source .venv/bin/activate
    fi
    if [ -z "${OPENROUTER_API_KEY:-}" ]; then
      OPENROUTER_API_KEY=$(zsh -c 'source "$1" >/dev/null 2>&1; print -rn -- "$OPENROUTER_API_KEY"' _ "{{secrets}}")
      export OPENROUTER_API_KEY
    fi
    exec agent/start.sh "$@"

# The whole stack on the recorded sample walk: no hardware needed.
demo: (up "--playback" "venue/sample-session" "--loop")

# The station and the dashboard only, without the agent.
station *args:
    python3 -m robomap.station "$@"

# The snapshot app of a MaixCAM2 worn on the body, over the USB cable: install <camera> [--wifi SSID], status, remove.
board *args:
    python3 -m robomap.station.board "$@"

# The way from this Mac to the sidecar of a Gorino that walks with the program m3: keep it running (docs/runbook.md).
gorino-tunnel robot port="18090":
    ssh -N -o ControlPath=none -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
      -L {{port}}:127.0.0.1:8480 root@{{robot}}

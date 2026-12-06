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

# The Python of the locate services and the map tools: .venv-locator with torch, lightglue and pycolmap.
locator-venv:
    #!/usr/bin/env bash
    set -euo pipefail
    uv venv --allow-existing --python 3.12 .venv-locator
    uv pip install --python .venv-locator/bin/python -e '.[locator]'
    # torch and pycolmap each bring a libomp. Two OpenMP runtimes in one process abort (OMP Error #15) or crash,
    # so pycolmap gets the one of torch.
    site=$(.venv-locator/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
    if [ -f "$site/pycolmap/.dylibs/libomp.dylib" ] && [ ! -L "$site/pycolmap/.dylibs/libomp.dylib" ]; then
      mv "$site/pycolmap/.dylibs/libomp.dylib" "$site/pycolmap/.dylibs/libomp.dylib.pycolmap"
      ln -s ../../torch/lib/libomp.dylib "$site/pycolmap/.dylibs/libomp.dylib"
    fi
    .venv-locator/bin/python -c 'import pycolmap, torch, cv2, h5py, lightglue; torch.ones(9).sum(); print("locator venv ready")'
    # The model weights, once: the locate services load them from data/map/weights and never download at start.
    .venv-locator/bin/python robomap/locator/neural.py data/map/weights

# The station and the dashboard only, without the agent.
station *args:
    python3 -m robomap.station "$@"

# The snapshot app of a MaixCAM2 worn on the body, over the USB cable: install <camera> [--wifi SSID], status, remove.
board *args:
    python3 -m robomap.station.board "$@"

# The way from this Mac to the sidecar of a Gorino that walks with the program m3: keep it running (docs/runbook.md).
# ssh starts again 2 s after each end, so that a short WiFi drop needs nobody. Ctrl-C ends the loop.
gorino-tunnel robot port="18090":
    #!/usr/bin/env bash
    trap 'exit 130' INT TERM    # bash runs the trap once ssh has ended: Ctrl-C ends the loop, not only ssh
    while true; do
      ssh -N -o ControlPath=none -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
        -L {{port}}:127.0.0.1:8480 root@{{robot}}
      echo "[gorino-tunnel] the tunnel to {{robot}} ended (ssh exit $?); it starts again in 2 s"
      sleep 2
    done

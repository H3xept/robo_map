#!/bin/bash
# Starts the claw controller on this Mac: the fleet hub, then the OpenClaw Gateway in Docker.
#
#   claw/start.sh                     three simulated robots at robot speed
#   claw/start.sh --walk-speed 1      options go to claw/hub.py
#   CLAW_OPEN=0 claw/start.sh         do not open the two pages in the browser
#
# The first run downloads the OpenClaw image (2.8 GB) and sets OpenClaw up. It needs OPENROUTER_API_KEY in
# the shell. Ctrl-C stops the hub and the Gateway. Delete claw/state/ to set OpenClaw up again.
set -euo pipefail
cd "$(dirname "$0")"

MODEL=openrouter/anthropic/claude-haiku-5.5
HUB=http://127.0.0.1:8790

say() { echo "start: $*"; }
openclaw() { docker compose exec -T gateway node dist/index.js "$@"; }
openclaw_once() { docker compose run -T --rm --no-deps --entrypoint node gateway dist/index.js "$@"; }   # no Gateway yet

if [ -z "${OPENROUTER_API_KEY:-}" ]; then
  say "OPENROUTER_API_KEY is not set in this shell."
  exit 1
fi
export OPENROUTER_API_KEY

if ! docker info >/dev/null 2>&1; then
  say "Docker Desktop is not running. I start it now."
  open -a Docker
  until docker info >/dev/null 2>&1; do sleep 2; done
fi

mkdir -p state/openclaw state/secrets
if [ ! -f state/tokens.env ]; then
  (umask 077
   printf 'OPENCLAW_GATEWAY_TOKEN=%s\nCLAW_HOOK_TOKEN=%s\n' "$(openssl rand -hex 24)" "$(openssl rand -hex 24)" > state/tokens.env)
fi
set -a
. state/tokens.env
set +a

caffeinate -dis -w $$ &          # the Mac stays awake while this script runs
python3 hub.py "$@" &
hub=$!
trap 'kill $hub 2>/dev/null; say "I stop the Gateway."; docker compose stop' EXIT
trap 'exit 0' INT TERM
until curl -sf "$HUB/api/state" >/dev/null; do
  kill -0 $hub 2>/dev/null || { say "The hub did not start."; exit 1; }
  sleep 0.2
done

if [ ! -f state/openclaw/openclaw.json ]; then
  say "First run: I set OpenClaw up. This takes about 1 minute."
  openclaw_once onboard --non-interactive --accept-risk --skip-health --mode local \
    --auth-choice openrouter-api-key --secret-input-mode ref \
    --gateway-auth token --gateway-token-ref-env OPENCLAW_GATEWAY_TOKEN --gateway-bind lan \
    --skip-channels --no-install-daemon
  openclaw_once models set "$MODEL"
  # The agent gets the fleet tools only. The hub may wake the agent. The web chat accepts this Mac only.
  openclaw_once config set --batch-json '[
    {"path": "tools.profile", "value": "minimal"},
    {"path": "tools.alsoAllow", "value": ["bundle-mcp"]},
    {"path": "hooks.enabled", "value": true},
    {"path": "hooks.token", "value": "${CLAW_HOOK_TOKEN}"},
    {"path": "hooks.path", "value": "/hooks"},
    {"path": "hooks.allowedAgentIds", "value": ["main"]},
    {"path": "gateway.controlUi.allowedOrigins", "value": ["http://localhost:18789", "http://127.0.0.1:18789"]}
  ]'
  # This command also tests the link from the container to the hub.
  openclaw_once mcp add fleet --url http://host.docker.internal:8790/mcp --transport streamable-http
  rm -f state/openclaw/workspace/BOOTSTRAP.md      # the first-chat ritual of OpenClaw; the demo does not need it
fi
cp AGENTS.md state/openclaw/workspace/AGENTS.md     # the instructions of the agent

say "I start the Gateway."
docker compose up -d --wait

say "Map page and STOP:  $HUB/"
say "Chat with the agent: http://127.0.0.1:18789/"
if [ "${CLAW_OPEN:-1}" = 1 ]; then
  open "$HUB/"
  # A one-time address that signs this browser in to the Gateway.
  open "$(openclaw dashboard --json | python3 -c 'import json, sys; print(json.load(sys.stdin)["browserUrl"])')"
fi
say "Ready. Ctrl-C stops the hub and the Gateway."
wait $hub

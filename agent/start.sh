#!/bin/bash
# Starts the station and the OpenClaw agent on this Mac: first the station, then the OpenClaw Gateway in Docker.
#
#   agent/start.sh                                  the cameras and robots of station.toml
#   agent/start.sh --playback venue/sample-session --loop     options go to the station (python3 -m robomap.station)
#   CLAW_OPEN=0 agent/start.sh                      do not open the two pages in the browser
#   STATION_PORT=8790 agent/start.sh                when station.toml sets another port than 8780
#
# The first run downloads the OpenClaw image (2.8 GB) and sets OpenClaw up. It needs OPENROUTER_API_KEY in
# the shell. Ctrl-C stops the station and the Gateway. Delete agent/state/ to set OpenClaw up again.
set -euo pipefail
cd "$(dirname "$0")"

MODEL=openrouter/anthropic/claude-haiku-5.5
PORT=${STATION_PORT:-8780}
STATION=http://127.0.0.1:$PORT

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
browser=()
[ "${CLAW_OPEN:-1}" = 1 ] || browser=(--no-browser)
(cd .. && exec python3 -m robomap.station ${browser[@]+"${browser[@]}"} "$@") &
station=$!
# The station stops on this signal: it ends the camera programs and the locate services, and checks them.
trap 'kill $station 2>/dev/null; wait $station 2>/dev/null; say "I stop the Gateway."; docker compose stop' EXIT
trap 'exit 0' INT TERM
until curl -sf "$STATION/api/state" >/dev/null; do
  kill -0 $station 2>/dev/null || { say "The station did not start."; exit 1; }
  sleep 0.2
done

docker compose stop 2>/dev/null     # a Gateway of an earlier start refuses the settings changes below while it runs

if [ ! -f state/openclaw/openclaw.json ]; then
  say "First run: I set OpenClaw up. This takes about 1 minute."
  openclaw_once onboard --non-interactive --accept-risk --skip-health --mode local \
    --auth-choice openrouter-api-key --secret-input-mode ref \
    --gateway-auth token --gateway-token-ref-env OPENCLAW_GATEWAY_TOKEN --gateway-bind lan \
    --skip-channels --no-install-daemon
  openclaw_once models set "$MODEL"
  # The agent gets the station tools only. The station may wake the agent. The web chat accepts this Mac only.
  openclaw_once config set --batch-json '[
    {"path": "tools.profile", "value": "minimal"},
    {"path": "tools.alsoAllow", "value": ["bundle-mcp"]},
    {"path": "hooks.enabled", "value": true},
    {"path": "hooks.token", "value": "${CLAW_HOOK_TOKEN}"},
    {"path": "hooks.path", "value": "/hooks"},
    {"path": "hooks.allowedAgentIds", "value": ["main"]},
    {"path": "gateway.controlUi.allowedOrigins", "value": ["http://localhost:18789", "http://127.0.0.1:18789"]}
  ]'
  rm -f state/openclaw/workspace/BOOTSTRAP.md      # the first-chat ritual of OpenClaw; the demo does not need it
fi
# At every start: the address of the station tools (the port can change), the chat endpoint that the chat of the
# dashboard uses (the station passes each message to it with OPENCLAW_GATEWAY_TOKEN), and the instructions of the agent.
openclaw_once config set --batch-json '[
  {"path": "mcp.servers.fleet", "value": {"url": "http://host.docker.internal:'"$PORT"'/mcp", "transport": "streamable-http"}},
  {"path": "gateway.http.endpoints.chatCompletions.enabled", "value": true}
]'
mkdir -p state/openclaw/workspace
cp AGENTS.md state/openclaw/workspace/AGENTS.md

say "I start the Gateway."
docker compose up -d --wait

say "Dashboard, chat and STOP:  $STATION/"
say "OpenClaw Control UI:       http://127.0.0.1:18789/"
if [ "${CLAW_OPEN:-1}" = 1 ]; then
  # A one-time address that signs this browser in to the Gateway.
  open "$(openclaw dashboard --json | python3 -c 'import json, sys; print(json.load(sys.stdin)["browserUrl"])')"
fi
say "Ready. Ctrl-C stops the station and the Gateway."
wait $station

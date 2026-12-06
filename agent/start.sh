#!/bin/bash
# Starts the station and the OpenClaw agent on this Mac: first the station, then the OpenClaw Gateway in Docker.
#
#   agent/start.sh                                  the cameras and robots of station.toml
#   agent/start.sh --playback venue/sample-session --loop     options go to the station (python3 -m robomap.station)
#   CLAW_OPEN=0 agent/start.sh                      do not open the two pages in the browser
#   STATION_PORT=8790 agent/start.sh                when station.toml sets another port than 8780
#   CLAW_THINKING=low agent/start.sh                how much the model reasons before each step: off (the default),
#                                                   minimal, low, medium or high. More reasoning makes each step slower.
#
# The first run downloads the OpenClaw image (2.8 GB) and sets OpenClaw up. It needs OPENROUTER_API_KEY in
# the shell. Ctrl-C stops the station and the Gateway. Delete agent/state/ to set OpenClaw up again.
set -euo pipefail
cd "$(dirname "$0")"

MODEL=openrouter/anthropic/claude-haiku-5.5
PORT=${STATION_PORT:-8780}
STATION=http://127.0.0.1:$PORT
THINKING=${CLAW_THINKING:-off}

say() { echo "start: $*"; }
openclaw() { docker compose exec -T gateway node dist/index.js "$@"; }
openclaw_once() { docker compose run -T --rm --no-deps --entrypoint node gateway dist/index.js "$@"; }   # no Gateway yet

if [ -z "${OPENROUTER_API_KEY:-}" ]; then
  say "OPENROUTER_API_KEY is not set in this shell."
  exit 1
fi
export OPENROUTER_API_KEY
case $THINKING in
  off|minimal|low|medium|high) ;;
  *) say "CLAW_THINKING is '$THINKING'. Use off, minimal, low, medium or high."; exit 1 ;;
esac

if ! docker info >/dev/null 2>&1; then
  say "Docker Desktop is not running. I start it now."
  open -a Docker
  until docker info >/dev/null 2>&1; do sleep 2; done
fi

mkdir -p state/openclaw state/secrets
if [ ! -f state/tokens.env ]; then
  (umask 077; printf 'OPENCLAW_GATEWAY_TOKEN=%s\n' "$(openssl rand -hex 24)" > state/tokens.env)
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
  # The agent gets the station tools only. The web chat accepts this Mac only.
  openclaw_once config set --batch-json '[
    {"path": "tools.profile", "value": "minimal"},
    {"path": "tools.alsoAllow", "value": ["bundle-mcp"]},
    {"path": "gateway.controlUi.allowedOrigins", "value": ["http://localhost:18789", "http://127.0.0.1:18789"]}
  ]'
  rm -f state/openclaw/workspace/BOOTSTRAP.md      # the first-chat ritual of OpenClaw; the demo does not need it
fi
# At every start: the address of the station tools (the port can change), the chat endpoint that the station
# sends every message to (with OPENCLAW_GATEWAY_TOKEN), and the instructions of the agent. `hooks: null` removes the
# wake hook that earlier versions of the station used. The two speed settings: without toolSearch the model gets the
# station tools with their arguments at once (with it, the model first searches and reads a tool, one model call
# each, and often calls a tool without an argument), and thinkingDefault is the reasoning before each model call
# (OpenClaw uses medium when nothing sets it).
openclaw_once config patch --stdin <<EOF
{
  hooks: null,
  mcp: {servers: {fleet: {url: "http://host.docker.internal:$PORT/mcp", transport: "streamable-http"}}},
  gateway: {http: {endpoints: {chatCompletions: {enabled: true}}}},
  tools: {toolSearch: false},
  agents: {defaults: {thinkingDefault: "$THINKING"}},
}
EOF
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

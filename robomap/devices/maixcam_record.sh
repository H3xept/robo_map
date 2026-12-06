#!/bin/bash
# Record a walk with the MaixCAM2 that is connected to this Mac with a USB cable.
# Usage: robomap/devices/maixcam_record.sh walk-b [name, default maixcam]
# Press Enter to stop. Result: data/<walk>/frames/<name>/00001.jpg ... at 2 pictures per second.
set -euo pipefail
walk=$1
name=${2:-maixcam}
# The board on the USB cable: macOS names its network port "maixcam2", and the board is .1 of that subnet.
port=$(networksetup -listallhardwareports | awk '/^Hardware Port: maixcam/ {getline; print $2; exit}')
address=$(ipconfig getifaddr "${port:-none}" || true)
board=${MAIXCAM_HOST:-root@${address%.*}.1}
if [ -z "${MAIXCAM_HOST:-}" ] && [ -z "$address" ]; then echo "No MaixCAM2 on the USB cable. Set MAIXCAM_HOST."; exit 1; fi
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../../data"
out="$walk/frames/$name"
if [ -d "$out" ]; then echo "$out exists. Give a new name: $0 $walk ${name}2"; exit 1; fi

# The password of a MaixCAM2 is `sipeed` unless the owner changed it.
askpass=$(mktemp)
trap 'rm -f "$askpass"' EXIT
printf '#!/bin/sh\necho "%s"\n' "${MAIXCAM_PASSWORD:-sipeed}" > "$askpass"
chmod 700 "$askpass"
export SSH_ASKPASS=$askpass SSH_ASKPASS_REQUIRE=force
remote() { ssh -o ControlPath=none -o PubkeyAuthentication=no -o StrictHostKeyChecking=accept-new -o ConnectTimeout=6 "$board" "$@"; }

remote 'rm -rf /root/m1-rec && cat > /root/maixcam_record.py' < "$here/maixcam_record.py"
echo "Wait for RECORDING, then walk. Press Enter to stop."
remote 'python3 -u /root/maixcam_record.py /root/m1-rec 2>&1' | grep --line-buffered -E "RECORDING|STOPPED|^[0-9]+ s$|Traceback|^[A-Za-z.]+Error" || true
mkdir -p "$out"
remote 'tar -C /root/m1-rec -cf - .' < /dev/null | tar -C "$out" -xf -
remote 'rm -rf /root/m1-rec' < /dev/null
echo "$(ls "$out" | grep -c jpg) pictures in data/$out"

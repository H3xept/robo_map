#!/bin/bash
# Extract frames from every video in data/<walk>/.
# Usage: robomap/mapping/frames.sh walk-a [frames per second, default 2]
# Result: data/<walk>/frames/<video name>/00001.jpg ... with the longer side at 1280 px.
set -euo pipefail
walk=$1
fps=${2:-2}
cd "$(dirname "$0")/../../data"
shopt -s nullglob nocaseglob
for video in "$walk"/*.mov "$walk"/*.mp4; do
  stem=$(basename "${video%.*}" | tr ' ' '_')
  out="$walk/frames/$stem"
  if [ -d "$out" ]; then echo "$stem: already done"; continue; fi
  mkdir -p "$out"
  ffmpeg -loglevel error -i "$video" \
    -vf "fps=$fps,scale='if(gt(iw,ih),1280,-2)':'if(gt(iw,ih),-2,1280)'" -q:v 3 "$out/%05d.jpg"
  ffprobe -v error -show_entries format=duration:format_tags=creation_time,com.apple.quicktime.creationdate \
    -of json "$video" > "$out/video.json"
  echo "$stem: $(ls "$out" | grep -c jpg) frames"
done

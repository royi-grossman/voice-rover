#!/usr/bin/env bash
# Download the third-party sources (see assets/LICENSES.md) into a scratch folder.
# usage: fetch.sh <dir>
set -euo pipefail
mkdir -p "$1" && cd "$1"
ambient=(Cardboard004 CorrugatedSteel005 PaintedMetal004 Metal009 Planks021 Rubber004
  PaintedPlaster017)
for a in "${ambient[@]}"; do
  (curl -sfL -o "$a.zip" "https://ambientcg.com/get?file=${a}_1K-JPG.zip" &&
    mkdir -p "$a" && unzip -oq "$a.zip" -d "$a") &
done
base=https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/concrete_floor_worn_001
for m in diff nor_gl rough; do
  curl -sfL -O "$base/concrete_floor_worn_001_${m}_2k.jpg" &
done
for n in Walking Standing; do
  (curl -sfL -o "$n.zip" "https://fuel.gazebosim.org/1.0/OpenRobotics/models/$n%20person/tip/$n%20person.zip" &&
    mkdir -p "$n" && unzip -oq "$n.zip" -d "$n") &
done
wait
ls

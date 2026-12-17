#!/usr/bin/env bash
# Stage the published release without starting ROS, arming the gateway or overwriting R7.
set -euo pipefail
umask 077
release=https://github.com/BedaTheNic/ranger-autonomy/releases/download/jazzy-r8
image=ghcr.io/bedathenic/ranger-autonomy:jazzy-r8
dest="$HOME/ranger-r8"
test -f "$HOME/ranger_autonomy/ranger-hardware/.env" || { echo "Existing Hero configuration not found"; exit 1; }
[[ ! -e "$dest" ]] || { echo "Already staged at $dest. Inspect it before another installation."; exit 1; }
stage=$(mktemp -d "$HOME/.ranger-r8.XXXXXX")
cd "$stage"
for file in ranger-hardware-deploy.tar.gz ranger-hardware-deploy.sha256 ranger-image.id r8.sh readiness.py check_subscriptions.py export_run.py ROBOT-TEST.md; do
  curl -fsSL --retry 3 "$release/$file" -o "$file"
done
sha256sum --check --strict ranger-hardware-deploy.sha256
expected=$(cat ranger-image.id)
[[ "$expected" =~ ^sha256:[0-9a-f]{64}$ ]]
docker pull --platform linux/amd64 "$image"
test "$(docker image inspect -f '{{.Id}} {{.Os}}/{{.Architecture}}' "$image")" = "$expected linux/amd64"
bash r8.sh prepare
cd "$HOME"
mv -T "$stage" "$dest"
echo "Prepared $dest. Read ROBOT-TEST.md. No services started."

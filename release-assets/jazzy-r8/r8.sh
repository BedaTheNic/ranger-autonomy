#!/usr/bin/env bash
# Existing Hero driver and localization are external. No arm or navigation goal here.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
kit=$PWD
old="$HOME/ranger_autonomy/ranger-hardware"
work="$kit/ranger-hardware"
image=ghcr.io/bedathenic/ranger-autonomy:jazzy-r8
expected=$(cat ranger-image.id)
unset AUTONOMY_IMAGE NAV_PROFILE FOOTPRINT_ESCAPE_ENABLED RANGER_GUI_NAVIGATION_TOOLS ENABLE_SCAN_ADAPTER
unset RANGER_BAG_HOST_DIR RANGER_BAG_TOPICS_FILE RANGER_BAG_QOS_FILE RANGER_DEPLOYMENT_ID
running() { [[ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null || true)" == true ]]; }
check_image() {
  test "$(docker image inspect -f '{{.Id}} {{.Os}}/{{.Architecture}}' "$image")" = "$expected linux/amd64"
}
require_ours() {
  local name=$1
  [[ "$(docker inspect -f '{{index .Config.Labels "com.docker.compose.project.working_dir"}}' "$name")" == "$work" ]] ||
    { echo "Refusing to control a different deployment ($name)." >&2; return 1; }
}
service_check() {
  for name in controller planner motion-guard navigation-lifecycle bt-navigator behaviors steering-feedback telemetry drive-guard; do
    running "ranger_hero_$name" || { echo "Missing service $name"; return 1; }
    require_ours "ranger_hero_$name"
    test "$(docker inspect -f '{{.Image}}' "ranger_hero_$name")" = "$expected"
  done
}
case "${1:-}" in
  prepare)
    sha256sum --check --strict ranger-hardware-deploy.sha256
    check_image
    test -f "$old/.env" || { echo "Existing configuration missing at $old/.env"; exit 1; }
    [[ ! -e "$work" ]] || { echo "R8 already staged. Existing data kept."; exit 1; }
    stage=$(mktemp -d "$kit/stage-XXXXXX")
    tar -xzf ranger-hardware-deploy.tar.gz -C "$stage"
    cd "$stage/ranger-hardware"
    # Preserve the site's topic names, domain, CAN signs, ports and opt-in recovery.
    # R8 has its own output dirs and a known topic list. Keep the previous deployment intact.
    python3 - "$old/.env" "$image" <<'PY'
from pathlib import Path
import re,sys
settings={'AUTONOMY_IMAGE':sys.argv[2], 'NAV_PROFILE':'adaptive',
          'RANGER_GUI_NAVIGATION_TOOLS':'true','RANGER_BAG_HOST_DIR':'./bags',
          'RANGER_BAG_TOPICS_FILE':'./config/bag_topics.yaml',
          'RANGER_BAG_QOS_FILE':'./config/bag_qos.yaml'}
old=Path(sys.argv[1]).read_text().splitlines()
keep=[line for line in old if not re.match(r'^\s*(?:export\s+)?('+'|'.join(settings)+r')\s*=',line)]
Path('.env').write_text('\n'.join(keep+[k+'='+v for k,v in settings.items()])+'\n')
PY
    chmod 600 .env
    mkdir -p logs bags
    for spec in compose.yaml compose.bag.yaml compose.drive.yaml compose.gui.yaml; do
      docker compose --env-file .env -f "$spec" config -q
    done
    # Reuse the installed RViz image. Fetch the GUI only if the cache is empty.
    gui=$(docker compose --env-file .env -f compose.gui.yaml config --images | sort -u)
    docker image inspect "$gui" >/dev/null 2>&1 || bash viewer.sh pull
    mv -T "$stage/ranger-hardware" "$work"
    echo "Staged $work. No services started. Existing external localization is required."
    ;;
  start)
    check_image
    cd "$work"
    names=$(docker ps --format '{{.Names}}')
    active=$(grep -E '^ranger_hero_(drive-guard|bag-recorder|rviz-web|goal-preview|steering-feedback|planner|controller|motion-guard|telemetry|behaviors|bt-navigator|navigation-lifecycle|scan-adapter|slam|slam-lifecycle|map-server|amcl|localization-lifecycle|velocity-smoother|command-guard)$' <<< "$names" || true)
    [[ -z "$active" ]] || { echo "Stop the previous autonomy session first. Active services:"; echo "$active"; exit 1; }
    test ! -f "$kit/active-run" || { echo "Finish the prior R8 run first."; exit 1; }
    run=$(mktemp -d "$kit/run-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
    printf '%s\n' "$run" > "$kit/active-run"
    date -u +%Y-%m-%dT%H:%M:%SZ > "$run/start"
    export RANGER_DEPLOYMENT_ID=$(basename "$run")
    bash robot.sh external
    bash drive.sh up
    bash viewer.sh up
    service_check
    bash robot.sh status | tee "$run/startup.txt"
    echo "Drive starts DISARMED. Wait for lifecycle activation, then run bash r8.sh record."
    ;;
  record)
    run=$(cat active-run)
    cd "$work"
    service_check
    if running ranger_hero_bag-recorder; then echo "Recorder already active. Inspect status instead."; exit 1; fi
    [[ ! -e "$run/session" ]] || { echo "A recording is already associated with this run."; exit 1; }
    bash drive.sh disarm
    bash robot.sh check | tee "$run/preflight.log"
    bash robot.sh steering-check | tee "$run/steering.log"
    docker exec -i -e RANGER_LOG_ENABLED=0 ranger_hero_controller /opt/autonomy/entrypoint.sh \
      python3 - < "$kit/readiness.py" | tee "$run/readiness.log"
    df -h ./bags
    RANGER_BAG_MAX_SECONDS=600 bash bag.sh start
    require_ours ranger_hero_bag-recorder
    test "$(docker inspect -f '{{.Image}}' ranger_hero_bag-recorder)" = "$expected"
    for i in {1..30}; do
      docker logs ranger_hero_bag-recorder > "$run/recorder.log" 2>&1
      session=$(sed -nE 's/^Recording (ranger-[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8}) for .*/\1/p' "$run/recorder.log" |tail -1)
      if [[ -n "$session" ]]; then printf '%s\n' "$session" > "$run/session"; fi
      running ranger_hero_bag-recorder || { tail "$run/recorder.log"; exit 1; }
      if [[ -n "$session" ]] && python3 "$kit/check_subscriptions.py" "$run/recorder.log" "$run/readiness.log"; then
        echo "Recording $session. Drive remains DISARMED. Recorder limit 600 s. Recording stops independently of motion."
        exit 0
      fi
      sleep 1
    done
    echo "Required subscriptions missing. Stay disarmed and inspect $run/recorder.log." >&2
    exit 1
    ;;
  status)
    cd "$work"
    bash robot.sh status
    bash drive.sh status
    bash bag.sh status
    bash bag.sh logs | tail -15
    ;;
  finish)
    run=$(cat active-run)
    cd "$work"
    if running ranger_hero_drive-guard; then
      require_ours ranger_hero_drive-guard
      bash drive.sh disarm
      sleep 2
    fi
    if running ranger_hero_bag-recorder; then
      require_ours ranger_hero_bag-recorder
      bash bag.sh stop > "$run/stop.log" 2>&1 || { cat "$run/stop.log"; echo "Recorder failed. Keep the drive disarmed and inspect the raw files in $work/bags."; exit 1; }
      tail -5 "$run/stop.log"
    fi
    docker ps -a --filter name=ranger_hero_ --format '{{.Names}} {{.Image}} {{.Status}}' > "$run/containers.txt"
    for name in drive-guard controller planner navigation-lifecycle steering-feedback motion-guard bt-navigator behaviors telemetry rviz-web goal-preview bag-recorder; do
      if docker inspect "ranger_hero_$name" >/dev/null 2>&1 && require_ours "ranger_hero_$name"; then
        docker logs --since "$(cat "$run/start")" "ranger_hero_$name" > "$run/$name.log" 2>&1
      fi
    done
    # Stop only this staged installation. A stopped recorder already flushed its MCAP.
    for name in drive-guard rviz-web goal-preview controller planner navigation-lifecycle steering-feedback motion-guard bt-navigator behaviors telemetry; do
      if running "ranger_hero_$name"; then require_ours "ranger_hero_$name"; fi
    done
    for name in scan-adapter slam slam-lifecycle map-server amcl localization-lifecycle velocity-smoother command-guard; do
      if running "ranger_hero_$name"; then echo "Unexpected localization or control service $name. Check ownership before shutdown."; exit 1; fi
    done
    bash drive.sh down
    docker compose --env-file .env -f compose.gui.yaml down
    bash robot.sh down
    cp "$kit/ranger-image.id" "$run/"
    if [[ -s "$run/session" ]]; then
      session=$(cat "$run/session")
      [[ "$session" =~ ^ranger-[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8}$ ]]
      test -s "bags/$session/.recording-complete" || { echo "Incomplete bag. Raw files retained. Review recorder logs."; exit 1; }
      bash bag.sh info "$session" | tee "$run/bag-info.txt"
    else
      echo "No bag session identified. Exporting diagnostics only."
    fi
    python3 "$kit/export_run.py" "$run"
    mv "$kit/active-run" "$run/closed"
    ;;
  *) echo 'Usage: bash r8.sh prepare|start|record|status|finish'; exit 2 ;;
esac

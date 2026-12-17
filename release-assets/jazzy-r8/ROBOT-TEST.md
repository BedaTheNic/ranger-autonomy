# Ranger Jazzy R8 · recorded commissioning test

Use the existing Linux/amd64 Hero installation with the driver, sensors, map and localization supplied externally. R8 never starts another base driver. The existing installation is expected at `~/ranger_autonomy/ranger-hardware`. The update leaves its configuration, bags and maps in place. The existing gateway, 300 ms watchdog and E-stop behavior remain unchanged.

## Before motion

Confirm the actual model, loaded dimensions and wheel directions. The simulator used a Mini V2. Earlier robot diagnostics reported a driver configured for `ranger_mini_v3`. The physical generation and firmware are unconfirmed. Verify the 738 × 500 mm centered rectangle covers the actual vehicle and its payload. The configured padding is zero. Keep the system disarmed if geometry, feedback signs or localization are uncertain. A successful software preflight cannot verify these.

Two simulated long drives reached their goals with about 4 mm of minimum modeled wheel clearance. A separate transferred route failed at a blocked turn. Do not start with the narrow passage, reproduce a collision on hardware or reuse Gazebo coordinates on the robot. Use a clear test area, a trained operator with the E-stop and a stationary base for startup. Never leave the drive armed unattended.

## Download and verify

Run on the robot as the existing `ranger` user. The updater downloads the Compose bundle and helpers, verifies checksums, pulls the tested image, verifies its ID and architecture, and stages `~/ranger-r8`. It reuses the configured viewer image or pulls it if missing. The stack uses the adaptive profile with the previous footprint escape preference. It enables the RViz navigation tools. The scripts do not arm or send a goal.

```bash
curl -fsSL --retry 3 https://github.com/BedaTheNic/ranger-autonomy/releases/download/jazzy-r8/ranger-r8-update.sh -o ~/ranger-r8-update.sh &&
bash ~/ranger-r8-update.sh
```

If staged already, skip the updater. From the workstation, forward RViz in a separate terminal. Substitute the actual IP. If the existing GUI port differs from 6080, change the remote port accordingly.

```bash
ssh -N -L 6080:127.0.0.1:6080 ranger@ROBOT_IP
```

## Switch from the old autonomy services

Cancel any goal, stop the base, and keep the external driver and localization running. Run in a fresh robot shell without ROS or Docker Compose overrides. The following commands apply only to the existing external-localization setup. If this installation owns SLAM or AMCL, do not stop it using this procedure.

```bash
bash -e <<'BASH'
cd ~/ranger_autonomy/ranger-hardware
running=$(docker ps --format '{{.Names}}')
if grep -qx ranger_hero_drive-guard <<< "$running"; then bash drive.sh disarm; fi
if grep -qx ranger_hero_bag-recorder <<< "$running"; then bash bag.sh stop; fi
bash drive.sh down
docker compose --env-file .env -f compose.gui.yaml down
bash robot.sh down
BASH
```

## Start and record

```bash
cd ~/ranger-r8
bash r8.sh start
```

Wait for the map and live scan to agree in [RViz](http://127.0.0.1:6080/vnc.html?autoconnect=true&resize=scale). Check available disk space. Leave adequate room for the original MCAP, logs, a second copy for export and the 2 GiB recorder reserve. Then run the checks.

```bash
cd ~/ranger-r8
bash r8.sh record
bash r8.sh status
```

Require successful sensor and steering checks, an active navigator, the intended escape setting, READY_DISARMED, and a running recorder subscribed to LiDAR, IMU, odometry, TF, steering, costmaps, obstacle scan and the command stages. Check the localization source and optional /motion_state when absent. Missing localization scan or incorrect transforms warrant investigation before driving. A 41-topic allowlist records available streams with no deliberate throttling. Action topics may have no messages before a goal. The recorder splits MCAP at 512 MiB. It stops after 600 seconds or on low disk. **Recorder stop does not stop the robot.** Monitor it and finish well before the limit. Check status again if there is any delay.

## Supervised motion

Only after a physical check and explicit operator approval, run the following separately on the robot.

```bash
cd ~/ranger-r8
bash ranger-hardware/drive.sh arm
```

After a successful response, send one new Nav2 Goal at a time in RViz. Begin with a short unobstructed straight, then a short diagonal and a return in open space. Confirm motion direction, measured steering, localization, clearance and stops before considering a wider office bend. Compare wheel alignment, drive-mode changes, replan count and stop duration. Do not force a blocked pivot. Use the physical E-stop if needed. If a timeout or a fault disarms the gateway, inspect the logs before any new test.

## Stop, export and retrieve

Cancel the active goal. When stationary, disarm immediately. Finish leaves the external driver and localization alone.

```bash
cd ~/ranger-r8
bash ranger-hardware/drive.sh disarm
bash r8.sh finish
```

Finish disarms again, allows a short stationary tail, finalizes the bag, saves console logs, stops R8 services, runs bag info and writes a timestamped TAR with its SHA-256 checksum. It keeps the original files in `ranger-hardware/bags` and `ranger-hardware/logs`. If recording failed, inspect the original files and the run directory before retrying. Never treat a missing completion marker as a valid bag.

From a Linux workstation, replace the IP and copy the matching archives. On Windows CMD use the same scp command and compare `certutil -hashfile FILE.tar SHA256` to the corresponding checksum.

```bash
mkdir -p ranger-r8-results
cd ranger-r8-results
scp 'ranger@ROBOT_IP:~/ranger-r8/run-*.tar*' .
sha256sum -c run-*.tar.sha256
```

For another run use start, record, manual arm and finish in the same staged installation. To roll back after finish, run the following on the robot. This starts the previous stack disarmed.

```bash
cd ~/ranger_autonomy/ranger-hardware
bash robot.sh external && bash drive.sh up && bash viewer.sh up
```

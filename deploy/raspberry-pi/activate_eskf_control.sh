#!/usr/bin/env bash
set -euo pipefail

# Switch to the validated release. Does not call any flight-control service.
release_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
backend=/home/pi/uav-web-console/backend
compose_root=/home/pi/ros_ws_gnss/deploy/raspberry-pi
backup_root="/home/pi/eskf-control-backups/$(date -u +%Y%m%dT%H%M%SZ)"

python3 - <<'PY'
import json, urllib.request
with urllib.request.urlopen('http://127.0.0.1:8000/api/v1/telemetry/snapshot', timeout=3) as response:
    snapshot = json.load(response)
state = snapshot['state']
if (not state['link_healthy'] or state['heartbeat_age_sec'] > 1.
        or state['in_air'] or state['arm_requested']
        or int(state['raw_base_mode']) & 0x81
        or snapshot['mission_status']['is_active']):
    raise SystemExit('Activation deferred: aircraft is active or ground telemetry is unavailable')
print('Ground telemetry checked; activation sends no flight commands')
PY

cd "$backend"
git apply --check --ignore-space-change "$release_root/deploy/raspberry-pi/web-console-eskf.patch"
mkdir -p "$backup_root" /home/pi/flight-experiments
tar -czf "$backup_root/web-before.tar.gz" app/core/config.py app/fcu/ros_controller.py \
    app/services/safety_watchdog.py app/api/v1/control.py app/main.py
cp -a "$compose_root" "$backup_root/compose-before"
if [ -d /etc/systemd/system/uav-console.service.d ]; then
    cp -a /etc/systemd/system/uav-console.service.d "$backup_root/systemd-before"
fi

sudo systemctl stop uav-console.service
# Early manual deployments may have this name without Compose ownership.
if docker container inspect raspberry-pi_fcu_1 >/dev/null 2>&1; then
    owner="$(docker inspect --format '{{index .Config.Labels "com.docker.compose.service"}}' raspberry-pi_fcu_1)"
    if [ "$owner" != fcu ]; then
        docker update --restart=no raspberry-pi_fcu_1 >/dev/null
        docker stop raspberry-pi_fcu_1 >/dev/null
        docker rename raspberry-pi_fcu_1 "raspberry-pi_fcu_before_eskf_$(date -u +%Y%m%dT%H%M%SZ)"
    fi
fi
git apply --ignore-space-change "$release_root/deploy/raspberry-pi/web-console-eskf.patch"
sudo install -d /etc/systemd/system/uav-console.service.d
sudo install -m 0644 "$release_root/deploy/raspberry-pi/uav-console-eskf.conf" \
    /etc/systemd/system/uav-console.service.d/eskf.conf
cp "$release_root/deploy/raspberry-pi/compose.eskf-control.yaml" "$compose_root/compose.eskf-control.yaml"
install -m 0755 "$release_root/deploy/raspberry-pi/run_5m_square.sh" /home/pi/run_5m_square.sh

# Stop the earlier standalone estimator before creating its production service.
if docker container inspect eskf-validation-20261022 >/dev/null 2>&1; then
    docker stop eskf-validation-20261022 >/dev/null
fi
cd "$compose_root"
# Keep this legacy Compose version on its matching distro requests/urllib3.
PYTHONPATH=/usr/lib/python3/dist-packages docker-compose -f compose.yaml -f compose.eskf-control.yaml up -d --no-build
sudo systemctl daemon-reload
sudo systemctl start uav-console.service
printf 'Activated in idle mode. Backup: %s\n' "$backup_root"

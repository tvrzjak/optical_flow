#!/usr/bin/env bash
# Logování SparkFun OTOS přes síťový TAP: systemd služba "otos-forward" po startu RPi sama spustí
# otos/otos_forwarder.py a posílá pakety OTOS (v2, 100 Hz) jako broadcast podsítě
# (výchozí 192.168.20.255:12347). Zachytí je TAP s HW časem a rozparsuje
# velocity_stack/scripts/tap_capture.py (typ zařízení "otos").
#
# Běží vedle of-forward (MTF-01P, UART, :12346) — OTOS je na I2C, nic nesdílí.
# Kalibrace IMU jen při prvním startu po bootu (AGV při zapnutí stojí); restart služby
# za jízdy ji neopakuje. Ruční kalibrace / reset: otos_view.py (UDP :12348).
# eth0 ignore-carrier nastavuje setup_logging_service.sh (stačí jednou).
#
# Spustit JEDNOU jako root:
#   sudo bash scripts/setup_otos_service.sh [IP:PORT]
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Spusť jako root: sudo bash $0 [IP:PORT]" >&2
    exit 1
fi

TARGET="${1:-192.168.20.255:12347}"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_USER="$(stat -c %U "$PROJECT_DIR")"
SERVICE=otos-forward
UNIT="/etc/systemd/system/$SERVICE.service"

echo "== Služba $SERVICE: $PROJECT_DIR/otos/otos_forwarder.py -> $TARGET (uživatel $RUN_USER) =="
cat > "$UNIT" <<UNIT_EOF
[Unit]
Description=SparkFun OTOS (I2C) -> UDP $TARGET (logging through the network TAP)
After=network-online.target
Wants=network-online.target

[Service]
User=$RUN_USER
SupplementaryGroups=i2c
WorkingDirectory=$PROJECT_DIR/otos
ExecStart=/usr/bin/python3 -u $PROJECT_DIR/otos/otos_forwarder.py --udp-target $TARGET --quiet
Restart=always
RestartSec=2
Nice=-5

[Install]
WantedBy=multi-user.target
UNIT_EOF

systemctl daemon-reload
systemctl enable "$SERVICE.service"
systemctl restart "$SERVICE.service"
sleep 3
systemctl --no-pager --lines=8 status "$SERVICE.service" || true

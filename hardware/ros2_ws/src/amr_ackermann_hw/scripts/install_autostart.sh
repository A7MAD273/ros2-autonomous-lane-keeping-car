#!/usr/bin/env bash
# Start the car software at every boot (systemd service "amr-robot").
#   bash install_autostart.sh            install + start
#   sudo systemctl stop amr-robot        stop it (e.g. to run things by hand)
#   journalctl -u amr-robot -f           see its output
set -euo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
sudo tee /etc/systemd/system/amr-robot.service >/dev/null <<UNIT
[Unit]
Description=AMR car (ROS 2: ESP32 bridge, camera, lane detector, EKF, driver, web GUI)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash && exec ros2 launch amr_ackermann_hw robot.launch.py'
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable --now amr-robot
echo "amr-robot started. GUI: http://10.42.0.1:8080"

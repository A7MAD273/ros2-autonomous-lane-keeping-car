#!/usr/bin/env bash
# =====================================================================================
#  The Pi makes its own Wi-Fi: SSID "AMR-CAR", the Pi is 10.42.0.1, GUI on port 8080.
#      bash setup_hotspot.sh <password>        (choose your own password, 8+ chars)
#  Uses NetworkManager (installed if missing; Ubuntu Server uses systemd-networkd).
#  After this the Pi no longer joins your home Wi-Fi by itself; use Ethernet for internet,
#  or:  sudo nmcli con down AMR-CAR  (back:  sudo nmcli con up AMR-CAR)
# =====================================================================================
set -euo pipefail
PASS="${1:-}"
[ ${#PASS} -ge 8 ] || { echo "Usage: bash setup_hotspot.sh <password>   (at least 8 characters)"; exit 1; }

if ! command -v nmcli >/dev/null; then
  sudo apt update && sudo apt install -y network-manager
fi
# let NetworkManager manage every interface (also eth0, so SSH over cable keeps working)
if ! grep -rqs "renderer: NetworkManager" /etc/netplan/; then
  printf 'network:\n  version: 2\n  renderer: NetworkManager\n' | \
    sudo tee /etc/netplan/90-amr-networkmanager.yaml >/dev/null
  sudo chmod 600 /etc/netplan/90-amr-networkmanager.yaml
  sudo netplan apply
  sleep 3
fi
sudo nmcli radio wifi on
sudo nmcli con delete AMR-CAR >/dev/null 2>&1 || true
sudo nmcli con add type wifi ifname wlan0 con-name AMR-CAR autoconnect yes ssid AMR-CAR \
  connection.autoconnect-priority 100 \
  802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
  ipv4.method shared ipv6.method disabled \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS"
sudo nmcli con up AMR-CAR
echo "Hotspot AMR-CAR is up. Connect your laptop to it and open http://10.42.0.1:8080"

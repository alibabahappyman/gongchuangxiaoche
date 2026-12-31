#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
bench=/home/jetson/yyb-camera-bench
test "$(cat /var/lib/yyb-vision/mode)" = debug
test -f /run/yyb-debug-ready
if systemctl is-active --quiet robot-match-vision || fuser /dev/video* 2>/dev/null; then exit 1; fi
python3 -m py_compile nano_cameras.py yyb_wifi.py wifi_tls.py
install -d -m 750 -g jetson /etc/yyb-wifi
cd /etc/yyb-wifi
if [ ! -e server.key ] && [ ! -e server.crt ]; then
    umask 077
    openssl req -newkey rsa:2048 -nodes -x509 -days 1825 -subj /CN=nano-wifi.local -addext subjectAltName=DNS:nano-wifi.local -keyout server.key -out server.crt
fi
chgrp jetson server.key server.crt
chmod 640 server.key server.crt
cd - >/dev/null
old=$(mktemp -d /var/backups/yyb-wifi.XXXXXXXX)
echo "$old"
cp -p "$bench/nano_cameras.py" /usr/local/lib/yyb_wifi.py "$old/"
install -m 644 wifi_tls.py /usr/local/lib/yyb_wifi_tls.py
install -m 644 robot-wifi-tls.service /etc/systemd/system/
systemctl daemon-reload
install -m 644 wifi_panel.html /usr/local/lib/yyb_wifi_panel.html
install -m 644 setup_ap.py /usr/local/lib/yyb_setup_ap.py
install -m 644 robot-setup-ap.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable robot-wifi-tls robot-setup-ap
systemctl restart robot-wifi-tls robot-setup-ap
install -m 644 yyb_wifi.py /usr/local/lib/yyb_wifi.py
install -m 644 -o jetson -g jetson nano_cameras.py "$bench/"
systemctl restart robot-camera-bench
for i in $(seq 1 20); do
    if python3 -c "import socket; [socket.create_connection(('127.0.0.1',p),1).close() for p in (8090,18443)]" 2>/dev/null; then exit 0; fi
    sleep 1
done
cp -p "$old/nano_cameras.py" "$bench/"
cp -p "$old/yyb_wifi.py" /usr/local/lib/
systemctl restart robot-camera-bench
exit 1

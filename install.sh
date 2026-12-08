#!/usr/bin/env bash
# Builds rsp_spyserver on this machine and installs it as the systemd service rsp-spyserver.
#
# Ends:       an SDRplay RSP on a Raspberry Pi or a Linux PC serves the SpyServer protocol on a TCP port,
#             starting at boot after the SDRplay API service.
# Ways:       1. check the SDRplay API header and fftw3; 2. gcc with flags for this CPU (Pi 4: cortex-a72,
#             x86_64: native); 3. install to /usr/local/bin; 4. install the unit from packaging/ with the port;
#             5. enable sdrplay.service and rsp-spyserver.service; 6. open the port if ufw is active;
#             7. show the last log lines.
# Means:      bash, gcc, libfftw3-dev, the SDRplay API 3.x (installed beforehand from sdrplay.com), systemd,
#             sudo.
# Provides:   CLI: ./install.sh            → port 5555
#                  PORT=5556 ./install.sh  → another port
# Expects:    the SDRplay API installed (its installer puts sdrplay_api.h into /usr/local/include and sets up
#             sdrplay.service); an RSP plugged in.
# Ensures:    an existing /usr/local/bin/rsp_spyserver is kept as rsp_spyserver.previous.
# Fails:      set -e: any failing step stops the script; a missing API or fftw3 stops it before building.
# Tags:       #sdr #install
# Authors:    Hans-Dieter Zucht and Argus (33feb1a0) (Claude Opus 5.5), 2026-12-02 (NUC setup), generalised
#             2026-12-09 for the public repository.
set -euo pipefail
cd "$(dirname "$0")"
PORT="${PORT:-5555}"

echo "1/6 checking prerequisites …"
[ -e /usr/local/include/sdrplay_api.h ] || { echo "   SDRplay API not found: install it from https://www.sdrplay.com/ first"; exit 1; }
[ -e /usr/include/fftw3.h ] || { echo "   fftw3 not found: sudo apt install libfftw3-dev"; exit 1; }

echo "2/6 building …"
FLAGS=""
case "$(uname -m)" in
  aarch64|armv7l) grep -qa "Raspberry Pi 4" /proc/device-tree/model 2>/dev/null && FLAGS="-mcpu=cortex-a72" ;;
  x86_64) FLAGS="-march=native" ;;
esac
gcc -O3 -Wall $FLAGS -o rsp_spyserver rsp_spyserver.c -lsdrplay_api -lfftw3f -lm -lpthread

echo "3/6 installing to /usr/local/bin …"
[ -e /usr/local/bin/rsp_spyserver ] && sudo cp -p /usr/local/bin/rsp_spyserver /usr/local/bin/rsp_spyserver.previous
sudo install -m 755 rsp_spyserver /usr/local/bin/rsp_spyserver

echo "4/6 systemd unit rsp-spyserver (port $PORT) …"
sed "s/-p 5555/-p $PORT/" packaging/rsp-spyserver.service | sudo tee /etc/systemd/system/rsp-spyserver.service >/dev/null
sudo systemctl daemon-reload

echo "5/6 enabling and starting …"
sudo systemctl enable --now sdrplay.service
sudo systemctl enable rsp-spyserver.service
sudo systemctl restart rsp-spyserver.service

echo "6/6 firewall …"
if command -v ufw >/dev/null && sudo ufw status | grep -q "Status: active"; then
  sudo ufw allow "$PORT"/tcp
else
  echo "   ufw not active, nothing to do"
fi
sleep 3
journalctl -u rsp-spyserver --no-pager -n 6

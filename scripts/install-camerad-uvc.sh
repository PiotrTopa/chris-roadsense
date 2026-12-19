#!/bin/sh
# Install camerad-uvc (a standard USB camera as the frame source) on a systemd host.
# Run as root from a repo checkout, after a build (default build dir ./build, see install-phone.sh).
#   scripts/install-camerad-uvc.sh            install binary, unit, default config (nothing enabled)
#   scripts/install-camerad-uvc.sh --enable   also switch the stack to the USB camera: mask
#                                             roadsense-camerad.service, disable camerad-dvr, enable + start this unit
#   scripts/install-camerad-uvc.sh --disable  switch back to the DVR camera (camerad-dvr)
# Which camera: usb_id (and serial) in /etc/roadsense/camera-uvc.json; `camerad-uvc --list` shows what is plugged in.
# A consumer that names the camera unit (the car backend's BACKEND_ROADSENSE_UNITS) has to be told as well.
set -eu
cd "$(dirname "$0")/.."
[ "$(id -u)" = 0 ] || { echo "run as root (sudo)"; exit 1; }
BUILD=${BUILD:-build}
case "${1:-}" in
--disable)
    systemctl disable --now roadsense-camerad-uvc.service || true
    systemctl enable roadsense-camerad-dvr.service
    echo "switched back to camerad-dvr (enabled, not started)"; exit 0 ;;
--enable|"") ;;
*) echo "usage: $0 [--enable|--disable]"; exit 2 ;;
esac
[ -x "$BUILD/camerad-uvc/camerad-uvc" ] || { echo "$BUILD/camerad-uvc/camerad-uvc missing: build first (needs libjpeg-turbo)"; exit 1; }
install -m 755 "$BUILD/camerad-uvc/camerad-uvc" /usr/local/bin/
mkdir -p /etc/roadsense
[ -f /etc/roadsense/camera-uvc.json ] || install -m 644 config/camera-uvc.json /etc/roadsense/
install -m 644 systemd/roadsense-camerad-uvc.service /etc/systemd/system/
systemctl daemon-reload
if [ "${1:-}" = --enable ]; then
    # roadsense.target and modeld Want camerad; a masked camerad is skipped, so only camerad-uvc runs.
    systemctl stop roadsense-camerad.service 2>/dev/null || true
    rm -f /etc/systemd/system/roadsense-camerad.service
    systemctl mask roadsense-camerad.service
    systemctl disable --now roadsense-camerad-dvr.service 2>/dev/null || true
    systemctl enable roadsense-camerad-uvc.service
    echo "switched to camerad-uvc (enabled; it starts with roadsense.target; back: $0 --disable)"
else
    echo "installed. switch the stack to the USB camera: $0 --enable"
fi

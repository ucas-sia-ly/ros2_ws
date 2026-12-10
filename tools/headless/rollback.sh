#!/bin/bash
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo 'Run with sudo bash'; exit 1; }
root=$(cd -- "$(dirname -- "$0")" && pwd)
for target in /usr/local/sbin/car-headless-xorg /etc/X11/car-headless/xorg-dummy.conf /etc/lightdm/lightdm.conf.d/90-car-headless.conf; do
    if [[ -e "$root/before$target" ]]; then
        cp -a "$root/before$target" "$target"
    elif grep -Fxq "$target" "$root/before/absent.txt"; then
        rm -f -- "$target"
    else
        echo "No recorded original state for $target; refusing rollback"; exit 1
    fi
done
echo 'Original configuration restored. Restart lightdm or reboot to apply; this ends the desktop session.'

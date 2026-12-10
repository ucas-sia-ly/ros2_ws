#!/bin/bash
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo 'Run with sudo bash'; exit 1; }
root=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$root/evidence"
{
    date --iso-8601=seconds
    cat /proc/sys/kernel/random/boot_id
    uptime
    systemd-analyze
    systemctl is-active ssh lightdm rustdesk
    /usr/local/sbin/car-headless-xorg --check
    journalctl -b -t car-headless-xorg --no-pager
    DISPLAY=:0 XAUTHORITY=/var/run/lightdm/root/:0 xrandr --current
    DISPLAY=:0 XAUTHORITY=/var/run/lightdm/root/:0 xdpyinfo | head -23 || true
    ps -eo pid,user,args | grep -E '[X]org|[r]ustdesk.*server|[u]nity-greeter|[c]ar190_nav|[b]ase_control.py|[r]oslaunch|[c]ontroller_server' || true
    grep -E 'Using config file|DUMMY\(0\).*Virtual|Server terminated|Fatal server error|no screens found' /var/log/Xorg.0.log || true
} > "$root/evidence/post_boot.txt" 2>&1
cat "$root/evidence/post_boot.txt"

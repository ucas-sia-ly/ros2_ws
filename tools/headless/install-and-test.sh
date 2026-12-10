#!/bin/bash
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo 'Run with sudo bash'; exit 1; }
root=$(cd -- "$(dirname -- "$0")" && pwd)
backup="$root/before"
mkdir -p "$backup" "$root/evidence" /etc/X11/car-headless
for target in /usr/local/sbin/car-headless-xorg /etc/X11/car-headless/xorg-dummy.conf /etc/lightdm/lightdm.conf.d/90-car-headless.conf; do
    if [[ -e "$backup$target" ]] || grep -Fxq "$target" "$backup/absent.txt" 2>/dev/null; then continue; fi
    if [[ -e "$target" ]]; then
        [[ -e "$backup$target" ]] || { mkdir -p "$backup$(dirname "$target")"; cp -a "$target" "$backup$target"; }
    else
        grep -Fxq "$target" "$backup/absent.txt" 2>/dev/null || echo "$target" >> "$backup/absent.txt"
    fi
done
install -m 0755 "$root/config/car-headless-xorg" /usr/local/sbin/car-headless-xorg
install -m 0644 "$root/config/xorg-dummy.conf" /etc/X11/car-headless/xorg-dummy.conf
test ! -e /tmp/.X91-lock || { echo 'Test display :91 occupied'; exit 1; }
testdir=$(mktemp -d /run/car-headless-test.XXXXXX)
testpid=
cleanup() {
    if [[ -n "$testpid" ]]; then kill "$testpid" 2>/dev/null || true; wait "$testpid" 2>/dev/null || true; fi
    rm -rf -- "$testdir"
}
trap cleanup EXIT
touch "$testdir/auth"
xauth -f "$testdir/auth" add :91 MIT-MAGIC-COOKIE-1 "$(mcookie)"
/usr/lib/xorg/Xorg :91 -config /etc/X11/car-headless/xorg-dummy.conf \
    -auth "$testdir/auth" -nolisten tcp -noreset -novtswitch -sharevts \
    -seat car-headless-test -logfile "$root/evidence/Xorg.dummy-test.log" \
    >"$root/evidence/dummy-test.stdout" 2>&1 &
testpid=$!
ready=no
for ((i=0;i<60;i++)); do
    if DISPLAY=:91 XAUTHORITY="$testdir/auth" xrandr --current >"$root/evidence/dummy-xrandr.txt" 2>&1; then ready=yes; break; fi
    kill -0 "$testpid" 2>/dev/null || break
    sleep .2
done
[[ "$ready" == yes ]] || { cat "$root/evidence/dummy-test.stdout"; echo 'Dummy test failed: LightDM configuration not enabled'; exit 1; }
grep -q 'DUMMY(0)' "$root/evidence/Xorg.dummy-test.log"
grep -q 'current 1280 x 720' "$root/evidence/dummy-xrandr.txt"
cat "$root/evidence/dummy-xrandr.txt" | head -12
install -m 0644 "$root/config/90-car-headless.conf" /etc/lightdm/lightdm.conf.d/90-car-headless.conf
lightdm --show-config > "$root/evidence/lightdm-effective.txt" 2>&1
grep -F 'xserver-command=/usr/local/sbin/car-headless-xorg -core' "$root/evidence/lightdm-effective.txt"
/usr/local/sbin/car-headless-xorg --check
echo 'Dummy test passed. Configuration installed for the next display-manager start. Current desktop unchanged.'

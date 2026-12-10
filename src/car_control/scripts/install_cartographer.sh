#!/usr/bin/env bash
# Extract official Foxy binaries to this workspace; no sudo or /opt changes.
set -euo pipefail
car_root=$(dirname -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")")
car_workspace=$(cd -- "$car_root/../.." && pwd)
car_destination="$car_workspace/runtime/dependencies/cartographer"
mkdir -p "$car_destination/downloads"
cd "$car_destination/downloads"
apt-get download \
  ros-foxy-cartographer=1.0.9001-1focal.20230527.033156 \
  ros-foxy-cartographer-ros=1.0.9003-1focal.20230606.035421 \
  ros-foxy-cartographer-ros-msgs=1.0.9003-1focal.20230527.050829
for car_deb in ros-foxy-cartographer_1.0.9001-1focal.20230527.033156_amd64.deb \
               ros-foxy-cartographer-ros_1.0.9003-1focal.20230606.035421_amd64.deb \
               ros-foxy-cartographer-ros-msgs_1.0.9003-1focal.20230527.050829_amd64.deb; do
  dpkg-deb -x "$car_deb" "$car_destination"
done
sha256sum ./*.deb > "$car_destination/packages.sha256"
# Make this a complete ament prefix as well as two package-level setups.
cat > "$car_destination/opt/ros/foxy/local_setup.bash" <<'SETUP'
car_dep_setup_prefix=$(dirname -- "${BASH_SOURCE[0]}")
source "$car_dep_setup_prefix/share/cartographer_ros_msgs/local_setup.bash"
source "$car_dep_setup_prefix/share/cartographer_ros/local_setup.bash"
unset car_dep_setup_prefix
SETUP
# Debian packages rely on the existing Foxy/system runtime. Report missing libs.
set +u
source /opt/ros/foxy/local_setup.bash
source "$car_destination/opt/ros/foxy/share/cartographer_ros_msgs/local_setup.bash"
source "$car_destination/opt/ros/foxy/share/cartographer_ros/local_setup.bash"
set -u
car_missing=$(ldd "$car_destination/opt/ros/foxy/lib/cartographer_ros/cartographer_node" | awk '/not found/ {print $1}')
if [[ -n "$car_missing" ]]; then
  echo "Missing system runtime libraries; install their Ubuntu packages: $car_missing" >&2
  exit 1
fi
printf 'Cartographer ready: %s\n' "$car_destination/opt/ros/foxy"

#!/usr/bin/env bash
# Isolated tests: no hardware, no permanent copies of source/configuration.
set -eo pipefail
if [[ ${CAR_TEST_CLEAN_ENV:-} != yes ]]; then
  exec env -i HOME="$HOME" USER="$(id -un)" \
    PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    LANG="${LANG:-C.UTF-8}" PYTHONDONTWRITEBYTECODE=1 CAR_TEST_CLEAN_ENV=yes \
    /bin/bash --noprofile --norc "$0" "$@"
fi
export PYTHONDONTWRITEBYTECODE=1
car_test_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
car_test_workspace=$(cd -- "$car_test_root/../.." && pwd)
source /opt/ros/foxy/local_setup.bash
car_cartographer_prefix="$car_test_workspace/runtime/dependencies/cartographer/opt/ros/foxy"
if [[ -f "$car_cartographer_prefix/share/cartographer_ros/local_setup.bash" ]]; then
  source "$car_cartographer_prefix/share/cartographer_ros_msgs/local_setup.bash"
  source "$car_cartographer_prefix/share/cartographer_ros/local_setup.bash"
fi
if [[ -f "$car_test_workspace/install/local_setup.bash" ]]; then
  source "$car_test_workspace/install/local_setup.bash"
fi
car_test_output="$car_test_workspace/runtime/car/tests"
mkdir -p "$car_test_output"
car_test_resources=$(mktemp -d /tmp/car_tests.XXXXXX)
finish_tests() {
  car_test_exit=$?
  for car_test_pair in \
    'mapping/mapping.json:mapping.json' \
    'mapping/mapping.log:mapping.log' \
    'goal_listener/test_result.json:goal_listener.json' \
    'nav2/virtual_nav2_result.json:nav2.json' \
    'nav2/virtual_nav2.log:nav2.log'; do
    car_test_source=${car_test_pair%%:*}
    car_test_target=${car_test_pair#*:}
    if [[ -f "$car_test_resources/evidence/$car_test_source" ]]; then
      cp "$car_test_resources/evidence/$car_test_source" "$car_test_output/$car_test_target"
    fi
  done
  for car_mapping_dir in "$car_test_resources"/evidence/mapping_*; do
    [[ -d "$car_mapping_dir" ]] || continue
    cp -a "$car_mapping_dir" "$car_test_output/"
  done
  rm -rf -- "$car_test_resources"
  exit "$car_test_exit"
}
trap finish_tests EXIT
exec > >(tee "$car_test_output/run.log") 2>&1
cp -a "$car_test_root/config" "$car_test_root/launch" "$car_test_resources/"
export CAR_ROOT="$car_test_resources" ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONPATH="$car_test_root:${PYTHONPATH:-}"
unset CAR_LOG_DIR
mkdir -p "$CAR_ROOT/evidence/goal_listener" "$CAR_ROOT/evidence/nav2"
for car_test in test_motion test_protocol test_serial_bridge test_collision test_mapping_input test_localization test_base_feedback test_motion_readiness test_command_router test_goal_listener test_navigation_control; do
  echo "Running $car_test (DDS88 localhost, no hardware)"
  python3 "$car_test_root/tests/$car_test.py"
done
if [[ ${1:-} == --lidar-only || ${1:-} == --slam-all || ${1:-} == --all ]]; then
  CAR_MAPPING_ODOMETRY=false python3 "$car_test_root/tests/test_mapping_closed_loop.py"
fi

if [[ ${1:-} == --mapping || ${1:-} == --cartographer || ${1:-} == --slam-all || ${1:-} == --all ]]; then
  python3 "$car_test_root/tests/test_mapping_closed_loop.py"
fi

if [[ ${1:-} == --nav2 || ${1:-} == --all ]]; then
  python3 "$car_test_root/tests/test_nav2_closed_loop.py"
fi

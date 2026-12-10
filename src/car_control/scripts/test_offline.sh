#!/usr/bin/env bash
# Every child test uses synthetic data and localhost DDS; no hardware entry points.
set -eo pipefail
if [[ ${CAR_TEST_CLEAN_ENV:-} != yes ]]; then
  exec env -i HOME="$HOME" USER="$(id -un)" \
    PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    LANG="${LANG:-C.UTF-8}" CAR_TEST_CPP_BUILD="${CAR_TEST_CPP_BUILD:-}" \
    PYTHONDONTWRITEBYTECODE=1 CAR_TEST_CLEAN_ENV=yes \
    /bin/bash --noprofile --norc "$0" "$@"
fi
export PYTHONDONTWRITEBYTECODE=1
car_test_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
car_test_workspace=$(cd -- "$car_test_root/../.." && pwd)
car_test_mode=${1:---quick}
case "$car_test_mode" in
  --help|-h)
    echo 'Usage: car test [--pure|--quick|--mapping|--lidar-only|--slam-all|--nav2|--exploration|--all]'
    echo 'Default: quick tests. --pure needs Python/PyYAML only; --all also runs built explore_lite C++ tests.'
    echo 'Use --list [MODE] to inspect a plan without loading ROS or running tests.'
    exit 0 ;;
  --list)
    car_test_mode=${2:---all}
    exec python3 "$car_test_root/scripts/test_catalog.py" "${car_test_mode#--}" ;;
esac
if [[ $# -gt 1 ]]; then echo 'Expected a single test mode; use --help.' >&2; exit 2; fi
car_test_mode=${car_test_mode#--}
# Validate coverage and arguments before loading ROS or creating any test process.
car_test_plan=$(python3 "$car_test_root/scripts/test_catalog.py" "$car_test_mode")
if [[ "$car_test_mode" != pure ]]; then
  if [[ ! -f /opt/ros/foxy/local_setup.bash ]]; then
    echo 'ROS 2 Foxy not found. Use --pure for Python-only checks.' >&2
    exit 1
  fi
  source /opt/ros/foxy/local_setup.bash
  car_cartographer_prefix="$car_test_workspace/runtime/dependencies/cartographer/opt/ros/foxy"
  if [[ -f "$car_cartographer_prefix/share/cartographer_ros/local_setup.bash" ]]; then
    source "$car_cartographer_prefix/share/cartographer_ros_msgs/local_setup.bash"
    source "$car_cartographer_prefix/share/cartographer_ros/local_setup.bash"
  fi
  if [[ -f "$car_test_workspace/install/local_setup.bash" ]]; then
    source "$car_test_workspace/install/local_setup.bash"
  fi
fi
car_test_output="$car_test_workspace/runtime/car/tests/$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$car_test_output"
car_test_resources=$(mktemp -d /tmp/car_tests.XXXXXX)
car_test_label=interrupted
finish_tests() {
  car_test_exit=$?
  set +e
  if [[ -d "$car_test_resources/evidence" ]]; then
    mkdir -p "$car_test_output/$car_test_label"
    cp -a "$car_test_resources/evidence/." "$car_test_output/$car_test_label/"
  fi
  rm -rf -- "$car_test_resources"
  echo "Test output: $car_test_output (exit $car_test_exit)"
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
printf '%s\n' "$car_test_plan" > "$car_test_output/plan.tsv"
run_cpp_tests() {
  car_test_cpp_build=${CAR_TEST_CPP_BUILD:-"$car_test_workspace/build/explore_lite"}
  if [[ ! -f "$car_test_cpp_build/CTestTestfile.cmake" ||
        ! -x "$car_test_cpp_build/test_retry_queue" ||
        ! -x "$car_test_cpp_build/test_costmap_updates" ]]; then
    echo "C++ test targets missing in $car_test_cpp_build. Run bash ./car build with BUILD_TESTING enabled first." >&2
    return 1
  fi
  mkdir -p "$CAR_ROOT/evidence/cpp"
  car_test_cpp_status=0
  (cd -- "$car_test_cpp_build" && ctest --output-on-failure) || car_test_cpp_status=$?
  if [[ -d "$car_test_cpp_build/test_results" ]]; then
    cp -a "$car_test_cpp_build/test_results" "$CAR_ROOT/evidence/cpp/"
  fi
  if [[ -f "$car_test_cpp_build/Testing/Temporary/LastTest.log" ]]; then
    cp "$car_test_cpp_build/Testing/Temporary/LastTest.log" "$CAR_ROOT/evidence/cpp/"
  fi
  return "$car_test_cpp_status"
}
while IFS=$'\t' read -r car_test_name car_test_variant; do
  car_test_label="$car_test_name-$car_test_variant"
  echo "Running $car_test_name [$car_test_variant] (localhost DDS, no hardware)"
  if [[ "$car_test_variant" == ctest ]]; then
    run_cpp_tests
  elif [[ "$car_test_variant" == lidar-only ]]; then
    CAR_MAPPING_ODOMETRY=false python3 "$car_test_root/tests/$car_test_name.py"
  else
    CAR_MAPPING_ODOMETRY=true python3 "$car_test_root/tests/$car_test_name.py"
  fi
  mv "$CAR_ROOT/evidence" "$car_test_output/$car_test_label"
  mkdir -p "$CAR_ROOT/evidence/goal_listener" "$CAR_ROOT/evidence/nav2"
  car_test_label=interrupted
done <<< "$car_test_plan"

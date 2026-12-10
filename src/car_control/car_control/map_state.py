"""Save resumable Cartographer state; occupancy-map export remains `car save NAME`."""

import argparse
from pathlib import Path
import shlex
import threading
import rclpy
from rclpy.node import Node
from .common import wait


def state_path(filename):
    path = Path(filename).expanduser().resolve()
    return path if path.suffix == ".pbstream" else Path(str(path) + ".pbstream")


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Save a mapper state for car map state:=PATH"
    )
    parser.add_argument("filename")
    a = parser.parse_args(args)
    path = state_path(a.filename)
    if path.exists():
        parser.error("State already exists; choose another name")
    path.parent.mkdir(parents=True, exist_ok=True)
    from cartographer_ros_msgs.srv import WriteState

    request = WriteState.Request()
    request.filename = str(path)
    if hasattr(request, "include_unfinished_submaps"):
        request.include_unfinished_submaps = True
    rclpy.init()
    node = Node("car_map_state")
    worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    try:
        client = node.create_client(WriteState, "/write_state")
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Cartographer is not running: /write_state")
        response = wait(node, client.call_async(request), 60.0)
        if hasattr(response, "status") and response.status.code != 0:
            raise RuntimeError(response.status.message)
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError("Mapper did not write a complete state; inspect its log")
        print("Saved state: " + str(path))
        mode = None
        from rcl_interfaces.srv import GetParameters

        mode_client = node.create_client(
            GetParameters, "/car_mapping_input/get_parameters"
        )
        if mode_client.wait_for_service(timeout_sec=1.0):
            query = GetParameters.Request()
            query.names = ["require_odometry"]
            values = wait(node, mode_client.call_async(query), 3.0).values
            if len(values) == 1 and values[0].type == 1:
                mode = values[0].bool_value
        command = "car map " + shlex.quote("state:=" + str(path))
        if mode is not None:
            command += " use_odometry:=" + str(mode).lower()
        print("Resume: " + command)
        if mode is not True:
            print(
                "Lidar-only sessions require use_odometry:=false and hardware odom_tf:=false."
            )
    finally:
        rclpy.shutdown()
        worker.join(timeout=2)
        node.destroy_node()


if __name__ == "__main__":
    main()

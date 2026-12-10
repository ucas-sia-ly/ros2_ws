"""Real parameter-service preflight against a synthetic, non-driving node."""

import os

os.environ.update(ROS_DOMAIN_ID="88", ROS_LOCALHOST_ONLY="1")
import json
import threading
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
from car_control.common import require_motion_enabled

rclpy.init()
n = Node("readiness_test")
fake = Node("fake_base_configuration")
enabled = False


def respond(request, response):
    assert request.names == ["motion_enabled"]
    response.values = [ParameterValue(type=1, bool_value=enabled)]
    return response


fake.create_service(GetParameters, "/car_base/get_parameters", respond)
e = SingleThreadedExecutor()
e.add_node(n)
e.add_node(fake)
t = threading.Thread(target=e.spin, daemon=True)
t.start()
try:
    try:
        require_motion_enabled(n)
        raise AssertionError("Disabled output accepted")
    except RuntimeError as error:
        assert "motion_enabled=false" in str(error)
    enabled = True
    require_motion_enabled(n)
    print(
        json.dumps(
            dict(
                disabled_output_rejected=True,
                enabled_output_accepted=True,
                physical_hardware=False,
                passed=True,
            )
        )
    )
finally:
    e.shutdown()
    t.join(timeout=2)
    n.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()

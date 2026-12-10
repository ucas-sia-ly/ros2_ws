"""Permission adapter regressions; these exercise no publishers or physical base."""

import json
import threading
import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace

from car_control.exploration_supervisor import ExplorationSupervisor, mapping_problem
from car_control.command_router import CommandRouter
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Client:
    srv_name = "fake_service"

    def __init__(self):
        self.requests = []
        self.on_call = None

    def service_is_ready(self):
        return True

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.requests.append(request)
        if self.on_call:
            self.on_call()
        future = Future()
        future.set_result(SimpleNamespace(success=True))
        return future


class SupervisorTests(unittest.TestCase):
    def test_recent_mapping_status_cannot_hide_stopped_mapping_scans(self):
        good = dict(state="tracking", scan_age=0.1, odometry_fault=None)
        self.assertIsNone(mapping_problem(good, 0.1))
        self.assertIsNotNone(mapping_problem(good, 2.0))
        self.assertIsNotNone(mapping_problem(dict(good, scan_age=0.8), 0.1))
        self.assertIsNotNone(mapping_problem(dict(good, state="paused"), 0.1))
        self.assertIsNotNone(mapping_problem(dict(good, odometry_fault="reset"), 0.1))
        self.assertIsNotNone(mapping_problem(dict(good, scan_age=float("nan")), 0.1))

    def test_start_rejects_missing_browser_lease_before_any_control_request(self):
        fake = SimpleNamespace(
            lock=threading.RLock(),
            closing=False,
            state="idle",
            last_lease=0.0,
            lease_timeout=0.7,
        )
        response = ExplorationSupervisor.request(fake, "start", Trigger.Response())
        self.assertFalse(response.success)
        self.assertEqual(fake.state, "idle")

    def test_pause_invalidates_pending_start_and_stops_both_execution_paths(self):
        fake = SimpleNamespace(
            lock=threading.RLock(),
            generation=7,
            state="running",
            last_pose=(1, 2, 0),
            resume_pub=Publisher(),
            disarm=Client(),
            cancel=Client(),
            lease_pub=Publisher(),
        )
        ExplorationSupervisor.halt(fake, "paused", "lost lease")
        self.assertEqual(fake.generation, 8)
        self.assertEqual(fake.state, "paused")
        self.assertFalse(fake.resume_pub.messages[-1].data)
        self.assertEqual(len(fake.disarm.requests), 1)
        self.assertEqual(len(fake.cancel.requests), 1)
        ExplorationSupervisor.tick(fake)
        self.assertEqual(fake.lease_pub.messages, [])

    def test_late_arm_or_parameter_reply_compensates_after_stop(self):
        stopped = []
        fake = SimpleNamespace(
            generation=4, closing=False, halt=lambda *a, **k: stopped.append(a)
        )
        client = Client()
        client.on_call = lambda: setattr(fake, "generation", 5)
        ExplorationSupervisor.call(fake, client, object(), generation=4)
        self.assertEqual(len(stopped), 1)
        self.assertEqual(stopped[0][0], "paused")

    def test_old_periodic_paused_status_does_not_cancel_new_start(self):
        stopped = []
        fake = SimpleNamespace(
            state="running",
            started=time.monotonic(),
            received={},
            halt=lambda *a, **k: stopped.append((a, k)),
        )
        message = String(data=json.dumps(dict(state="paused")))
        ExplorationSupervisor.receive(fake, "backend", message)
        self.assertEqual(stopped, [])
        fake.started -= 1.0
        ExplorationSupervisor.receive(fake, "backend", message)
        self.assertEqual(len(stopped), 1)

    def test_loop_closure_jump_pauses_instead_of_silently_rearming(self):
        stamp = SimpleNamespace(sec=10, nanosec=0)
        message = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
        transform = SimpleNamespace(
            header=SimpleNamespace(stamp=stamp),
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=1.0, y=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        now = time.monotonic()
        fake = SimpleNamespace(
            last_lease=now,
            lease_timeout=0.7,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)
            ),
            received={
                "scan": (message, now),
                "odom": (message, now),
                "mapping": (dict(state="tracking", scan_age=0.1), now),
            },
            buf=SimpleNamespace(lookup_transform=lambda *a: transform),
            last_pose=(0.0, 0.0, 0.0),
        )
        with self.assertRaisesRegex(RuntimeError, "回环"):
            ExplorationSupervisor.health(
                fake, check_gate=False, check_backend=False, check_lifecycle=False
            )


    def healthy_idle(self, x=0.0):
        stamp = SimpleNamespace(sec=10, nanosec=0)
        sensor = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
        transform = SimpleNamespace(
            header=SimpleNamespace(stamp=stamp),
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=x, y=0.0),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        now = time.monotonic()
        fake = SimpleNamespace(
            state="idle", message="ready", started=0.0,
            last_lease=0.0, lease_timeout=0.7, last_pose=None,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)
            ),
            received={
                "scan": (sensor, now), "odom": (sensor, now),
                "mapping": (dict(state="tracking", scan_age=0.1), now),
                "backend": (dict(state="paused"), now),
                "gate": (dict(mode="disarmed"), now),
            },
            buf=SimpleNamespace(lookup_transform=lambda *a: transform),
            lifecycle_clients={"planner_server": None},
            lifecycle={"planner_server": (3, now)},
            status_pub=Publisher(), lease_pub=Publisher(),
        )
        fake.health = lambda **kwargs: ExplorationSupervisor.health(fake, **kwargs)
        return fake

    def test_idle_can_be_ready_without_browser_lease_but_requires_live_backend(self):
        fake = self.healthy_idle()
        ExplorationSupervisor.status(fake)
        ready = json.loads(fake.status_pub.messages[-1].data)
        self.assertTrue(ready["ready"])
        self.assertEqual(ready["blockers"], [])
        fake.received["backend"] = (dict(state="paused"), time.monotonic() - 3)
        ExplorationSupervisor.status(fake)
        self.assertFalse(json.loads(fake.status_pub.messages[-1].data)["ready"])
        self.assertEqual(fake.lease_pub.messages, [])

    def test_waiting_keeps_authorized_exploration_alive_without_resume_request(self):
        fake = self.healthy_idle()
        fake.state = "running"
        fake.started = time.monotonic() - 2
        fake.last_lease = time.monotonic()
        fake.received["gate"] = (dict(mode="nav"), time.monotonic())
        fake.halt = lambda *a, **k: self.fail("waiting must not stop exploration")
        ExplorationSupervisor.receive(fake, "backend", String(data=json.dumps(
            dict(state="waiting", failed_count=5, deferred_count=3, retry_after=6.5)
        )))
        ExplorationSupervisor.tick(fake)
        self.assertEqual(fake.state, "running")
        self.assertIn("等待", fake.message)
        self.assertEqual([m.data for m in fake.lease_pub.messages], ["nav"])
        ExplorationSupervisor.status(fake)
        status = json.loads(fake.status_pub.messages[-1].data)
        self.assertEqual(status["backend_state"], "waiting")
        self.assertEqual((status["failed_count"], status["deferred_count"], status["retry_after"]), (5, 3, 6.5))
        fake.state = "paused"
        fake.lease_pub.messages.clear()
        ExplorationSupervisor.receive(fake, "backend", String(data='{"state":"navigating"}'))
        ExplorationSupervisor.tick(fake)
        self.assertEqual(fake.state, "paused")
        self.assertEqual(fake.lease_pub.messages, [])

    def test_waiting_does_not_bypass_browser_lease_or_scan_health(self):
        for broken in ("lease", "scan"):
            with self.subTest(broken=broken):
                fake = self.healthy_idle()
                fake.state = "running"
                fake.started = time.monotonic() - 2
                fake.last_lease = time.monotonic()
                fake.received["gate"] = (dict(mode="nav"), time.monotonic())
                fake.received["backend"] = (dict(state="waiting"), time.monotonic())
                if broken == "lease":
                    fake.last_lease -= 2
                else:
                    message, _ = fake.received["scan"]
                    fake.received["scan"] = (message, time.monotonic() - 2)
                stops = []
                fake.halt = lambda *a: stops.append(a)
                ExplorationSupervisor.tick(fake)
                self.assertTrue(stops)
                self.assertEqual(stops[0][0], "paused")
                self.assertEqual(fake.lease_pub.messages, [])

    def waiting_gate(self, mode="nav"):
        command = Twist()
        command.linear.x = 0.1
        now = time.monotonic()
        fake = SimpleNamespace(
            mode=mode, reason="armed", state={mode: (command, now - 5)},
            arm_time=now - 10, lease=now, source_leases={},
            last_input=(0.1, 0.0, 0.0), last_output=(0.1, 0.0, 0.0), pub=Publisher(),
            publishers=lambda: None, sensors=lambda mode: None,
            get_logger=lambda: SimpleNamespace(info=lambda *a: None, warn=lambda *a: None),
        )
        fake.command_output = lambda now: CommandRouter.command_output(fake, now)
        fake.off = lambda reason: CommandRouter.off(fake, reason)
        return fake

    def test_planning_silence_never_replays_old_command_and_lease_loss_latches_stop(self):
        fake = self.waiting_gate()
        CommandRouter.tick(fake)
        self.assertEqual(fake.mode, "nav")
        self.assertEqual(fake.last_output, (0.0, 0.0, 0.0))
        self.assertEqual(fake.last_input, (0.0, 0.0, 0.0))
        fake.lease -= 2
        CommandRouter.tick(fake)
        self.assertEqual(fake.mode, "disarmed")
        self.assertIn("lease expired", fake.reason)
        fake.lease = time.monotonic()
        command = Twist()
        command.linear.x = 0.1
        fake.state["nav"] = (command, time.monotonic())
        CommandRouter.tick(fake)
        self.assertEqual(fake.mode, "disarmed")
        self.assertEqual(fake.last_output, (0.0, 0.0, 0.0))

    def test_planning_wait_still_disarms_on_sensor_loss(self):
        fake = self.waiting_gate()
        def stale_scan(mode):
            raise RuntimeError("stale scan")
        fake.sensors = stale_scan
        CommandRouter.tick(fake)
        self.assertEqual(fake.mode, "disarmed")
        self.assertEqual(fake.reason, "stale scan")

    def test_manual_and_serial_silence_keep_latched_stop(self):
        for mode in ("manual", "serial"):
            with self.subTest(mode=mode):
                fake = self.waiting_gate(mode)
                CommandRouter.tick(fake)
                self.assertEqual(fake.mode, "disarmed")
                self.assertEqual(fake.reason, "input command stale")

    def test_readiness_poll_cannot_erase_jump_before_running_tick(self):
        fake = self.healthy_idle(x=1.0)
        fake.last_pose = (0.0, 0.0, 0.0)
        ExplorationSupervisor.status(fake)
        self.assertEqual(fake.last_pose, (0.0, 0.0, 0.0))
        fake.state = "running"
        fake.last_lease = time.monotonic()
        stops = []
        def halt(state, message):
            fake.state = state
            stops.append(message)
        fake.halt = halt
        ExplorationSupervisor.tick(fake)
        self.assertEqual(fake.state, "paused")
        self.assertTrue(any("回环" in reason for reason in stops))
        self.assertEqual(fake.lease_pub.messages, [])


    def test_cartographer_gate_uses_live_mapping_instead_of_fake_amcl(self):
        healthy = self.healthy_idle()
        source = SimpleNamespace(value="cartographer")
        fake = SimpleNamespace(
            state={"mapping": (
                String(data=json.dumps(dict(state="tracking", scan_age=0.1))),
                time.monotonic(),
            )},
            get_parameter=lambda name: source,
            buf=healthy.buf,
            last_map=None,
        )
        scan = SimpleNamespace(range_min=0.1, range_max=8.0, ranges=[1.0] * 180)
        CommandRouter.check_navigation_localization(fake, scan, 10.0)
        self.assertEqual(fake.last_map, (0.0, 0.0, 0.0))
        source.value = "amcl"
        with self.assertRaisesRegex(RuntimeError, "AMCL"):
            CommandRouter.check_navigation_localization(fake, scan, 10.0)
        source.value = "cartographer"
        fake.state["mapping"] = (
            String(data=json.dumps(dict(state="paused", scan_age=0.1))),
            time.monotonic(),
        )
        with self.assertRaisesRegex(RuntimeError, "paused"):
            CommandRouter.check_navigation_localization(fake, scan, 10.0)

    def test_localization_source_cannot_change_while_gate_is_armed(self):
        fake = SimpleNamespace(mode="nav", last_map=(0.0, 0.0, 0.0))
        parameter = SimpleNamespace(name="localization_source", value="cartographer")
        self.assertFalse(CommandRouter.validate_parameters(fake, [parameter]).successful)
        fake.mode = "disarmed"
        self.assertTrue(CommandRouter.validate_parameters(fake, [parameter]).successful)
        self.assertIsNone(fake.last_map)


if __name__ == "__main__":
    unittest.main()

from concurrent.futures import Future
from car_console.polling import poll_service


class Client:
    def __init__(self):
        self.available = True
        self.calls = []
        self.removed = []

    def service_is_ready(self):
        return self.available

    def call_async(self, request):
        future = Future()
        self.calls.append(future)
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


def test_lost_startup_response_times_out_and_fresh_query_recovers():
    client = Client()
    pending = {}
    assert poll_service(pending, "planner", client, None, 0)[0] == "waiting"
    assert poll_service(pending, "planner", client, None, 1)[0] == "waiting"
    assert len(client.calls) == 1
    assert poll_service(pending, "planner", client, None, 2)[0] == "timeout"
    assert client.calls[0].cancelled() and not pending
    assert client.removed == [client.calls[0]]
    assert poll_service(pending, "planner", client, None, 3)[0] == "waiting"
    client.calls[1].set_result("active")
    assert poll_service(pending, "planner", client, None, 3.1) == ("ready", "active")


def test_service_disappearance_cancels_old_query():
    client = Client()
    pending = {}
    poll_service(pending, "amcl", client, None, 0)
    client.available = False
    assert poll_service(pending, "amcl", client, None, 0.1) == ("unavailable", None)
    assert client.calls[0].cancelled() and not pending


def test_error_response_can_be_retried():
    client = Client()
    pending = {}
    poll_service(pending, "motion", client, None, 0)
    client.calls[0].set_exception(RuntimeError("lost server"))
    assert poll_service(pending, "motion", client, None, 0.1) == ("error", None)
    poll_service(pending, "motion", client, None, 1)
    assert len(client.calls) == 2

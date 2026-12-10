from fastapi.testclient import TestClient
import console.server as server
import pytest
from starlette.websockets import WebSocketDisconnect

BASE = "http://127.0.0.1:8766"


def test_host_origin_and_session_token(monkeypatch):
    # No lifespan context: never creates a real SSH connection in unit tests.
    client = TestClient(server.app, base_url=BASE)
    assert client.get("/api/bootstrap").status_code == 200
    assert (
        client.get("/api/bootstrap", headers={"host": "attacker.example"}).status_code
        == 403
    )
    assert (
        client.get(
            "/api/bootstrap", headers={"origin": "https://attacker.example"}
        ).status_code
        == 403
    )
    assert client.post("/anywhere").status_code == 403
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect(
            "/ws?token=incorrect", headers={"host": "127.0.0.1:8766", "origin": BASE}
        ):
            pass
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect(
            "/ws?token=" + server.TOKEN,
            headers={"host": "127.0.0.1:8766", "origin": "https://attacker.example"},
        ):
            pass
    with client.websocket_connect(
        "/ws?token=" + server.TOKEN + "&demo=1",
        headers={"origin": BASE, "host": "127.0.0.1:8766"},
    ) as ws:

        def call(method, params=None):
            ws.send_json(dict(id=method, method=method, params=params or {}))
            while True:
                row = ws.receive_json()
                if row.get("id") == method:
                    return row

        assert "error" in call("shell", {"command": "touch /tmp/no"})
        old = dict(server.transport.profile)

        async def forbidden(*_a, **_k):
            raise AssertionError("demo touched real SSH")

        monkeypatch.setattr(server.transport, "call", forbidden)
        monkeypatch.setattr(server.transport, "connect", forbidden)
        assert call("connect")["result"]["connected"]
        assert call("maps")["result"][0]["name"] == "demo_room"
        assert (
            call("profile", {"alias": "demo-local"})["result"]["alias"] == "demo-local"
        )
        assert server.transport.profile == old
        owner = "test_client_browser_012345"
        assert "result" in call("heartbeat", {"client": owner})
        assert "error" in call("heartbeat", {"client": "different_client_012345"})

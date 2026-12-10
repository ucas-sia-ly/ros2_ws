import asyncio
from pathlib import Path

from fastapi.testclient import TestClient

from console import server, transport


def test_portable_ssh_config_is_local_to_project(monkeypatch, tmp_path):
    monkeypatch.setattr(transport, "ROOT", tmp_path)
    assert transport.ssh_settings()[1] == Path.home() / ".ssh/config"
    config = tmp_path / "data/ssh/config"
    config.parent.mkdir(parents=True)
    config.write_text("Host car\n")
    assert transport.ssh_settings()[1] == config


def test_shutdown_requires_local_session_token(monkeypatch):
    client = TestClient(server.app, base_url="http://127.0.0.1:8766")
    assert client.post("/api/shutdown").status_code == 403
    monkeypatch.setattr(server.app.state, "request_shutdown", None, raising=False)
    assert client.post("/api/shutdown", headers={"x-console-token": server.TOKEN}).status_code == 409


def test_portable_shutdown_calls_graceful_server_hook(monkeypatch):
    calls = []
    monkeypatch.setattr(server.app.state, "request_shutdown", lambda: calls.append(True), raising=False)

    async def run():
        result = await server.shutdown()
        assert "message" in result
        await asyncio.sleep(.15)

    asyncio.run(run())
    assert calls == [True]

"""Portable service runner with a graceful, authenticated stop hook."""

import uvicorn
from console.server import app


def main():
    server = uvicorn.Server(uvicorn.Config(
        app, host="127.0.0.1", port=8766, access_log=False,
        log_level="warning", timeout_graceful_shutdown=8,
    ))
    app.state.request_shutdown = lambda: setattr(server, "should_exit", True)
    server.run()


if __name__ == "__main__":
    main()

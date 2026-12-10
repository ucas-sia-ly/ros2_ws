"""Bound service queries so a lost response cannot freeze readiness forever."""


def poll_service(pending, key, client, request, now, timeout=2.0):
    item = pending.get(key)
    if not client.service_is_ready():
        if item:
            pending.pop(key)
            item[0].cancel()
            client.remove_pending_request(item[0])
        return "unavailable", None
    if item:
        future, started = item
        if future.done():
            pending.pop(key)
            try:
                return "ready", future.result()
            except Exception:
                return "error", None
        if now - started >= timeout:
            pending.pop(key)
            future.cancel()
            client.remove_pending_request(future)
            return "timeout", None
        return "waiting", None
    pending[key] = (client.call_async(request), now)
    return "waiting", None

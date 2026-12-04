"""Optional local JSON dashboard, using the same store as ROS and Python clients."""

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlsplit

from . import codec
from .redis_backend import StoreError

_PAGE = b"""<!doctype html><meta charset="utf-8"><title>Robot status</title>
<h1>Robot status</h1><p>Live values include their original update time.
Persistent configuration is marked separately.</p><pre id="status"></pre>
<script>async function refresh(){try{const r=await fetch('/api/status');
document.getElementById('status').textContent=JSON.stringify(await r.json(),null,2)}
catch(e){document.getElementById('status').textContent='Store unavailable'}}
refresh();setInterval(refresh,1000)</script>"""


def json_view(value):
    """Ordinary JSON stays ordinary; array/bytes values use explicit safe codec tags."""
    if isinstance(value, dict):
        return {key: json_view(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_view(item) for item in value]
    if value is None or type(value) in (str, int, float, bool):
        return value
    return codec.encode(value)


class StatusWeb:
    def __init__(self, backend, host="127.0.0.1", port=8005):
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def respond(self, code, payload, mime="application/json"):
                body = (
                    payload
                    if isinstance(payload, bytes)
                    else json.dumps(json_view(payload), allow_nan=False).encode()
                )
                self.send_response(code)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                parts = [unquote(p) for p in urlsplit(self.path).path.split("/") if p]
                try:
                    if not parts:
                        self.respond(200, _PAGE, "text/html; charset=utf-8")
                    elif parts == ["api", "namespaces"]:
                        self.respond(200, {"success": True, "namespaces": backend.get_namespaces()})
                    elif parts[:2] == ["api", "status"] and len(parts) in (2, 3):
                        status = backend.list_status(parts[2] if len(parts) == 3 else None)
                        self.respond(200, {"success": True, "status": status})
                    else:
                        self.respond(404, {"success": False, "message": "Unknown endpoint"})
                except (StoreError, ValueError):
                    self.respond(
                        503, {"success": False, "message": "Store unavailable or invalid data"}
                    )

            def do_DELETE(self):
                # Browser requests from other origins must not mutate local status.
                if self.headers.get("Origin") or self.headers.get("Sec-Fetch-Site") == "cross-site":
                    self.respond(403, {"success": False, "message": "Cross-origin write rejected"})
                    return
                parts = [unquote(p) for p in urlsplit(self.path).path.split("/") if p]
                try:
                    if parts[:2] == ["api", "status"] and len(parts) == 4:
                        deleted = backend.delete_status(parts[2], parts[3])
                    elif parts[:2] == ["api", "namespace"] and len(parts) == 3:
                        deleted = backend.delete_status(parts[2])
                    else:
                        self.respond(404, {"success": False, "message": "Unknown endpoint"})
                        return
                    self.respond(200, {"success": True, "deleted": deleted})
                except (StoreError, ValueError):
                    self.respond(503, {"success": False, "message": "Delete failed"})

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

"""Local dashboard transport for the calibration node's shared operations."""

import json
import logging
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


class CalibrationWeb:
    def __init__(
        self, console, host, port, *, root_path="/calibration", api_prefix="/api/calibration/"
    ):
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def failure(self, exc):
                expected = isinstance(exc, (ValueError, KeyError, OSError, RuntimeError))
                if not expected:
                    logging.getLogger(__name__).exception("Dashboard request failed: %s", self.path)
                self.send(
                    409 if expected else 500,
                    json.dumps({"error": str(exc) or type(exc).__name__}).encode(),
                )

            def send(self, code, body, content_type="application/json"):
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                try:
                    path = urlsplit(self.path).path
                    result = console.get(root_path if path in {"/", "/devices"} else path)
                    self.send(
                        *(
                            result
                            or (
                                404,
                                json.dumps({"error": "No dashboard resource: " + path}).encode(),
                                "application/json",
                            )
                        )
                    )
                except Exception as exc:
                    self.failure(exc)

            def do_POST(self):
                try:
                    # A foreign page must not be able to submit robot operations.
                    host_header = self.headers.get("Host", "")
                    origin = self.headers.get("Origin")
                    if origin and origin != "http://" + host_header:
                        raise ValueError("same-origin requests required")
                    if self.headers.get("Sec-Fetch-Site") == "cross-site":
                        raise ValueError("same-origin requests required")
                    if self.headers.get_content_type() != "application/json":
                        raise ValueError("application/json required")
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length <= 1_000_000:
                        raise ValueError("invalid request size")
                    payload = json.loads(self.rfile.read(length))
                    path = urlsplit(self.path).path
                    if not path.startswith(api_prefix) or not isinstance(payload, dict):
                        raise ValueError("unknown acquisition request")
                    result = console.post(path, payload)
                    self.send(200, json.dumps(result, allow_nan=False).encode())
                except Exception as exc:
                    self.failure(exc)

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=3)

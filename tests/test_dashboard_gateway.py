"""The web client forwards identity and uncertainty, never owns a controller."""

import json
import re

import httpx
from fastapi.testclient import TestClient
from robot_application_toolkit.dashboard_gateway import create_dashboard


def test_shared_ui_changes_invalidate_entry_and_nested_module_cache(tmp_path, monkeypatch):
    from fastapi import FastAPI
    from robot_application_toolkit import dashboard_gateway

    web, shared = tmp_path / "web", tmp_path / "shared"
    web.mkdir()
    shared.mkdir()
    (web / "index.html").write_text("""<html><head>
      <script type="importmap">{"imports":{"three":"/vendor/three.module.js"}}</script>
      <script src="/app.js" type="module"></script><link href="/styles.css" rel="stylesheet">
      </head></html>""")
    (web / "app.js").write_text("import '/shared/realtime_control.js'; import './viewer.js';")
    (web / "viewer.js").write_text("export const viewer = 1;")
    (web / "styles.css").write_text("body { margin: 0; }")
    (shared / "realtime_control.js").write_text("export const revision = 1;")
    monkeypatch.setattr(dashboard_gateway, "SHARED_WEB", shared)
    app = FastAPI()
    dashboard_gateway.mount_shared_web(app)
    dashboard_gateway.mount_dashboard_web(app, web)
    with TestClient(app) as client:
        first = client.get("/")
        assert first.headers["cache-control"] == "no-store"
        imports = json.loads(re.search(r'<script type="importmap">(.*?)</script>', first.text)[1])[
            "imports"
        ]
        assert imports["three"] == "/vendor/three.module.js"
        entry = re.search(r'src="([^"]+)"', first.text)[1]
        assert entry == imports["/app.js"] and "?v=" in entry
        assert "?v=" in imports["/viewer.js"] and "?v=" in imports["/shared/realtime_control.js"]
        assert client.get(entry).text == (web / "app.js").read_text()
        assert client.get(imports["/shared/realtime_control.js"]).text.endswith("1;")
        assert client.get("/index.html").text == first.text
        (shared / "realtime_control.js").write_text("export const revision = 2;")
        second = client.get("/")
        assert entry not in second.text
        assert second.headers["cache-control"] == "no-store"


def test_client_forwards_control_token_and_does_not_retry_unknown_result(tmp_path, monkeypatch):
    (tmp_path / "index.html").write_text("<html>independent client</html>")
    sent = []

    def upstream(request):
        sent.append(request)
        if request.url.path == "/api/stop":
            raise httpx.ReadTimeout("result unknown", request=request)
        if request.url.path == "/api/movej":
            return httpx.Response(409, json={"detail": "another control owner"})
        return httpx.Response(200, json={"connected": True})

    original = httpx.AsyncClient
    monkeypatch.setattr(
        httpx, "AsyncClient", lambda **kw: original(transport=httpx.MockTransport(upstream), **kw)
    )
    with TestClient(create_dashboard("http://controller.test:8088", tmp_path)) as browser:
        assert browser.get("/").status_code == 200 and not sent
        result = browser.post(
            "/api/movej", json={"positions": [0] * 6}, headers={"X-Control-Token": "owner-a"}
        )
        assert result.status_code == 409 and result.json()["detail"] == "another control owner"
        assert sent[-1].headers["X-Control-Token"] == "owner-a"
        assert json.loads(sent[-1].content) == {"positions": [0] * 6}
        assert sent[-1].url.host == "controller.test"
        result = browser.post("/api/stop", headers={"X-Control-Token": "owner-a"})
        assert result.status_code == 503 and "not retried" in result.json()["detail"]
        assert len(sent) == 2
    assert len(sent) == 2  # Closing the dashboard sends no stop, disable or lease mutation.

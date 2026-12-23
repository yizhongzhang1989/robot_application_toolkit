"""Browser-only optical/HTTP fixtures; never contacts ROS or physical devices."""

import json
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files

import cv2
import numpy as np
import pytest

if os.getenv("ROBOT_TEST_BROWSER") != "1":
    pytest.skip("Set ROBOT_TEST_BROWSER=1 for actual Chromium", allow_module_level=True)

from playwright.sync_api import expect, sync_playwright


@pytest.fixture
def preview_page():
    control = dict(session="a", frame="good", live="good", state="good")
    jpegs = {
        identity: cv2.imencode(".jpg", np.full((100, 160, 3), color, np.uint8))[1].tobytes()
        for identity, color in [("camera", (30, 80, 150)), ("camera_b", (180, 90, 20))]
    }
    assets = files("robot_calibration_ros").joinpath("profiles/calibration")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            route = re.fullmatch(r"/api/calibration/cameras/([^/]+)/(live|preview.jpg)", path)
            camera_id = route[1] if route else "camera"
            if route:
                path = "/api/calibration/" + route[2]
            stamp = time.time()
            code, mime = 200, "application/json"
            if path == "/":
                body, mime = assets.joinpath("calibration.html").read_bytes(), "text/html"
            elif path.startswith("/calibration-assets/web/"):
                name = path.rsplit("/", 1)[-1]
                body = assets.joinpath(name).read_bytes()
                mime = "text/javascript" if name.endswith(".js") else "text/css"
            elif path == "/api/calibration/state":
                code = 503 if control["state"] == "error" else 200
                selected = dict(
                    id=control["session"],
                    name="Optical fixture",
                    robot_id=None,
                    camera_id="camera",
                    calibration_mode="intrinsic",
                    samples=[],
                )
                body = dict(
                    mode="sim",
                    robots=[],
                    cameras=[{"id": "camera"}, {"id": "camera_b"}],
                    sessions=[],
                    selected=selected if control["session"] else None,
                    default_pattern={},
                    job=None,
                    solution=None,
                    board=None,
                    scene={},
                )
                body.update(control.get("state_data", {}))
            elif path == "/api/calibration/live":
                code = 503 if control["live"] == "error" else 200
                body = dict(
                    session_id=control["session"],
                    camera_id=camera_id,
                    robots=control.get("state_data", {}).get("robots", []),
                    board={},
                    image=dict(
                        timestamp=stamp, sequence=int(stamp * 30), fresh=control["live"] != "stale"
                    ),
                )
            elif path == "/api/calibration/preview.jpg":
                code = 503 if control["frame"] == "error" else 200
                body = b"not a JPEG" if control["frame"] == "corrupt" else jpegs[camera_id]
                mime = "image/jpeg"
            else:
                code, body = 404, {}
            self.send(code, body, mime)

        def do_POST(self):
            action = self.path.rsplit("/", 1)[-1]
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            control.setdefault("requests", []).append((action, payload))
            handler = control.get("post_handler")
            code, body = handler(action, payload) if handler else (409, {"error": "no handler"})
            self.send(code, body, "application/json")

        def send(self, code, body, mime):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with sync_playwright() as playwright:
            browser = getattr(playwright, os.getenv("CALIBRATION_TEST_BROWSER", "chromium")).launch(
                headless=True
            )
            page = browser.new_page()
            page.add_init_script("""window.pendingDecodes=[];window.holdDecodes=false;
              window.previewURLs=new Set();window.shownURLs=[];
              const create=URL.createObjectURL,revoke=URL.revokeObjectURL;
              URL.createObjectURL=function(b){const u=create.call(this,b);window.previewURLs.add(u);return u;};
              URL.revokeObjectURL=function(u){window.previewURLs.delete(u);return revoke.call(this,u);};
              const decode=HTMLImageElement.prototype.decode;
              HTMLImageElement.prototype.decode=async function(){
                await decode.call(this);
                if(window.holdDecodes)await new Promise(resolve=>window.pendingDecodes.push({url:this.src,resolve}));
              };
              document.addEventListener('DOMContentLoaded',()=>{
                const image=document.getElementById('board-image');
                new MutationObserver(()=>{if(image.src)window.shownURLs.push(image.src);})
                  .observe(image,{attributes:true,attributeFilter:['src']});
              });
            """)
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(f"http://127.0.0.1:{server.server_port}")
            page.wait_for_function("window.calibrationPreviewState?.fresh")
            yield page, control
            assert not errors
            browser.close()
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=3)


@pytest.mark.parametrize("failure", ["corrupt", "error", "live"])
def test_preview_keeps_last_decoded_frame_and_marks_expiration(preview_page, failure):
    page, control = preview_page
    image = page.locator("#board-image")
    height = page.locator("#preview").bounding_box()["height"]
    control["live" if failure == "live" else "frame"] = "error" if failure == "live" else failure
    page.wait_for_function(
        "window.calibrationPreviewState?.hasImage && !window.calibrationPreviewState.fresh"
    )
    previous = image.get_attribute("src")
    page.wait_for_timeout(250)
    expect(image).to_be_visible()
    expect(image).to_have_attribute("src", previous)
    expect(page.locator("#preview-status")).to_contain_text("上次画面")
    expect(page.locator("#capture")).to_be_disabled()
    assert page.locator("#preview").bounding_box()["height"] == height
    assert page.evaluate("window.previewURLs.size") <= 2
    control.update(frame="good", live="good")
    page.wait_for_function("window.calibrationPreviewState.fresh")
    expect(page.locator("#preview-status")).to_be_hidden()
    expect(page.locator("#capture")).to_be_enabled()
    assert image.get_attribute("src") != previous


def test_full_session_failure_does_not_blank_live_video(preview_page):
    page, control = preview_page
    control["state"] = "error"
    page.wait_for_timeout(1300)
    expect(page.locator("#notice")).to_contain_text("会话信息暂时不可用")
    expect(page.locator("#board-image")).to_be_visible()
    assert page.evaluate("window.calibrationPreviewState.fresh")


def test_session_switch_discards_old_decode_and_clears_old_camera(preview_page):
    page, control = preview_page
    page.evaluate("window.holdDecodes=true")
    page.wait_for_function("window.pendingDecodes.length===1")
    pending = page.evaluate("window.pendingDecodes[0].url")
    control["session"] = "b"
    page.wait_for_function("window.calibrationPreviewState.session==='b'")
    expect(page.locator("#board-image")).to_be_hidden()
    page.evaluate(
        "window.holdDecodes=false;window.pendingDecodes.splice(0).forEach(p=>p.resolve())"
    )
    page.wait_for_function(
        "window.calibrationPreviewState.session==='b' && window.calibrationPreviewState.fresh"
    )
    expect(page.locator("#board-image")).to_be_visible()
    assert pending not in page.evaluate("window.shownURLs")
    assert page.evaluate("window.previewURLs.size") <= 2


def pixel(page):
    return page.locator("#board-image").evaluate("""image=>{
      const canvas=document.createElement('canvas'),ctx=canvas.getContext('2d');
      ctx.drawImage(image,0,0);return [...ctx.getImageData(0,0,1,1).data].slice(0,3);
    }""")


def test_camera_dropdown_switches_pixels_without_changing_session(preview_page):
    page, control = preview_page
    original = pixel(page)
    page.select_option("#camera", "camera_b")
    page.wait_for_function(
        "window.calibrationPreviewState.camera==='camera_b' && window.calibrationPreviewState.fresh"
    )
    expect(page.locator("#camera-status")).to_contain_text("camera_b")
    expect(page.locator("#capture")).to_be_disabled()
    expect(page.locator("#capture-status")).to_contain_text("与采集会话不同")
    expect(page.locator("#detection-image")).to_be_hidden()
    assert pixel(page) != original
    assert control["session"] == "a"
    # Full-state polling must not restore the session's camera over the user's choice.
    page.wait_for_timeout(1200)
    expect(page.locator("#camera")).to_have_value("camera_b")
    page.select_option("#camera", "camera")
    page.wait_for_function(
        "window.calibrationPreviewState.camera==='camera' && window.calibrationPreviewState.fresh"
    )
    assert pixel(page) == original
    expect(page.locator("#capture")).to_be_enabled()


def test_camera_switch_discards_late_decode_even_when_switching_back(preview_page):
    page, _ = preview_page
    page.evaluate("window.holdDecodes=true")
    page.wait_for_function("window.pendingDecodes.length===1")
    pending = page.evaluate("window.pendingDecodes[0].url")
    page.select_option("#camera", "camera_b")
    expect(page.locator("#board-image")).to_be_hidden()
    page.select_option("#camera", "camera")
    page.evaluate(
        "window.holdDecodes=false;window.pendingDecodes.splice(0).forEach(p=>p.resolve())"
    )
    page.wait_for_function("window.calibrationPreviewState.fresh")
    assert pending not in page.evaluate("window.shownURLs")


def test_preview_works_without_a_capture_session(preview_page):
    page, control = preview_page
    control["session"] = None
    page.reload()
    page.select_option("#camera", "camera_b")
    page.wait_for_function(
        "window.calibrationPreviewState.camera==='camera_b' && window.calibrationPreviewState.fresh"
    )
    assert page.evaluate("window.calibrationPreviewState.session") is None
    expect(page.locator("#capture")).to_be_disabled()

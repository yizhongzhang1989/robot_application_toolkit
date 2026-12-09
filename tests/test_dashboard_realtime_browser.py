"""Real browser gestures -> leased ROS servo -> ros2_control, both simulated arms."""

import math
import os
import time

import pytest
import test_ros2_cross_brand_ros
from test_ros2_cross_brand_browser import click
from test_ros2_cross_brand_ros import wait

robot = test_ros2_cross_brand_ros.robot
pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOT_TEST_STANDARD_CONTROL") != "1"
    or os.environ.get("ROBOT_TEST_BROWSER") != "1",
    reason="Explicit isolated DDS and Chromium integration required",
)


class StreamResponses:
    """A release may legitimately fence the one sample already in flight."""

    def __init__(self):
        self.samples = []
        self.releases = {}

    def observe(self, response):
        if "/api/stream/" in response.url:
            self.samples.append(response)
        elif response.url.endswith("/api/control/release") and response.status == 200:
            token = response.request.headers.get("x-control-token")
            self.releases[token] = response.request.timing["startTime"]

    def assert_accepted_or_fenced(self):
        assert self.samples and any(r.status == 200 for r in self.samples)
        fenced = set()
        for response in self.samples:
            if response.status == 200:
                continue
            token = response.request.headers.get("x-control-token")
            timing = response.request.timing
            released = self.releases.get(token)
            assert response.status == 409 and released is not None, (response.url, response.status)
            # Only a request started before the same token's successful release
            # and still in flight at release can be rejected here. All normal
            # running samples must succeed, and no new sample may follow release.
            assert timing["startTime"] <= released <= timing["startTime"] + timing["responseEnd"]
            assert token not in fenced  # The worker allows at most one in flight.
            fenced.add(token)


@pytest.fixture
def ui(robot, tmp_path):
    import httpx
    from playwright.sync_api import expect, sync_playwright

    t, client, port = robot
    with sync_playwright() as p:
        browser = p.chromium.launch(
            headless=True, args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        context = browser.new_context(viewport={"width": 1440, "height": 1200})
        context.tracing.start(screenshots=True, snapshots=True, sources=True)
        # Only capture the actual gizmo for projection/raycast diagnostics. Every
        # movement below is a real mouse/keyboard event; no command/state mocks.
        context.add_init_script("""document.addEventListener('DOMContentLoaded', () => import('/shared/TransformControls.js').then(({TransformControls}) => {
          const get = TransformControls.prototype.getHelper;
          TransformControls.prototype.getHelper = function() { window.testGizmo = this; return get.call(this); };
        }));""")
        page = context.new_page()
        page.set_default_timeout(7000)
        errors, requests, responses = [], [], StreamResponses()
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on(
            "request",
            lambda r: requests.append((time.monotonic(), r.url, r.post_data_json))
            if "/api/stream/" in r.url
            else None,
        )
        page.on("response", responses.observe)

        def ready():
            try:
                return httpx.get(f"http://127.0.0.1:{port}/api/info").status_code == 200
            except httpx.ConnectError:
                return False

        wait(ready)
        page.goto(f"http://127.0.0.1:{port}", wait_until="domcontentloaded")
        expect(page.locator("#connection-text")).to_have_text("实时连接")
        expect(page.locator("#realtime-panel")).to_be_visible()
        expect(page.locator("#viewer-loading")).to_be_hidden(timeout=12000)
        try:
            yield page, client, t, context, requests, responses
            assert not errors, errors
        finally:
            page.mouse.up()
            if not page.is_closed():
                page.screenshot(path=str(tmp_path / "realtime.png"), full_page=True)
            context.tracing.stop(path=str(tmp_path / "trace.zip"))
            browser.close()


def stopped(page, t):
    page.wait_for_function("!document.getElementById('realtime-mode').disabled")
    wait(lambda: not t.read()["command_ready"])


def slider_down(page, axis):
    element = page.locator(f"#realtime-joint-{axis}")
    element.evaluate("e => e.scrollIntoView({block: 'center'})")
    box = element.bounding_box()
    value, low, high = map(
        float, [element.input_value(), element.get_attribute("min"), element.get_attribute("max")]
    )
    # Native Chromium range thumb has a 16 px diameter.
    x = box["x"] + 8 + (box["width"] - 16) * (value - low) / (high - low)
    y = box["y"] + box["height"] / 2
    page.mouse.move(x, y)
    page.mouse.down()
    return x, y, (box["width"] - 16) / (high - low)


def test_all_joint_sliders_rates_and_release(ui):
    from playwright.sync_api import expect

    page, client, t, _, requests, responses = ui
    assert not client.state()["enabled"] and not client.state()["control_lease"]["active"]
    page.locator("#realtime-mode").select_option("joints")
    expect(page.locator("#realtime-joint-0")).to_be_disabled()
    assert not requests
    click(page, "#enable", "enable")
    # Actual joint count and limits come from each robot's info.
    for axis in range(len(client.state()["positions"])):
        before = client.state()["positions"]
        x, y, scale = slider_down(page, axis)
        page.mouse.move(x + 2 * scale, y, steps=6)
        page.wait_for_timeout(450)
        page.mouse.up()
        stopped(page, t)
        assert abs(client.state()["positions"][axis] - before[axis]) > 0.008, (
            axis,
            before,
            client.state()["positions"],
            page.locator("#realtime-status").inner_text(),
        )
        assert all(
            abs(q - p) < 0.012
            for i, (q, p) in enumerate(zip(client.state()["positions"], before))
            if i != axis
        )
    counts = []
    for rate in [15, 45]:
        page.locator("#realtime-rate").fill(str(rate))
        page.locator("#realtime-rate").press("Tab")
        x, y, scale = slider_down(page, 0)
        page.mouse.move(x + 0.7 * scale, y, steps=3)
        page.wait_for_timeout(300)
        mark = len(requests)
        started = time.monotonic()
        page.wait_for_timeout(1000)
        # A software-rendered frame can delay the browser's wait timer. Measure
        # real elapsed time, not the requested delay, when calculating Hz.
        counts.append((len(requests) - mark) / (time.monotonic() - started))
        page.mouse.up()
        stopped(page, t)
    assert 10 <= counts[0] <= 18, counts
    assert 28 <= counts[1] <= 50, counts
    assert counts[1] > counts[0] * 1.6
    after = len(requests)
    page.wait_for_timeout(350)
    assert len(requests) == after
    responses.assert_accepted_or_fenced()
    page.locator("#realtime-rate").fill("0")
    page.locator("#realtime-rate").press("Tab")
    expect(page.locator("#realtime-rate")).to_have_value("45")


# Find actual pickable handle pixels, independently of robot geometry and camera.
# This only reads Three.js geometry; it never invokes gizmo drag/command methods.
HANDLE = """async ({axis}) => {
 const THREE=await import('three'); const g=window.testGizmo;
 const box=g.domElement.getBoundingClientRect();g.getHelper().updateMatrixWorld(true);
 const ray=new THREE.Raycaster(), point=new THREE.Vector3();
 const pick=g._gizmo.picker[g.mode];
 const center=g.object.position.clone().project(g.camera);
 const cx=box.x+(center.x+1)*box.width/2,cy=box.y+(1-center.y)*box.height/2;
 function hit(x,y) {
   ray.setFromCamera(new THREE.Vector2((x-box.x)/box.width*2-1,1-(y-box.y)/box.height*2),g.camera);
   return ray.intersectObjects(pick.children,true).find(h=>h.object.visible)?.object.name;
 }
 let candidates=[];
 for(let x=Math.round(cx-95);x<cx+95;x+=4)for(let y=Math.round(cy-95);y<cy+95;y+=4) {
   if(x<box.x+25||x>box.right-25||y<box.y+55||y>box.bottom-60)continue;
   if([[0,0],[2,0],[-2,0],[0,2],[0,-2]].every(([dx,dy])=>hit(x+dx,y+dy)===axis))
     candidates.push({x,y,score:Math.hypot(x-cx,y-cy)});
 }
 candidates.sort((a,b)=>b.score-a.score);return candidates[0];
}"""


def test_tcp_three_translation_and_three_rotation_handles(ui):
    page, client, t, _, requests, responses = ui
    click(page, "#enable", "enable")
    for mode in ["translate", "rotate"]:
        page.locator("#realtime-mode").select_option(mode)
        for axis in ["X", "Y", "Z"]:
            page.locator("#robot-canvas").scroll_into_view_if_needed()
            page.wait_for_timeout(120)
            handle = page.evaluate(HANDLE, {"axis": axis})
            assert handle, (mode, axis)
            before = client.state()
            mark = len(requests)
            page.mouse.move(handle["x"], handle["y"])
            assert page.evaluate("window.testGizmo.axis") == axis, page.evaluate(
                "({axis:window.testGizmo.axis, enabled:window.testGizmo.enabled})"
            )
            page.mouse.down()
            page.mouse.move(handle["x"] + 2, handle["y"] - 2, steps=4)
            page.wait_for_timeout(450)
            page.mouse.up()
            stopped(page, t)
            packets = [body for _, url, body in requests[mark:] if url.endswith("/api/stream/tcp")]
            assert len(packets) >= 3, (
                mode,
                axis,
                packets,
                page.locator("#realtime-status").inner_text(),
            )
            last = packets[-1]["pose"]
            initial = before["tcp_pose"]
            if mode == "translate":
                delta = [a - b for a, b in zip(last["position"], initial["position"])]
                assert abs(delta["XYZ".index(axis)]) > 1e-4, (mode, axis, delta)
                assert max(abs(v) for i, v in enumerate(delta) if i != "XYZ".index(axis)) < 1e-5
            else:
                dot = abs(sum(a * b for a, b in zip(last["orientation"], initial["orientation"])))
                assert 2 * math.acos(min(1, dot)) > 1e-3, (mode, axis, dot)
                # q_target * inverse(q_initial) must rotate about the selected
                # base-frame axis, not merely change the orientation somehow.
                x, y, z, w = last["orientation"]
                bx, by, bz, bw = initial["orientation"]
                vector = [
                    -w * bx + x * bw - y * bz + z * by,
                    -w * by + x * bz + y * bw - z * bx,
                    -w * bz - x * by + y * bx + z * bw,
                ]
                assert abs(vector["XYZ".index(axis)]) > 1e-4, (mode, axis, vector)
                assert max(abs(v) for i, v in enumerate(vector) if i != "XYZ".index(axis)) < 1e-5
                assert max(abs(a - b) for a, b in zip(last["position"], initial["position"])) < 1e-5
            assert (
                max(abs(a - b) for a, b in zip(client.state()["positions"], before["positions"]))
                > 1e-4
            )
    responses.assert_accepted_or_fenced()


def test_external_stop_and_disconnect_never_restart_drag(ui):
    page, client, t, context, requests, _ = ui
    click(page, "#enable", "enable")
    page.locator("#realtime-mode").select_option("joints")
    x, y, scale = slider_down(page, 0)
    page.mouse.move(x + scale, y, steps=3)
    page.wait_for_timeout(250)
    # External tokenless stop revokes the browser's lease.
    client.stop()
    page.wait_for_timeout(300)
    stopped(page, t)
    mark = len(requests)
    page.mouse.move(x + 2 * scale, y)
    page.wait_for_timeout(350)
    assert len(requests) == mark
    assert not client.state()["control_lease"]["active"]
    page.mouse.up()
    x, y, scale = slider_down(page, 0)
    page.mouse.move(x + scale, y, steps=3)
    page.wait_for_timeout(250)
    context.set_offline(True)
    page.wait_for_timeout(1000)
    wait(lambda: not t.read()["command_ready"])
    context.set_offline(False)
    page.wait_for_timeout(2000)
    mark = len(requests)
    page.mouse.move(x + 2 * scale, y)
    page.wait_for_timeout(300)
    assert len(requests) == mark
    assert not t.read()["command_ready"]
    page.mouse.up()


def test_frozen_page_and_keyboard_escape_finish_gesture(ui):
    page, client, t, _, requests, _ = ui
    click(page, "#enable", "enable")
    page.locator("#realtime-mode").select_option("joints")
    x, y, scale = slider_down(page, 0)
    page.mouse.move(x + scale, y, steps=3)
    page.wait_for_timeout(250)
    wait(lambda: client.state()["mode"] == "servo_joints")
    # The worker must stop even while the main page cannot process events.
    page.evaluate("() => { const end=performance.now()+800; while(performance.now()<end) {} }")
    stopped(page, t)
    assert not client.state()["control_lease"]["active"]
    mark = len(requests)
    page.mouse.move(x + 2 * scale, y)
    page.wait_for_timeout(250)
    assert len(requests) == mark
    page.mouse.up()
    slider = page.locator("#realtime-joint-0")
    slider.focus()
    page.keyboard.down("ArrowRight")
    page.wait_for_timeout(300)
    wait(lambda: client.state()["mode"] == "servo_joints")
    page.keyboard.press("Escape")
    stopped(page, t)
    mark = len(requests)
    # Another keydown without keyup is OS autorepeat, not a new command.
    page.keyboard.down("ArrowRight")
    page.wait_for_timeout(300)
    assert len(requests) == mark
    assert not t.read()["command_ready"]
    page.keyboard.up("ArrowRight")
    assert not client.state()["control_lease"]["active"]

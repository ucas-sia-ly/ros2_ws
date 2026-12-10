"""Run against ./start-console. Real-robot checks are strictly observational.

All enable, manual, session and navigation requests below use ?demo=1 only.
"""

import io
import json
from pathlib import Path
import zipfile
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
URL = "http://127.0.0.1:8766"


def main():
    screenshots = ROOT / "screenshots"
    screenshots.mkdir(exist_ok=True)
    with sync_playwright() as p:
        browser = p.chromium.launch(
            executable_path="/usr/bin/google-chrome",
            headless=True,
            args=["--no-sandbox"],
        )
        page = browser.new_page(viewport={"width": 1440, "height": 1120})

        def screenshot(name):
            page.evaluate("window.scrollTo(0,0)")
            while page.locator(".toast>button").count():
                page.locator(".toast>button").first.click()
            page.wait_for_timeout(100)
            page.screenshot(path=str(screenshots / name), full_page=True)

        errors, sent, last = [], [], {}
        page.on("pageerror", lambda e: errors.append(str(e)))

        def watch_socket(ws):
            ws.on("framesent", lambda text: sent.append(json.loads(text)))

            def received(text):
                row = json.loads(text)
                if row.get("type") == "state":
                    last.update(row["data"])

            ws.on("framereceived", received)

        page.on("websocket", watch_socket)

        def until(predicate, label, timeout=12000):
            import time

            deadline = time.monotonic() + timeout / 1000
            while not predicate():
                assert time.monotonic() < deadline, label
                page.wait_for_timeout(100)

        finished_job = [None]

        def finish_task():
            until(
                lambda: (
                    bool(last.get("job"))
                    and last["job"]["id"] != finished_job[0]
                    and not last["job"]["running"]
                ),
                "job did not finish",
            )
            assert not last["job"]["error"], last["job"]
            finished_job[0] = last["job"]["id"]
            if page.get_by_title("关闭任务抽屉").is_visible():
                page.get_by_title("关闭任务抽屉").click()

        page.goto(URL)
        until(
            lambda: bool(last.get("connection", {}).get("connected")),
            "real SSH not connected",
            20000,
        )
        assert not last.get("demo")
        assert last["meta"]["ros"] == "Foxy" and last["meta"]["slam"] == "Cartographer"
        assert last["meta"]["sensors"]["laser"]["xyz"][2] == 0.25
        screenshot("overview-real.png")
        page.get_by_role("button", name="地图管理", exact=True).click()
        page.wait_for_selector(".map-card")
        until(
            lambda: page.locator(".map-thumbnail img").evaluate_all(
                "(els)=>els.length>0&&els.every(e=>e.complete&&e.naturalWidth>0)"
            ),
            "map thumbnails",
        )
        assert page.locator(".map-card").count() >= 3
        screenshot("maps-real.png")
        response = page.request.get(URL + "/api/maps/study_room/download")
        assert response.ok
        files = zipfile.ZipFile(io.BytesIO(response.body())).namelist()
        assert "study_room.yaml" in files and "study_room.pgm" in files
        page.locator(".map-card").filter(has_text="study_room").get_by_role(
            "button", name="查看", exact=True
        ).click()
        page.wait_for_timeout(400)
        assert (
            page.locator('select[aria-label="显示地图"]').input_value() == "study_room"
        )
        for name in ["运行监视", "数据与任务", "工作台设置"]:
            page.get_by_role("button", name=name, exact=True).click()
            page.wait_for_timeout(250)
            assert not page.evaluate(
                "document.documentElement.scrollWidth > innerWidth"
            ), name
        allowed = {"heartbeat", "maps", "map", "layer", "logs", "recordings", "runs"}
        assert {row["method"] for row in sent} <= allowed, sent
        print(
            "PASS real SSH, map images, original map download, monitor/records/settings; no actuation RPC",
            flush=True,
        )
        sent.clear()
        last.clear()
        page.goto(URL + "/?demo=1")
        until(lambda: last.get("demo") is True, "demo state")
        finished_job[0] = (last.get("job") or {}).get("id")
        if last["sessions"]["nav"]["running"]:
            page.get_by_role("button", name="定位与导航", exact=True).click()
            page.get_by_role("button", name="结束导航会话", exact=True).click()
            finish_task()
            page.get_by_role("button", name="工作总览", exact=True).click()
        if not last["sessions"]["map"]["running"]:
            page.get_by_role(
                "button", name="开始 Cartographer 建图", exact=True
            ).click()
            finish_task()
        page.wait_for_timeout(450)
        screenshot("overview-demo.png")
        page.get_by_role("button", name="结束建图", exact=True).click()
        finish_task()
        page.get_by_role("button", name="定位与导航", exact=True).click()
        page.get_by_role("button", name="启动当前地图定位", exact=True).click()
        finish_task()
        assert last["sessions"]["nav"]["running"]

        def pick(x, y):
            canvas = page.locator(".map-canvas canvas")
            canvas.scroll_into_view_if_needed()
            box = canvas.bounding_box()
            cx, cy = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
            page.mouse.move(cx + x, cy + y)
            page.mouse.down()
            page.mouse.move(cx + x + 28, cy + y, steps=3)
            page.mouse.up()

        page.get_by_role("button", name="初始位置", exact=True).click()
        pick(-70, 20)
        page.get_by_role("button", name="设为初始位姿", exact=True).click()
        finish_task()
        page.get_by_role("button", name="目标", exact=True).click()
        pick(40, -30)
        page.get_by_role("button", name="仅规划", exact=True).click()
        finish_task()
        assert len(last["path"]) == 2 and not last["motion_enabled"]
        assert page.get_by_role("button", name="执行目标", exact=True).is_disabled()
        assert "启用运动" in page.locator(".execution-hint").inner_text()
        page.get_by_role("button", name="启用运动", exact=True).click()
        until(lambda: bool(last["control_owner"]), "demo enable")
        assert page.get_by_role("button", name="执行目标", exact=True).is_enabled()
        page.keyboard.down("w")
        page.wait_for_timeout(500)
        page.keyboard.up("w")
        page.wait_for_timeout(350)
        commands = [
            r["params"]["value"]
            for r in sent
            if r["method"] == "manual" and r["params"]["action"] == "command"
        ]
        assert commands and all(
            0 < v[0] <= 0.04 + 1e-9 and v[1:] == [0, 0] for v in commands
        ), commands
        page.keyboard.press("Space")
        until(
            lambda: not last["control_owner"] and not last["motion_enabled"],
            "space stop",
        )
        page.get_by_role("button", name="航点", exact=True).click()
        pick(70, -45)
        pick(95, 45)
        page.get_by_role("button", name="启用运动", exact=True).click()
        until(lambda: bool(last["control_owner"]), "route enable")
        assert page.locator(".waypoint-row").count() == 2
        page.get_by_role("button", name="执行航点任务", exact=True).click()
        finish_task()
        assert (
            last["job"]["kind"] == "route"
            and len(last["job"]["result"]["results"]) == 2
        )
        assert not last["control_owner"] and not last["motion_enabled"]
        screenshot("navigation-demo.png")
        page.get_by_title("切换明暗主题").click()
        page.wait_for_timeout(250)
        screenshot("navigation-dark.png")
        for name in ["工作总览", "地图管理", "运行监视", "数据与任务", "工作台设置"]:
            page.get_by_role("button", name=name, exact=True).click()
            page.wait_for_timeout(200)
            assert not page.evaluate(
                "document.documentElement.scrollWidth > innerWidth"
            ), name
        page.get_by_role("button", name="工作总览", exact=True).click()
        page.set_viewport_size({"width": 390, "height": 844})
        page.wait_for_timeout(350)
        assert not page.evaluate("document.documentElement.scrollWidth > innerWidth"), (
            "390px overflow"
        )
        screenshot("mobile-demo.png")
        assert not errors, errors
        print(
            "PASS demo pose/plan, held-key commands/release, space stop, 2-point route, light/dark, 390px; no browser errors",
            flush=True,
        )
        browser.close()


if __name__ == "__main__":
    main()

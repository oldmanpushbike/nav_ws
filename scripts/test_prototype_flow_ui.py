"""Browser-only contract simulation. Never POST to the real Workbench or ROS."""
from pathlib import Path
import ast
import json
import argparse
import tempfile
from playwright.sync_api import sync_playwright

root=Path(__file__).resolve().parents[1]
source=ast.parse((root/"scripts/workbench_server.py").read_text(encoding="utf-8"))
actions=set()
for node in ast.walk(source):
    if isinstance(node,ast.Compare) and isinstance(node.left,ast.Name) and node.left.id=="action":
        for comparator in node.comparators:
            if isinstance(comparator,ast.Constant) and isinstance(comparator.value,str):
                actions.add(comparator.value)
            if isinstance(comparator,(ast.Tuple,ast.List)):
                actions.update(x.value for x in comparator.elts if isinstance(x,ast.Constant))
output=Path(tempfile.mkdtemp(prefix="go2-prototype-qa-"))
parser=argparse.ArgumentParser()
parser.add_argument("--url",default="http://127.0.0.1:8765")
base=parser.parse_args().url.rstrip("/")

with sync_playwright() as p:
    browser=p.chromium.launch(headless=True)
    page=browser.new_page(viewport={"width":1440,"height":900})
    errors=[]
    page.on("pageerror",lambda e:errors.append(str(e)))
    page.add_init_script("window.trace=[];document.addEventListener('prototype:request',e=>window.trace.push(e.detail));")
    page.goto(base+"/?v=contract",wait_until="networkidle")
    def button_ready(text):
        page.wait_for_function("(text)=>document.querySelector('#navigate').textContent===text&&!document.querySelector('#navigate').disabled",arg=text)
    def mapping_ready(text):
        page.wait_for_function("(text)=>document.querySelector('#mapping-action').textContent===text&&!document.querySelector('#mapping-action').disabled",arg=text)
    def prepare():
        page.locator("#navigate").click()
        page.locator("#alignment-dialog").wait_for(state="visible")
        assert page.locator("#alignment-start").is_disabled()
        assert not page.locator("#route-layer").is_visible()
        page.locator("#alignment-confirm").check()
        page.locator("#alignment-start").click()
        button_ready("开始导航")
    assert page.locator("#navigate").inner_text()=="准备定位"
    assert page.locator("#location-status").inner_text()=="尚未定位"
    assert not page.locator("#route-layer").is_visible()
    layout=[]
    for width,height in [(1440,900),(1024,768),(768,1024),(390,844),(320,844)]:
        page.set_viewport_size({"width":width,"height":height})
        page.screenshot(path=str(output/f"layout-{width}.png"),full_page=True)
        metrics=page.evaluate("""()=>({
          width:innerWidth,scroll:document.documentElement.scrollWidth,
          duplicates:[...document.querySelectorAll('[id]')].map(x=>x.id).filter((id,i,a)=>a.indexOf(id)!==i),
          unnamed:[...document.querySelectorAll('button')].filter(b=>!b.textContent.trim()&&!b.getAttribute('aria-label')).map(b=>b.id)
        })""")
        assert metrics["scroll"]<=width and not metrics["duplicates"] and not metrics["unnamed"],metrics
        layout.append(metrics)
    page.set_viewport_size({"width":1440,"height":900})
    prepare()
    trace=page.evaluate("window.trace")
    assert [x["action"] for x in trace if "action" in x]==["localize","start_nav","nav_goal"],trace
    assert trace[0]["localization_backend"]=="open3d"
    assert next(x for x in trace if x.get("action")=="start_nav")["controller_mode"]=="unified"
    goal=next(x for x in trace if x.get("action")=="nav_goal")
    assert all(k in goal for k in ("x","y","z","yaw"))
    assert abs(goal["x"])<20 and abs(goal["y"])<20,goal
    page.screenshot(path=str(output/"ready.png"),full_page=True)
    page.locator("#navigate").click()
    assert page.locator("#confirm-dialog").is_visible()
    assert not any(x.get("action")=="nav_execute" for x in page.evaluate("window.trace"))
    page.locator("#confirm-start").click()
    button_ready("停止导航")
    before=page.locator("#robot-marker").get_attribute("transform")
    page.wait_for_timeout(300)
    assert before!=page.locator("#robot-marker").get_attribute("transform")
    page.locator("#navigate").click()
    button_ready("规划路径")
    assert not page.locator("#route-layer").is_visible()
    assert page.evaluate("window.trace.at(-1).action")=="nav_stop"
    page.locator("#navigate").click()
    button_ready("开始导航")
    page.locator("#settings-button").click()
    assert page.locator("#start-pose").is_disabled()
    assert page.locator("#avoidance").is_disabled()
    assert not page.locator("#avoidance").is_checked()
    page.locator("[data-close=settings-dialog]").click()
    page.locator("#emergency").click()
    assert page.locator("#stop-overlay").is_visible()
    page.locator("#release-stop").click()
    button_ready("规划路径")
    page.locator("#end-navigation").click()
    button_ready("准备定位")
    page.locator("#settings-button").click()
    page.locator("#localization-backend").select_option("python")
    assert page.locator("#start-pose").is_enabled()
    page.locator("#start-pose").select_option("desk")
    page.locator("[data-close=settings-dialog]").click()
    prepare()
    assert any(x.get("action")=="initialpose" for x in page.evaluate("window.trace"))
    page.locator("[data-scene=map]").click()
    assert page.evaluate("window.trace.at(-1).action")=="stop_localization"
    page.locator("#mapping-action").click()
    mapping_ready("结束建图")
    page.locator("[data-scene=nav]").click()
    assert page.locator("[data-panel=map]").is_visible()
    page.locator("#emergency").click()
    page.locator("#release-stop").click()
    mapping_ready("结束建图")
    page.locator("#mapping-action").click()
    mapping_ready("保留地图")
    assert not page.locator("#name-dialog").is_visible()
    page.locator("#discard-map").click()
    mapping_ready("开始建图")
    for text in ("结束建图","保留地图","处理点云","识别地面"):
        page.locator("#mapping-action").click()
        mapping_ready(text)
    page.locator("#mapping-action").click()
    page.locator("#ground-choice").wait_for(state="visible")
    assert page.locator("#mapping-action").is_disabled()
    page.locator("#ground-confirm").check()
    mapping_ready("确认地面并找平")
    page.locator("#mapping-action").click()
    mapping_ready("生成导航地图")
    page.locator("#mapping-action").click()
    mapping_ready("新建另一张地图")
    trace=page.evaluate("window.trace")
    process=next(x for x in trace if x.get("action")=="process")
    level=next(x for x in trace if x.get("action")=="level")
    package=next(x for x in trace if x.get("action")=="package")
    assert process["file"].startswith("fastlio_") and "voxel" in process
    assert level["file"].startswith("prepared_") and level["candidate"]==0
    assert package["file"].startswith("leveled_") and .1<=package["resolution"]<=.5 and .2<=package["radius"]<=1.5
    for request in trace:
        if request.get("method")=="POST":
            assert request["action"] in actions,request
    page.locator("[data-scene=nav]").click()
    button_ready("准备定位")
    page.goto(base+"/?demo_fault=nav_goal",wait_until="networkidle")
    page.locator("#navigate").click()
    page.locator("#alignment-dialog").wait_for(state="visible")
    page.locator("#alignment-confirm").check()
    page.locator("#alignment-start").click()
    button_ready("规划路径")
    assert not page.locator("#route-layer").is_visible()
    assert not any(x.get("action")=="nav_execute" for x in page.evaluate("window.trace"))
    assert not errors,errors
    browser.close()
    print(json.dumps({"layouts":layout,"api_actions_verified_against_source":sorted(actions),"trace_actions":[x.get("action",x.get("path")) for x in trace],"page_errors":errors,"result":"browser contract simulation passed; no backend/ROS execution"},ensure_ascii=False,indent=2))

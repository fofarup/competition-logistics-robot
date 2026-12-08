"""无需 Flask 的任务状态网页。

网页只读取内存状态，不参与实时控制；即使浏览器未连接，机器人状态机也
照常运行。所有计数都在对应动作收到完成回执后更新。
"""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import html
import threading
import time

import config.settings as C


class TaskStatus:
    """状态机与网页之间的线程安全数据模型。"""

    def __init__(self):
        self._lock = threading.RLock()
        self.task = None
        self.phase = "等待一键启动"
        self.completed = False
        self.error = ""
        self._correct_grabs = set()
        self._correct_placements = set()
        self.events = deque(maxlen=30)
        self._event("系统启动，等待任务码")

    def _event(self, message):
        self.events.appendleft((time.strftime("%H:%M:%S"), str(message)))

    def set_task(self, task):
        with self._lock:
            self.task = task
            source = "默认任务" if task.fallback else "二维码"
            self._event(f"{source}: {task.code}")

    def set_phase(self, phase):
        with self._lock:
            self.phase = str(phase)
            self._event(self.phase)

    def record_grab(self, cycle_number, item_index, color_code):
        """只统计与任务码相符且已收到抓取完成回执的物料。"""
        key = (int(cycle_number), int(item_index))
        with self._lock:
            expected = self.task.batch(cycle_number).colors[item_index - 1]
            if color_code != expected:
                self._event(
                    f"抓取记录不符：第{cycle_number}批第{item_index}颗，"
                    f"期望{expected}，收到{color_code}"
                )
                return False
            self._correct_grabs.add(key)
            self._event(
                f"正确抓取：第{cycle_number}批第{item_index}颗"
                f"（{C.TASK_COLOR_NAMES[color_code]}）"
            )
            return True

    def record_stack_placement(self, item_index, color_code, ring_number):
        """第二批暂存按第一批同色物料位置统计，不使用第四组粗加工位置。"""
        with self._lock:
            first = dict(zip(self.task.first.colors,self.task.first.ring_positions))
            if self.task.second.colors[item_index-1] != color_code or first.get(color_code) != ring_number:
                self._event("码垛颜色或第一层位置不符")
                return False
            self._correct_placements.add((2,item_index))
            self._event(f"正确同色码垛：第2批第{item_index}颗 -> 圆环{ring_number}")
            return True

    def record_placement(self, cycle_number, item_index, color_code, ring_number):
        """只统计最终精加工区中与任务码相符的放置。"""
        key = (int(cycle_number), int(item_index))
        with self._lock:
            batch = self.task.batch(cycle_number)
            expected_color = batch.colors[item_index - 1]
            expected_ring = batch.ring_positions[item_index - 1]
            if color_code != expected_color or ring_number != expected_ring:
                self._event(
                    f"放置记录不符：第{cycle_number}批第{item_index}颗，"
                    f"期望颜色{expected_color}/圆环{expected_ring}"
                )
                return False
            self._correct_placements.add(key)
            self._event(
                f"正确放置：第{cycle_number}批第{item_index}颗 -> "
                f"圆环{ring_number}"
            )
            return True

    def mark_complete(self):
        with self._lock:
            self.completed = True
            self.phase = "已返回启停区，全部流程完成"
            self._event(self.phase)

    def mark_failed(self, message):
        with self._lock:
            self.error = str(message)
            self.phase = "状态机已停止"
            self._event(f"失败：{message}")

    def snapshot(self):
        with self._lock:
            return {
                "task": self.task,
                "phase": self.phase,
                "completed": self.completed,
                "error": self.error,
                "correct_grabs": len(self._correct_grabs),
                "correct_placements": len(self._correct_placements),
                "events": tuple(self.events),
            }


def render_page(status):
    """比赛显示屏页面：启动空白 → 扫码后黑字任务码 → 完赛黑字数量两行。

    比赛规则要求屏幕在取得任务码前保持空白；扫码后仅用黑字展示四组任务
    数字并持续到比赛结束；全部完成并回到启停区后才切换为正确抓取/放置
    数量两行。中途异常不切换页面。浏览器依靠每秒刷新自动切换状态；
    运行细节与计数明细见 /debug 调试页。
    """
    data = status.snapshot()
    if data["completed"]:
        return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="1"><title>搬运机器人</title>
<style>
html,body{{margin:0;width:100%;height:100%;overflow:hidden;background:#fff}}
body{{color:#000;font-family:sans-serif}}
main{{width:100vw;height:100vh;display:grid;grid-template-rows:50% 50%}}
.fill-row{{min-width:0;min-height:0;display:flex;align-items:center;justify-content:center;overflow:hidden}}
.fill-text{{margin:0;font-size:100px;line-height:1;font-weight:700;white-space:nowrap;transform-origin:center;visibility:hidden}}
</style></head><body><main>
<section class="fill-row"><p class="fill-text">正确抓取数量：{data['correct_grabs']}个</p></section>
<section class="fill-row"><p class="fill-text">正确放置数量：{data['correct_placements']}个</p></section>
</main><script>
function fitText(el){{
 el.style.transform='none';
 const text=el.getBoundingClientRect();
 const row=el.parentElement.getBoundingClientRect();
 if(text.width>0 && text.height>0){{
  const sx=Math.max(0.01,(row.width-2)/text.width);
  const sy=Math.max(0.01,(row.height-2)/text.height);
  el.style.transform=`scale(${{sx}},${{sy}})`;
 }}
 el.style.visibility='visible';
}}
function fitAll(){{document.querySelectorAll('.fill-text').forEach(fitText)}}
if(document.fonts&&document.fonts.ready){{document.fonts.ready.then(fitAll)}}else{{fitAll()}}
window.addEventListener('resize',fitAll);
</script></body></html>"""
    if data["task"] is None:
        return """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="1"><title>搬运机器人</title>
<style>body{margin:0;background:#fff}</style></head><body></body></html>"""
    first_line = "+".join(
        html.escape(group) for group in data["task"].groups[:2]
    )
    second_line = "+".join(
        html.escape(group) for group in data["task"].groups[2:]
    )
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="1"><title>搬运机器人任务码</title>
<style>
html,body{{margin:0;width:100%;height:100%;overflow:hidden;background:#fff}}
body{{color:#000;font-family:sans-serif}}
main{{width:100vw;height:100vh;display:grid;grid-template-rows:50% 50%;overflow:hidden}}
.task-row{{min-width:0;min-height:0;display:flex;align-items:center;justify-content:center;overflow:hidden}}
.task-line{{margin:0;font:700 100px/1 monospace;color:#000;white-space:nowrap;transform-origin:center;visibility:hidden}}
</style></head><body><main>
<section class="task-row"><p class="task-line">{first_line}</p></section>
<section class="task-row"><p class="task-line">{second_line}</p></section>
</main>
<script>
function fitText(el){{
 el.style.transform='none';
 const text=el.getBoundingClientRect();
 const page=document.documentElement.getBoundingClientRect();
 if(text.width>0 && text.height>0){{
  const sx=Math.max(0.01,(page.width-8)/text.width);
  const sy=Math.max(0.01,(page.height*0.4)/text.height);
  el.style.transform=`scale(${{sx}},${{sy}})`;
 }}
 el.style.visibility='visible';
}}
function fitAll(){{document.querySelectorAll('.task-line').forEach(fitText)}}
if(document.fonts&&document.fonts.ready){{document.fonts.ready.then(fitAll)}}else{{fitAll()}}
window.addEventListener('resize',fitAll);
</script></body></html>"""


def render_debug_page(status):
    """调试页 /debug：完整任务码、阶段、计数与动作记录。"""
    data = status.snapshot()
    task = data["task"]
    if task is None:
        code = "等待扫码"
        group_rows = "<tr><td colspan='4'>尚未取得任务码</td></tr>"
        source = "-"
    else:
        code = html.escape(task.code)
        source = "20秒超时默认值" if task.fallback else "侧边相机二维码"
        labels = ("第一批颜色", "第一批位置", "第二批颜色", "第二批位置")
        group_rows = "".join(
            f"<tr><th>{html.escape(label)}</th><td>{html.escape(group)}</td></tr>"
            for label, group in zip(labels, task.groups)
        )
    event_rows = "".join(
        f"<li><time>{html.escape(clock)}</time>{html.escape(message)}</li>"
        for clock, message in data["events"]
    )
    error = (
        f"<div class='error'>{html.escape(data['error'])}</div>"
        if data["error"] else ""
    )
    done_class = " done" if data["completed"] else ""

    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="1"><title>搬运机器人任务状态</title>
<style>
body{{margin:0;background:#0b1220;color:#e8eef9;font-family:sans-serif}}
main{{max-width:900px;margin:auto;padding:20px}}h1{{margin:0 0 12px}}
.card{{background:#162033;border:1px solid #2c3b55;border-radius:14px;padding:20px;margin:14px 0}}
.code{{font:700 30px monospace;color:#66d9ef;word-break:break-all}}
.phase{{font-size:22px;color:#ffd166}}.done{{color:#71e397}}
.counts{{display:grid;grid-template-columns:1fr 1fr;gap:14px}}
.count strong{{display:block;font-size:42px;color:#71e397}}
.summary{{display:grid;grid-template-columns:1.2fr 1fr;gap:14px}}
.summary .card{{margin:0 0 10px}}
table{{width:100%;border-collapse:collapse}}th,td{{text-align:left;padding:9px;border-bottom:1px solid #2c3b55}}
time{{display:inline-block;width:75px;color:#8291aa}}li{{list-style:none;padding:5px 0}}
ul{{padding:0;margin:0}}.error{{background:#742a2a;padding:12px;border-radius:8px;color:#fff}}
small{{color:#9cabc1}}
@media(max-height:600px){{
 body{{overflow:hidden}}main{{height:100vh;box-sizing:border-box;padding:8px 12px}}
 h1{{font-size:22px;margin-bottom:6px}}.summary{{gap:8px}}
 .card{{padding:8px;border-radius:8px}}.summary .card{{margin:0 0 6px}}
 .code{{font-size:23px}}.phase{{font-size:17px}}th,td{{padding:5px}}
 .counts{{gap:6px}}.count strong{{font-size:30px}}.events{{display:none}}
}}
@media(max-width:600px){{.summary{{grid-template-columns:1fr}}.counts{{grid-template-columns:1fr 1fr}}}}
</style></head><body><main>
<h1>智能搬运机器人</h1>{error}
<section class="summary"><div>
 <section class="card"><small>任务码（{html.escape(source)}）</small><div class="code">{code}</div>
 <table>{group_rows}</table></section>
</div><div>
 <section class="card"><small>当前阶段</small><div class="phase{done_class}">{html.escape(data['phase'])}</div></section>
 <section class="counts">
  <div class="card count"><small>正确抓取数量</small><strong>{data['correct_grabs']} / 6</strong></div>
  <div class="card count"><small>正确放置数量</small><strong>{data['correct_placements']} / 6</strong></div>
 </section>
</div></section>
<section class="card events"><small>动作记录</small><ul>{event_rows}</ul></section>
</main></body></html>"""


class DashboardServer:
    def __init__(
        self, status, host=None, port=None, camera=None, camera_label="下置相机"
    ):
        self.status = status
        self.host = host or C.WEB_HOST
        self.port = C.WEB_PORT if port is None else int(port)
        # 下置相机稍晚于网页服务打开，因此允许 main.py 在相机成功打开后
        # 再注入。网页只读取缓存帧，不会消费或阻塞视觉纠偏使用的新帧。
        self._camera_lock = threading.Lock()
        self.camera = camera
        self.camera_label = str(camera_label)
        self.httpd = None
        self.thread = None

    def set_camera(self, camera, label="下置相机"):
        """原子切换预览源；不打开、不关闭相机，只保存当前引用。"""
        with self._camera_lock:
            self.camera = camera
            self.camera_label = str(label)

    def current_camera(self):
        with self._camera_lock:
            return self.camera, self.camera_label

    @staticmethod
    def _camera_page():
        """独立实时画面页，不改变比赛任务码主页的既定布局。"""
        return """<!doctype html><html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>下置相机实时画面</title><style>
html,body{margin:0;width:100%;height:100%;background:#05070b;color:#fff;overflow:hidden}
body{font-family:sans-serif;display:flex;flex-direction:column}
h1{font-size:18px;font-weight:500;text-align:center;margin:6px 0}
img{min-height:0;flex:1;width:100%;object-fit:contain}
</style></head><body><h1 id="source">当前相机实时画面</h1>
<img id="view" alt="等待相机画面"><script>
const view=document.getElementById('view');
const source=document.getElementById('source');
function refresh(){
 fetch('/camera/source?t='+Date.now()).then(r=>r.text()).then(t=>source.textContent=t+'实时画面');
 view.src='/camera.jpg?t='+Date.now();
}
view.onload=()=>setTimeout(refresh,100);
view.onerror=()=>setTimeout(refresh,500);
refresh();
</script></body></html>"""

    def start(self):
        status = self.status
        server = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    body = render_page(status).encode("utf-8")
                    content_type = "text/html; charset=utf-8"
                elif path in ("/debug", "/debug.html"):
                    body = render_debug_page(status).encode("utf-8")
                    content_type = "text/html; charset=utf-8"
                elif path in ("/camera", "/camera.html"):
                    body = server._camera_page().encode("utf-8")
                    content_type = "text/html; charset=utf-8"
                elif path == "/camera/source":
                    _camera, label = server.current_camera()
                    body = label.encode("utf-8")
                    content_type = "text/plain; charset=utf-8"
                elif path == "/camera.jpg":
                    camera, _label = server.current_camera()
                    frame = (
                        camera.read_latest(timeout=0.25)
                        if camera is not None else None
                    )
                    if frame is None:
                        self.send_error(503, "camera frame not ready")
                        return
                    import cv2
                    import time
                    preview = getattr(camera, "detection_preview", None)
                    ring_preview = getattr(camera, "ring_preview", None)
                    if ring_preview is not None and time.monotonic()-ring_preview[0] <= 2.0:
                        preview = (time.monotonic(), ring_preview[1])
                    if preview is not None and time.monotonic()-preview[0] <= 0.5:
                        frame = preview[1]
                    else:
                        frame = frame.copy()
                        cv2.putText(frame, "LIVE - no recent material inference", (16,30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255), 2)

                    ok, encoded = cv2.imencode(
                        ".jpg",
                        frame,
                        [cv2.IMWRITE_JPEG_QUALITY, C.CAMERA_PREVIEW_JPEG_QUALITY],
                    )
                    if not ok:
                        self.send_error(503, "camera encode failed")
                        return
                    body = encoded.tobytes()
                    content_type = "image/jpeg"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, _format, *_args):
                return

        self.httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        # port=0 用于测试时由操作系统分配空闲端口。
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(
            target=self.httpd.serve_forever,
            name="task-dashboard",
            daemon=True,
        )
        self.thread.start()
        return self

    @property
    def url(self):
        return f"http://{C.WEB_DISPLAY_HOST}:{self.port}/"

    @property
    def camera_url(self):
        return f"http://{C.WEB_DISPLAY_HOST}:{self.port}/camera"

    def close(self):
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None
        if self.thread is not None:
            self.thread.join(timeout=1.0)
            self.thread = None

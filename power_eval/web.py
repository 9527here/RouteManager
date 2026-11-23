"""本机中文工作台。Web 线程只管理作业文件，所有 PhysX 操作在子进程主线程。"""
import datetime as dt
import json
import os
import re
import subprocess
import threading
import urllib.error
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from .protocol import LANGUAGE, ROOT, SEEDS, TASKS, atomic_json
from .report import POLICIES, compare, read_json

RUNS = ROOT/"outputs/power_eval"
PRODUCT = "RouteManager.PowerEval"
PACKAGE_DIR = Path(__file__).parent
UI_FILES = {
    "/": ("workbench.html", "text/html; charset=utf-8"),
    "/d3": ("ui/d3.html","text/html; charset=utf-8"),
    "/ui/d3.js": ("ui/d3.js","text/javascript; charset=utf-8"),
    "/ui/d3.css": ("ui/d3.css","text/css; charset=utf-8"),
    "/ui/console.css": ("ui/console.css", "text/css; charset=utf-8"),
    "/ui/workbench.js": ("ui/workbench.js", "text/javascript; charset=utf-8"),
    "/ui/mark.png": ("ui/mark.png", "image/png"),
    "/ui/fonts/geist-latin.woff2": ("ui/fonts/geist-latin.woff2", "font/woff2"),
    "/ui/fonts/ibm-plex-mono-latin.woff2": ("ui/fonts/ibm-plex-mono-latin.woff2", "font/woff2"),
}


def run_directory(name, *, allow_request=False):
    if not isinstance(name, str) or not name or Path(name).name != name or name in (".",".."):
        raise ValueError("无效的批次名称")
    path = (RUNS/name).resolve()
    if path.parent != RUNS.resolve() or not ((path/"manifest.json").is_file() or
            (allow_request and (path/"web_request.json").is_file())):
        raise ValueError("找不到该评测批次")
    return path


def review_asset(path):
    """只公开已提交回合的复核页和清单明确列出的录像。"""
    parts = path.strip("/").split("/")
    if len(parts)==4 and parts[2]=="reviews" and parts[-1].endswith(".html"):
        episode = parts[-1][:-5]
        video = False
    elif len(parts)==6 and parts[2:4]==["dataset","videos"]:
        episode = parts[4]
        video = True
    else:
        raise ValueError("无效的轨迹资源路径")
    if not re.fullmatch(r"[A-Za-z0-9_-]+",episode):
        raise ValueError("无效回合标识")
    batch = run_directory(parts[1])
    index = batch/"dataset/manifests/episodes.jsonl"
    with index.open(encoding="utf-8") as stream:
        row = next((r for line in stream if (r:=json.loads(line))["episode_id"]==episode),None)
    if row is None or (video and "/".join(parts[3:]) not in {v["uri"] for v in row["video_assets"]}):
        raise ValueError("该回合或视频尚未封存")
    target = batch.joinpath(*parts[2:]).resolve(strict=True)
    if not target.is_relative_to(batch):
        raise ValueError("复核资源超出批次目录")
    return target,"video/mp4" if video else "text/html; charset=utf-8"


def arguments(data):
    def selected(key, valid):
        values = data[key]
        if not isinstance(values,list) or not values or any(v not in valid for v in values) or len(set(values)) != len(values):
            raise ValueError(f"无效的 {key} 选项")
        return values
    cmd = ["--tasks", *selected("tasks", TASKS), "--language", *selected("language", LANGUAGE)]
    seeds = data.get("seeds") or list(SEEDS)
    if not isinstance(seeds,list) or len(set(seeds)) != len(seeds) or any(type(s) is not int or not 0<=s<2**32 for s in seeds):
        raise ValueError("测试种子应为不重复的非负整数")
    cmd += ["--seeds", *map(str,seeds)]
    for key, allowed in {"policy":("reference","hold","wrong","http","lerobot"),"background":("fixed","photos","3d"),
            "initial":("nominal","perturbed"),"disturbance":("none","joint_offset"),"action-mode":("joint","ee")}.items():
        value = data.get(key, allowed[0])
        if value not in allowed:
            raise ValueError(f"无效的 {key}")
        cmd += ["--"+key,value]
    for key, default in (("repeats",2),("horizon",180)):
        value = data.get(key, default)
        if type(value) is not int or value < 1:
            raise ValueError("回合长度与重复数必须是正整数")
        cmd += ["--"+key,str(value)]
    for key in ("photos","factory-plan","endpoint","model-id","checkpoint","training","robot-usd"):
        value = data.get(key)
        if value:
            if not isinstance(value,str) or value.startswith("-"):
                raise ValueError(f"无效的 {key}")
            cmd += ["--"+key,value]
    if data.get("rgb") is True:
        cmd.append("--rgb")
    return cmd


class Jobs:
    def __init__(self):
        self.lock = threading.Lock()
        self.process = self.active = None

    def start(self, data, resume=None):
        if data.get("suite")=="d3":
            from .d3 import web_arguments
            args = ["d3", *web_arguments(data)]
        else:
            args = ["run", *arguments(data)]
        with self.lock:
            waiting = data.get("suite")=="d3" and data.get("wait_release") is True
            for request in RUNS.glob("*/web_request.json"):
                if not web_worker(request):
                    continue
                if job_status(request.parent)["state"]=="waiting_asset":
                    if waiting:
                        raise ValueError("已有一批 D3 采集在等待交付")
                elif not waiting:
                    raise ValueError("已有工作台评测进程，可查看该批次进度")
            if resume:
                folder = run_directory(resume,allow_request=waiting)
                if job_status(folder)["state"] not in ("interrupted","error"):
                    raise ValueError("该批次当前不能续跑")
                name = resume
                args.append("--resume")
            else:
                prefix = "d3_" if data.get("suite")=="d3" else "run_"
                name = prefix + dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                folder = RUNS/name
                folder.mkdir(parents=True)
                atomic_json(folder/"web_request.json",data)
            with (folder/"launcher.log").open("a") as log:
                self.process = subprocess.Popen([str(ROOT/"scripts/run_power_eval.sh"), *args,
                    "--output", str(folder)], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            atomic_json(folder/"web_request.json",{**data,"worker_pid":self.process.pid})
            self.active = name
        return {"name": name}

    def listing(self):
        with self.lock:
            proc, active = self.process, self.active
            exitcode = proc.poll() if proc else None
        jobs = []
        if not RUNS.is_dir():
            return jobs
        for p in RUNS.iterdir():
            if not p.is_dir() or not ((p/"manifest.json").is_file() or (p/"web_request.json").is_file()):
                continue
            state = job_status(p)
            if p.name == active and exitcode is not None and state["state"] in ("preparing","running"):
                state = {**state, "state":"error", "error":tail(p/"launcher.log")}
            m = read_json(p/"manifest.json") if (p/"manifest.json").is_file() else {}
            if m.get("protocol") and not m["protocol"].startswith(("routemanager.power_button/","routemanager.d3_knob/")):
                continue
            request_file = p/"web_request.json"
            request = read_json(request_file) if request_file.is_file() else {}
            policy = m.get("policy_id",request.get("policy",""))
            worker = web_worker(p/"web_request.json")
            background = m.get("eval_background")
            background_mode = background.get("mode") if isinstance(background, dict) else None
            d3 = {}
            if m.get("protocol") == "routemanager.d3_knob/v1" or request.get("suite") == "d3":
                d3 = {
                    "mode": m.get("mode", request.get("mode")),
                    "frames": {stage: [view for view in ("chest", "wrist")
                                       if (p/f"{stage}_{view}.png").is_file()] for stage in ("initial", "final")},
                    "has_replays": (p/"dataset/manifests/episodes.jsonl").is_file()
                                   and any((p/"reviews").glob("*.html")),
                }
            jobs.append({"name":p.name, "protocol":m.get("protocol"), "policy":POLICIES.get(policy,policy), "report":(p/"report.html").is_file(),
                         "background_mode":background_mode,
                         "camera_views":[k for k in ("front","chest","wrist") if (p/f"initial_{k}.png").is_file()],
                         "can_stop":bool(worker) and state["state"] in ("preparing","running","waiting_asset"),
                         "can_resume":not worker and (proc is None or exitcode is not None or (request.get("wait_release") is True))
                                      and (bool(m) or request.get("wait_release") is True)
                                      and (p/"web_request.json").is_file() and state["state"] in ("interrupted","error"),
                         "planned":m.get("planned",0), **d3, **state})
        return sorted(jobs, key=lambda row: (row.get("updated",""),row["name"]), reverse=True)


def tail(path):
    if not path.is_file():
        return ""
    with path.open("rb") as f:
        f.seek(max(0,os.fstat(f.fileno()).st_size-2400))
        return f.read().decode(errors="replace")


def web_worker(request_file):
    if not request_file.is_file():
        return None
    pid = read_json(request_file).get("worker_pid")
    if type(pid) is int:
        try:
            args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            outputs = {os.fsencode(request_file.parent),os.fsencode(request_file.parent.resolve())}
            if (b"run" in args or b"d3" in args) and outputs.intersection(args):
                return pid
        except OSError:
            pass
    return None


def job_status(folder):
    status = folder/"status.json"
    worker = web_worker(folder/"web_request.json")
    if not status.is_file():
        return {"state":"preparing"} if worker else {"state":"error","error":tail(folder/"launcher.log")}
    state = read_json(status)
    if worker and state.get("pid") != worker:
        return {**state,"state":"preparing"}
    if state["state"] in ("preparing","running","waiting_asset") and state.get("pid") and not Path(f'/proc/{state["pid"]}').exists():
        return {**state,"state":"interrupted","error":"进程已退出，已保存的回合可用于续跑"}
    return state


def serve(port=18768, open_browser=False):
    if not 1 <= port <= 65535:
        raise ValueError("无效的端口")
    base = f"http://127.0.0.1:{port}"
    jobs = Jobs()
    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, code, mime, raw):
            self.send_response(code)
            self.send_header("Content-Type",mime)
            self.send_header("Content-Length",str(len(raw)))
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            self.wfile.write(raw)

        def respond(self, data, code=200):
            self.send_bytes(code,"application/json; charset=utf-8",json.dumps(data,ensure_ascii=False,allow_nan=False).encode())

        def serve_media(self, file, mime):
            with file.open("rb") as stream:
                size = os.fstat(stream.fileno()).st_size
                start,end = 0,size-1
                requested = self.headers.get("Range")
                if requested:
                    match = re.fullmatch(r"bytes=(\d*)-(\d*)",requested)
                    if not match or not any(match.groups()):
                        self.send_error(416)
                        return
                    a,b=match.groups()
                    start=int(a) if a else max(0,size-int(b))
                    end=min(end,int(b)) if a and b else end
                    if start>end:
                        self.send_response(416)
                        self.send_header("Content-Range",f"bytes */{size}")
                        self.end_headers()
                        return
                self.send_response(206 if requested else 200)
                self.send_header("Content-Type",mime)
                self.send_header("Accept-Ranges","bytes")
                self.send_header("Content-Length",str(end-start+1))
                if requested:
                    self.send_header("Content-Range",f"bytes {start}-{end}/{size}")
                self.end_headers()
                stream.seek(start)
                remaining=end-start+1
                while remaining:
                    chunk=stream.read(min(remaining,1<<16))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining-=len(chunk)

        def local(self):
            hosts = {f"127.0.0.1:{port}",f"localhost:{port}"}
            return self.headers.get("Host") in hosts and (not self.headers.get("Origin") or
                   self.headers["Origin"] in {"http://"+h for h in hosts})

        def do_GET(self):
            if not self.local():
                self.respond({"error":"本地请求地址无效"},403)
                return
            path = unquote(urlsplit(self.path).path)
            if path in UI_FILES:
                filename, mime = UI_FILES[path]
                self.send_bytes(200, mime, (PACKAGE_DIR/filename).read_bytes())
            elif path == "/api/jobs":
                self.respond({"product":PRODUCT,"jobs":jobs.listing()})
            elif path == "/api/d3":
                from .d3 import assets,default_package
                try:
                    package,_,state = assets(default_package())
                    self.respond({**state,"package":str(package)})
                except (OSError,KeyError,ValueError) as exc:
                    self.respond({"error":str(exc)},400)
            elif path.startswith("/runs/"):
                if path.count("/")>3:
                    try:
                        target,mime=review_asset(path)
                        self.serve_media(target,mime)
                    except (FileNotFoundError,ValueError,KeyError):
                        self.respond({"error":"未找到已封存的轨迹资源"},404)
                    return
                try:
                    _,_,name,file = path.split("/")
                    kinds = {"report.html":"text/html; charset=utf-8", "summary.json":"application/json",
                             "episode_results.jsonl":"application/x-ndjson; charset=utf-8",
                             "manifest.json":"application/json","initial_front.png":"image/png","initial_wrist.png":"image/png"}
                    kinds.update({name:"image/png" for name in ("initial_chest.png","final_chest.png","final_wrist.png")})
                    mime = kinds[file]
                    content = (run_directory(name)/file).read_bytes()
                except (OSError,KeyError,ValueError):
                    self.respond({"error":"未找到该文件"},404)
                else:
                    self.send_bytes(200,mime,content)
            else:
                self.respond({"error":"页面不存在"},404)

        def do_POST(self):
            if not self.local() or self.headers.get_content_type() != "application/json":
                self.respond({"error":"需要本地 JSON 请求"},403)
                return
            try:
                size = int(self.headers.get("Content-Length","0"))
                if not 0 < size <= 65536:
                    raise ValueError("无效的请求长度")
                data = json.loads(self.rfile.read(size))
                if self.path == "/api/start":
                    result = jobs.start(data)
                elif self.path == "/api/resume":
                    folder = run_directory(data["name"],allow_request=True)
                    result = jobs.start(read_json(folder/"web_request.json"),resume=folder.name)
                elif self.path == "/api/stop":
                    name = data["name"]
                    with jobs.lock:
                        if not isinstance(name,str) or name in ("",".","..") or Path(name).name != name:
                            raise ValueError("无效的批次名称")
                        if not web_worker(RUNS/name/"web_request.json"):
                            raise ValueError("该作业没有在此工作台运行")
                        (RUNS/name/"STOP").touch()
                    result = {"ok":True}
                elif self.path == "/api/compare":
                    result = compare(run_directory(data["left"]),run_directory(data["right"]),data["vary"])
                else:
                    self.respond({"error":"接口不存在"},404)
                    return
                self.respond(result)
            except (OSError, KeyError, TypeError, ValueError) as error:
                self.respond({"error":str(error)},400)

    try:
        server = ThreadingHTTPServer(("127.0.0.1",port), Handler)
    except OSError:
        with urllib.request.urlopen(base+"/api/jobs",timeout=2) as resp:
            if json.load(resp).get("product") != PRODUCT:
                raise RuntimeError("端口已被其他服务占用")
        if open_browser:
            webbrowser.open(base)
        print(base,flush=True)
        return
    print("电力操作评测工作台",base,flush=True)
    if open_browser:
        threading.Timer(.3,webbrowser.open,args=(base,)).start()
    try:
        server.serve_forever()
    finally:
        server.server_close()

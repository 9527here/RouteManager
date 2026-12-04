"""在后台准备明确选中的一个在线包。"""
import concurrent.futures
import json
import os
import subprocess
import sys
import threading

from .catalog import ROOT, STATE


class AcquisitionJobs:
    def __init__(self, server):
        self.server = server
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="asset-download")
        self.jobs = {}
        self.lock = threading.Lock()

    def start(self, asset):
        with self.lock:
            ident = asset["id"]
            existing = self.jobs.get(ident)
            if existing and not existing.done():
                return {"state": "downloading"}
            if any(not job.done() for job in self.jobs.values()):
                return {"state": "busy", "error": "另一项资产正在下载，稍后再试"}
            self.jobs[ident] = self.pool.submit(self.download, ident)
            return {"state": "downloading"}

    def status(self, ident):
        with self.lock:
            job = self.jobs.get(ident)
        if job and job.done():
            return job.result()
        return {"state": "downloading" if job else "missing"}

    def download(self, ident):
        env = dict(os.environ, ROUTE_MANAGER_ASSET_ROOT=str(self.server.catalog.library))
        command = [sys.executable, str(ROOT / "scripts/expand_asset_library.py"), "--asset", ident, "--max-package-mb", "2000"]
        try:
            proc = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, text=True, timeout=1800)
            log = STATE / "downloads" / f"{ident}.log"
            log.parent.mkdir(parents=True, exist_ok=True)
            log.write_text(proc.stdout + "\n" + proc.stderr, encoding="utf-8")
            payload = json.loads(proc.stdout.splitlines()[-1]) if proc.stdout.strip() else {}
            if proc.returncode:
                return {"state": "error", "error": payload.get("error", "下载或预览失败")}
            self.server.refresh_catalog()
            return {"state": "ready", "asset_id": payload["asset_id"]}
        except (IndexError, KeyError, OSError, ValueError, subprocess.TimeoutExpired) as error:
            return {"state": "error", "error": str(error)}

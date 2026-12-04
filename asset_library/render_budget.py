"""工作站上的预览任务单独限流，已缓存的网页内容无需经过此处。"""
import fcntl
import os
from contextlib import contextmanager
from pathlib import Path

GIB = 1024 ** 3
RESERVE = 6 * GIB


def has_render_memory():
    try:
        with open("/proc/meminfo") as status:
            for line in status:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) * 1024 >= RESERVE
    except FileNotFoundError:
        pass
    return True


@contextmanager
def render_slot():
    # 网站和手动预热使用同一把进程锁。即使启动两个批次也只允许一个重任务。
    from .catalog import STATE
    STATE.mkdir(parents=True, exist_ok=True)
    with (STATE / ".render.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not has_render_memory():
            raise BlockingIOError("工作站可用内存低于 6 GiB，已暂缓生成预览")
        yield


def limit_worker():
    import resource
    if hasattr(os, "sched_getaffinity"):
        allowed = os.sched_getaffinity(0)
        os.sched_setaffinity(0, {max(allowed)})
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "VTK_SMP_MAX_THREADS", "LP_NUM_THREADS", "PXR_WORK_THREAD_LIMIT"):
        os.environ[name] = "1"
    # 工作站 Mesa 离屏渲染不占用 Isaac 使用的 NVIDIA GPU。
    mesa = Path("/usr/share/glvnd/egl_vendor.d/50_mesa.json")
    if mesa.is_file():
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
        os.environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(mesa)
    soft, hard = resource.getrlimit(resource.RLIMIT_AS)
    limit = min([2 * GIB] + [v for v in (soft, hard) if v != resource.RLIM_INFINITY])
    resource.setrlimit(resource.RLIMIT_AS, (limit, limit))
    os.nice(8)

"""固定到官方登记版本的 SimReady 目录与媒体地址。"""
import hashlib
import json
import re
from pathlib import Path
from urllib.parse import quote, urlsplit

REPO_URL = "https://huggingface.co/datasets/nvidia/simready-assets"
REGISTRATIONS = "https://raw.githubusercontent.com/NVIDIA-Omniverse/simready-central/main/submissions/nvidia/simready-assets"
MEDIA_ROOT = "https://nvidia-simready-central.hf.space/library_media/usdsearch-dev"
INDEX = Path(__file__).with_name("sources") / "simready-official.jsonl"
ONLINE_SOURCE = "NVIDIA SimReady · 在线目录"
LICENSE_URL = "https://creativecommons.org/licenses/by/4.0/"


def parts(url, action):
    prefix = f"{REPO_URL}/{action}/"
    if not url.startswith(prefix):
        return None
    path = urlsplit(url).path.removeprefix(f"/datasets/nvidia/simready-assets/{action}/").split("/")
    if len(path) < 3 or not re.fullmatch(r"[a-f0-9]{40}", path[0]) or not re.fullmatch(r"[\w.-]+", path[1]):
        return None
    if any(x in {"", ".", ".."} for x in path):
        return None
    return path


def build_index(registrations, manifest):
    media = {}
    for url, asset in manifest["assets"].items():
        path = parts(url, "blob")
        if not path or len(path) != 4 or path[2] != "simready_usd" or not re.fullmatch(r"[a-zA-Z0-9_.-]+\.usd[ac]?", path[3]):
            continue
        tile = asset.get("still", {}).get("files", {}).get("tile", "")
        media_id = asset["id"]
        if re.fullmatch(r"[a-f0-9]+", media_id) and re.fullmatch(r"[\w.-]+\.(?:jpg|png|webp)", tile):
            media[tuple(path[:2])] = (path[3], media_id, tile)
    result = {}
    for url in registrations.splitlines():
        path = parts(url.strip(), "resolve")
        if not path or path[2:] != ["com.nvidia.simready.packaging.json"]:
            continue
        key = tuple(path[:2])
        if key not in media:
            raise ValueError(f"固定版本没有匹配的官方实物预览：{key}")
        revision, slug = key
        result[key] = (slug, revision, *media[key])
    if not result:
        raise ValueError("官方登记目录为空")
    return sorted(result.values())


def records(index=INDEX):
    with index.open(encoding="utf-8") as stream:
        for line in stream:
            slug, revision, filename, media_id, tile = json.loads(line)
            path = f"{revision}/{quote(slug)}"
            yield {
                "id": hashlib.sha256(f"nvidia/simready-assets:{revision}:{slug}".encode()).hexdigest()[:20],
                "slug": slug,
                "revision": revision,
                "filename": filename,
                "source_url": f"{REPO_URL}/blob/{path}/simready_usd/{quote(filename)}",
                "package_url": f"{REPO_URL}/resolve/{path}/com.nvidia.simready.packaging.json",
                "thumbnail_url": f"{MEDIA_ROOT}/{media_id}/{tile}",
            }

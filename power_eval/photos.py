"""首个可复现的图片背景来自一张公开车间全景；现场六面图可直接替换。"""
import hashlib
import json
import tempfile
import urllib.request
from pathlib import Path

import numpy as np

from .protocol import ROOT

FACES = {"px": ((1,0,0),(0,1,0),(0,0,1)), "nx": ((-1,0,0),(0,-1,0),(0,0,1)),
         "py": ((0,1,0),(-1,0,0),(0,0,1)), "ny": ((0,-1,0),(1,0,0),(0,0,1)),
         "pz": ((0,0,1),(0,1,0),(-1,0,0)), "nz": ((0,0,-1),(0,1,0),(1,0,0))}
PHOTO_URL = "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/1k/machine_shop_01_1k.hdr"
PHOTO_SHA = "0c4b0aef41f93bd9f3ab598e8ca87c46813b67505d49331d42c86fde0f8d6b63"


def workshop_photos():
    import cv2
    from PIL import Image
    base = ROOT/"outputs/dependencies"
    base.mkdir(parents=True, exist_ok=True)
    target = base/"power_eval_machine_shop_01_v1"
    if target.is_dir():
        return target
    with tempfile.TemporaryDirectory(dir=base) as scratch:
        work = Path(scratch)/"photos"
        work.mkdir()
        with urllib.request.urlopen(PHOTO_URL,timeout=45) as response:
            raw = response.read()
        if hashlib.sha256(raw).hexdigest() != PHOTO_SHA:
            raise ValueError("车间全景校验失败")
        img = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None or not np.isfinite(img).all():
            raise ValueError("车间全景解码失败")
        h,w = img.shape[:2]
        img = img[:,:,::-1].copy()
        exposure = max(float(np.median(img)), 1e-5)
        coord = 2 * (np.arange(512) + .5) / 512 - 1
        u,v = np.meshgrid(coord, -coord)
        for name,(n,x,y) in FACES.items():
            rays = n + u[:,:,None]*x + v[:,:,None]*y
            rays /= np.linalg.norm(rays,axis=2,keepdims=True)
            col = (np.arctan2(rays[:,:,1],rays[:,:,0])/(2*np.pi)+.5)*w-.5
            row = np.clip((.5-np.arcsin(rays[:,:,2])/np.pi)*h-.5,0,h-1)
            linear = cv2.remap(img,col.astype("f"),row.astype("f"),cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_WRAP) * (.24/exposure)
            mapped = linear/(1+linear)
            srgb = np.where(mapped <= .0031308, 12.92*mapped, 1.055*mapped**(1/2.4)-.055)
            Image.fromarray(np.rint(255*np.clip(srgb,0,1)).astype("uint8")).save(work/(name+".png"))
        (work/"source.json").write_text(json.dumps({"title":"Machine Shop 01", "license":"CC0",
            "source":"https://polyhaven.com/a/machine_shop_01","original_sha256":PHOTO_SHA},indent=2))
        try:
            work.rename(target)
        except OSError:
            if not target.is_dir():
                raise
    return target

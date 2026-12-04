"""缩略图渲染版本独立于源资产版本，修改灯光时无需重建模型。"""
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from PIL import Image, PngImagePlugin


STYLE = "studio-light-1"
TAG = "RouteManagerThumbnail"


def current_thumbnail(path):
    try:
        with Image.open(path) as image:
            return image.format == "PNG" and image.info.get(TAG) == STYLE
    except (OSError, ValueError):
        return False


def write_thumbnail(image, destination):
    destination = Path(destination)
    info = PngImagePlugin.PngInfo()
    info.add_text(TAG, STYLE)
    with NamedTemporaryFile(dir=destination.parent, suffix=".png", delete=False) as stream:
        temporary = Path(stream.name)
    try:
        image.save(temporary, format="PNG", pnginfo=info, compress_level=4)
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)

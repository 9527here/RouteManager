"""系统 Python 的离线预览进程入口，不启动或连接 Isaac Sim。"""
import argparse
import json
import sys
from pathlib import Path

from .render_budget import limit_worker, render_slot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--root-prim", help="仅为指定 USD 主体制作预览；不改变原件或导入入口")
    parser.add_argument("--dense-mesh-budget", type=int, help="仅轻量化无 UV 的超密三角网格")
    parser.add_argument("--thumbnail-only", action="store_true", help="只渲染缩略图，不制作三维文件")
    parser.add_argument("--reuse-thumbnail", action="store_true", help="制作三维文件时复用本版本缩略图")
    args = parser.parse_args()
    try:
        limit_worker()
        with render_slot():
            from .preview import _generate_preview
            result = _generate_preview(args.source, args.directory, root_prim=args.root_prim,
                                       dense_mesh_budget=args.dense_mesh_budget, thumbnail_only=args.thumbnail_only,
                                       reuse_thumbnail=args.reuse_thumbnail)
    except BlockingIOError as error:
        print(json.dumps({"state": "queued", "reason": str(error)}, ensure_ascii=False))
        return 75
    except Exception as error:
        print(json.dumps({"error": str(error), "error_type": type(error).__name__}, ensure_ascii=False))
        return 1
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())

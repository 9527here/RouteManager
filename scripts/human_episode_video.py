"""封存时编码并独立解码整段视频；回放和复制直接使用已提交的 MP4。"""

import json
import subprocess
from fractions import Fraction

import numpy as np

try:
    from .human_episode_store import fingerprint
except ImportError:
    from human_episode_store import fingerprint


def decoded_frames(path, width, height):
    size = width * height * 3
    with subprocess.Popen(
        [
            'ffmpeg',
            '-v',
            'error',
            '-threads',
            '1',
            '-i',
            str(path),
            '-map',
            '0:v:0',
            '-vsync',
            '0',
            '-threads',
            '1',
            '-f',
            'rawvideo',
            '-pix_fmt',
            'rgb24',
            'pipe:1',
        ],
        stdout=subprocess.PIPE,
    ) as proc:
        try:
            while data := proc.stdout.read(size):
                if len(data) != size:
                    raise ValueError(f'{path}: 解码帧不完整')
                yield np.frombuffer(data, np.uint8).reshape(height, width, 3)
            if proc.wait() != 0:
                raise ValueError(f'{path}: H.264 解码失败')
        finally:
            proc.stdout.close()


def encode(path, pixels, indices, valid, segments):
    height, width = pixels.shape[1:3]
    count = len(indices)
    black = bytes(height * width * 3)
    with subprocess.Popen(
        [
            'ffmpeg',
            '-nostdin',
            '-v',
            'error',
            '-f',
            'rawvideo',
            '-pix_fmt',
            'rgb24',
            '-s',
            f'{width}x{height}',
            '-r',
            '30',
            '-i',
            'pipe:0',
            '-an',
            '-c:v',
            'libx264',
            '-threads',
            '1',
            '-pix_fmt',
            'yuv444p',
            '-colorspace',
            'bt709',
            '-color_primaries',
            'bt709',
            '-color_trc',
            'bt709',
            '-vf',
            'scale=out_color_matrix=bt709',
            '-movflags',
            '+faststart',
            '-f',
            'mp4',
            '-n',
            str(path),
        ],
        stdin=subprocess.PIPE,
    ) as proc:
        try:
            last, frame = -1, black
            for i, good in zip(indices, valid):
                if good and i != last:
                    frame = pixels[i].tobytes()
                    last = i
                proc.stdin.write(frame if good else black)
        finally:
            proc.stdin.close()
        if proc.wait() != 0:
            raise ValueError(f'{path}: H.264 编码失败')

    probe = json.loads(
        subprocess.check_output(
            [
                'ffprobe',
                '-v',
                'error',
                '-select_streams',
                'v:0',
                '-show_entries',
                'stream=codec_name,pix_fmt,width,height,time_base,avg_frame_rate:frame=pts,pkt_pts',
                '-of',
                'json',
                str(path),
            ]
        )
    )
    (stream,) = probe['streams']
    pts = probe['frames']
    base = Fraction(stream['time_base'])
    if (
        stream['codec_name'] != 'h264'
        or stream['pix_fmt'] != 'yuv444p'
        or (stream['width'], stream['height']) != (width, height)
        or Fraction(stream['avg_frame_rate']) != 30
        or len(pts) != count
        or any(
            int(row.get('pts', row.get('pkt_pts', -1))) * base != Fraction(i, 30) for i, row in enumerate(pts)
        )
    ):
        raise ValueError(f'{path}: 视频帧数、编码或 PTS 不符')

    stats = []
    segment = 0
    decoded = 0
    for i, frame in enumerate(decoded_frames(path, width, height)):
        decoded += 1
        if segment == len(segments):
            continue
        start, end = segments[segment]
        if i < start:
            continue
        if i == start:
            lo, hi = np.ones(3), np.zeros(3)
            total, squares = np.zeros(3), np.zeros(3)
        rgb = frame.reshape(-1, 3).astype(np.float64) / 255
        lo, hi = np.minimum(lo, rgb.min(0)), np.maximum(hi, rgb.max(0))
        total += rgb.sum(0)
        squares += np.einsum('ij,ij->j', rgb, rgb)
        if i + 1 == end:
            n = (end - start) * height * width
            mean = total / n
            std = np.sqrt(np.maximum(0.0, squares / n - mean**2))
            data = dict(min=lo, max=hi, mean=mean, std=std)
            if not all(np.isfinite(v).all() for v in data.values()):
                raise ValueError(f'{path}: 区间统计异常')
            stats.append(
                {**{k: v.reshape(3, 1, 1).tolist() for k, v in data.items()}, 'count': [end - start]}
            )
            segment += 1
    if decoded != count or len(stats) != len(segments):
        raise ValueError(f'{path}: 视频解码或区间数不完整')
    return (
        dict(
            codec='h264',
            container='mp4',
            fps=30,
            width=width,
            height=height,
            frame_count=count,
            pix_fmt=stream['pix_fmt'],
            color='BT.709 limited range; decoded RGB24',
        ),
        fingerprint(path),
        stats,
    )

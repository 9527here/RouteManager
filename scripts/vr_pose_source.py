#!/usr/bin/env python3
"""独立 xr-robotics 环境读取真实 SDK；只发送输入，不解 IK、不控制真机。"""
import argparse
import fcntl
import json
import math
import os
import signal
import socket
import time
import uuid
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=63902)
    parser.add_argument('--rate', type=float, default=90.)
    args = parser.parse_args()
    lock = open(Path('/tmp') / f'routemanager_xr_sdk_{os.getuid()}.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    import xrobotoolkit_sdk as sdk
    sdk.init()
    running = [True]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: running.__setitem__(0, False))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    session, seq = uuid.uuid4().hex, 0
    last_stamp, last_change = None, time.monotonic()
    def pose(name):
        values = [float(x) for x in getattr(sdk, 'get_' + name + '_pose')()]
        valid = (len(values) == 7 and all(math.isfinite(x) for x in values)
                 and .98 <= math.sqrt(sum(x*x for x in values[3:])) <= 1.02)
        return {'pose': values, 'valid': valid}
    try:
        while running[0]:
            start = time.monotonic()
            stamp = int(sdk.get_time_stamp_ns())
            if stamp != last_stamp:
                last_stamp, last_change = stamp, start
            fresh = stamp > 0 and start-last_change < .2
            packet = {'schema': 'xr_pose_v1', 'session': session, 'seq': seq,
                      'source_timestamp_ns': stamp, 'source': 'xrobotoolkit_sdk',
                      'head': pose('headset'), 'controllers': {}}
            packet['head']['valid'] &= fresh
            for side in ('left', 'right'):
                item = pose(side + '_controller')
                item.update(valid=item['valid'] and fresh,
                    grip=float(getattr(sdk, 'get_' + side + '_grip')()),
                    trigger=float(getattr(sdk, 'get_' + side + '_trigger')()),
                    axis=[float(x) for x in getattr(sdk, 'get_' + side + '_axis')()],
                    stop=bool(sdk.get_B_button()))
                packet['controllers'][side] = item
            sock.sendto(json.dumps(packet, allow_nan=False).encode(), ('127.0.0.1', args.port))
            seq += 1
            time.sleep(max(0., 1./args.rate-(time.monotonic()-start)))
    finally:
        sdk.close()
        sock.close()


if __name__ == '__main__':
    main()

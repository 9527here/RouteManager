#!/usr/bin/env python3
"""VR 中文界面的主线程请求客户端。"""
import argparse
import json
import os
import time
from pathlib import Path
from collect_human_episode import execute, RequestError


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('connect', 'enable', 'pause', 'record', 'finish', 'discard', 'disconnect'))
    parser.add_argument('--status-file', required=True)
    parser.add_argument('--rgb', action='store_true')
    parser.add_argument('--contact-body')
    parser.add_argument('--port', type=int, default=int(os.environ.get('ROUTE_MANAGER_PORT', '18765')))
    args = parser.parse_args()
    action, parameters = {
        'connect': ('start_vr_teleop', {}), 'enable': ('enable_vr_teaching', {}),
        'pause': ('pause_vr_teaching', {}), 'disconnect': ('stop_vr_teleop', {}),
        'record': ('record_vr_teaching', {'enabled': True, 'rgb': args.rgb}),
        'discard': ('record_vr_teaching', {'discard': True}),
        'finish': ('record_vr_teaching', {'enabled': False})}[args.operation]
    if args.operation == 'enable' and args.contact_body:
        parameters['contact_body'] = args.contact_body
    try:
        deadline = time.monotonic()+12.
        while True:
            try:
                result = execute(args.port, action, parameters, timeout=90)
                break
            except RequestError as error:
                # 409表示尚未执行，可重试；超时等未知结果不能重放接管/录制动作。
                if error.code != 409 or time.monotonic() >= deadline:
                    raise
                time.sleep(.15)
        response = {'running': False, 'ok': result.get('recording_status') != 'failed', 'result': result,
                    'message': '；'.join(result.get('errors', []))}
    except Exception as error:
        response = {'running': False, 'ok': False, 'message': str(error)}
    path = Path(args.status_file)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(response, ensure_ascii=False, indent=2)+'\n')
    temporary.replace(path)


if __name__ == '__main__':
    main()

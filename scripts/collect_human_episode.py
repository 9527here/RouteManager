#!/usr/bin/env python3
"""现有工作站的人形动作数采客户端；不会启动或重载仿真。"""
import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request

try:
    from .verified_human_actions import actions
except ImportError:
    from verified_human_actions import actions


class RequestError(RuntimeError):
    def __init__(self, message, code=None):
        super().__init__(message)
        self.code = code


def execute(port, action, parameters=None, timeout=7200):
    payload = json.dumps({'action': action, 'parameters': parameters or {}}, ensure_ascii=False).encode('utf-8')
    request = urllib.request.Request(f'http://127.0.0.1:{port}/execute', data=payload,
                                     headers={'Content-Type': 'application/json'}, method='POST')
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = response.read()
    except urllib.error.HTTPError as error:
        body = error.read().decode('utf-8', errors='replace')
        try:
            detail = json.loads(body).get('detail', body)
        except (json.JSONDecodeError, AttributeError):
            detail = body
        raise RequestError(f'HTTP {error.code}：{detail}', error.code) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RequestError('连接服务失败或请求超时：' + str(error) + '；动作可能仍在执行，请查询状态') from error
    try:
        response = json.loads(body)
    except (ValueError, UnicodeDecodeError) as error:
        raise RequestError('服务返回了无效 JSON') from error
    if not isinstance(response, dict) or response.get('status') != 'success' or not isinstance(response.get('data'), dict):
        raise RequestError('服务没有返回可识别的动作数据：' + str(response))
    return response['data']


def _positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('必须是正的有限数')
    return number


def _port(value):
    number = int(value)
    if not 1 <= number <= 65535:
        raise argparse.ArgumentTypeError('端口必须在 1～65535 之间')
    return number


def _result_code(data):
    if data.get('status') in ('failed', 'interrupted'):
        return 1
    if isinstance(data.get('recording'), dict) and data['recording'].get('recording_status') == 'failed':
        return 1
    return 0


def wait_for_result(port, initial, timeout_s, interval):
    deadline = time.monotonic() + timeout_s
    episode = initial.get('episode_dir')
    episode_id = initial.get('episode_id')
    action = initial.get('action_id')
    while time.monotonic() < deadline:
        try:
            result = execute(port, 'human_collection_status', timeout=max(0.1, min(10., deadline - time.monotonic())))
        except RequestError as error:
            if error.code != 409:
                raise
        else:
            if (result.get('episode_dir') != episode or result.get('episode_id') != episode_id
                    or result.get('action_id') != action):
                raise RequestError('服务中的采集任务已变化，不能将其他任务结果当作本次结果')
            if result.get('status') in ('completed', 'failed', 'interrupted'):
                return result
        time.sleep(min(interval, max(0., deadline - time.monotonic())))
    raise RequestError('等待超时；动作可能仍在执行，请用 status 查询')


def main(argv=None):
    parser = argparse.ArgumentParser(description='对已有工作站执行一次人形动作并记录数据')
    parser.add_argument('--port', type=_port, default=18765, help='本机服务端口，默认 18765')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('list', help='列出已验证动作与所需场景')
    run = sub.add_parser('run', help='执行并记录一次动作')
    run.add_argument('action_id', choices=[row['id'] for row in actions()])
    run.add_argument('--output', help='episode 输出目录的父目录')
    run.add_argument('--camera', action='append', default=[], help='已注册相机 prim 路径；可重复指定')
    run.add_argument('--sample-period', type=_positive, default=1/30, help='仿真时间采样周期，单位秒')
    run.add_argument('--timeout', type=_positive, default=7200, help='执行请求超时时间，单位秒')
    run.add_argument('--wait', action='store_true', help='异步提交后等待终态')
    run.add_argument('--wait-timeout', type=_positive, default=1200, help='等待终态的最长时间，单位秒')
    run.add_argument('--poll-interval', type=_positive, default=1, help='异步状态轮询间隔，单位秒')
    run.add_argument('--randomize-lights', action='store_true', help='按 Genie 比例随机化已有光源')
    run.add_argument('--randomize-background', action='store_true', help='随机化已应用的 Genie 背景物体')
    run.add_argument('--seed', type=int, default=42, help='视觉随机化种子，默认 42')
    sub.add_parser('status', help='查询当前或最近一次采集状态')
    args = parser.parse_args(argv)
    if args.command == 'list':
        print(json.dumps(actions(), ensure_ascii=False, indent=2))
        return 0
    try:
        if args.command == 'status':
            data = execute(args.port, 'human_collection_status', timeout=10)
        else:
            parameters = {'action_id': args.action_id, 'camera_paths': args.camera,
                          'sample_period_s': args.sample_period}
            if args.randomize_lights or args.randomize_background:
                if not 0 <= args.seed < 2**32:
                    raise RequestError('种子应为 0～4294967295 的整数')
                parameters['genie'] = {'enabled': True, 'seed': args.seed,
                                       'lights': args.randomize_lights, 'layout': args.randomize_background}
            if not args.camera:
                print('未指定相机：本次仅记录状态和可读取的动作目标。', file=sys.stderr)
            if args.output:
                parameters['output_root'] = args.output
            data = execute(args.port, 'collect_verified_human_action', parameters, timeout=args.timeout)
            if data.get('status') == 'recording':
                if args.wait:
                    print('动作已提交，等待实际终态；服务忙时会重试状态查询。', file=sys.stderr)
                    data = wait_for_result(args.port, data, args.wait_timeout, args.poll_interval)
                else:
                    print('动作已提交，仍在执行；请用 status 查询实际结果。', file=sys.stderr)
        print(json.dumps(data, ensure_ascii=False, indent=2))
        return _result_code(data) if args.command == 'run' else 0
    except RequestError as error:
        print('数采请求失败：' + str(error), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('已停止本地等待；仿真动作可能仍在执行，请用 status 查询。', file=sys.stderr)
        return 130


if __name__ == '__main__':
    sys.exit(main())

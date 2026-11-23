#!/usr/bin/env python3
"""桌面插件的 SimScene MCP 客户端；由独立控制环境运行。"""
import argparse
import asyncio
import json
import os
import sys
import uuid
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def controller_python():
    path = Path(os.environ.get('ROUTE_MANAGER_SIMSCENE_PYTHON',
                              '~/simscene/.controller-venv/bin/python')).expanduser()
    if not path.is_file():
        raise RuntimeError('未找到 SimScene 控制环境，请设置 ROUTE_MANAGER_SIMSCENE_PYTHON')
    return str(path)


def clean_environment():
    result = dict(os.environ)
    for name in ('PYTHONPATH', 'LD_LIBRARY_PATH', 'PYTHONHOME', 'VIRTUAL_ENV'):
        result.pop(name, None)
    return result


def _write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


async def run(args):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    env = clean_environment()
    env['ROUTE_MANAGER_URL'] = f'http://127.0.0.1:{args.port}'
    env['SIMSCENE_ROUTE_OUTPUT'] = str(REPO / 'outputs/genie_simscene_20261106')
    params = StdioServerParameters(command=sys.executable,
                                  args=[str(REPO / 'scripts/simscene_mcp.py')], env=env)
    async with stdio_client(params) as (reader, writer):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            async def call(name, arguments=None):
                result = await session.call_tool(name, arguments or {})
                if result.isError:
                    raise RuntimeError('; '.join(c.text for c in result.content if c.type == 'text'))
                return result.structuredContent or json.loads(result.content[0].text)
            if args.command == 'doctor':
                names = [t.name for t in (await session.list_tools()).tools]
                return {'tools': names, 'attached_mode': 'simulation_start' not in names,
                        'genie_recipe_supported': 'attached_scene_from_genie' in names}
            if args.command == 'search':
                return await call('asset_search', {'query': args.query, 'limit': 8})
            if args.command == 'save-genie':
                return await call('attached_scene_from_genie', {'plan_path': args.plan, 'scene_id': args.scene_id})
            if args.command == 'preview':
                plan = await call('attached_scene_preview', {'scene_id': args.scene_id})
                current = await call('attached_scene_info')
                return {**plan, 'expected_stage': current['stage_id'],
                        'expected_session': current['stage_session_id']}
            if args.command == 'move-object':
                position = json.loads(args.position_json)
                await call('scene_apply', {'scene_id': args.scene_id, 'base_revision': args.revision,
                    'request_id': 'move_' + uuid.uuid4().hex[:12], 'operations': [
                        {'op': 'update', 'id': args.object_id, 'changes': {'position': position}}]})
                plan = await call('attached_scene_preview', {'scene_id': args.scene_id})
                current = await call('attached_scene_info')
                return {**plan, 'expected_stage': current['stage_id'],
                        'expected_session': current['stage_session_id']}
            if args.command == 'apply':
                return await call('attached_scene_import', {'scene_id': args.scene_id,
                    'expected_stage': args.expected_stage, 'expected_session': args.expected_session,
                    'expected_revision': args.revision, 'activate_for_collection': True})
            if args.command == 'remove':
                return await call('attached_scene_remove', {'scene_id': args.scene_id,
                    'expected_stage': args.expected_stage, 'expected_session': args.expected_session})
            raise ValueError('未知 SimScene 操作')


def _reason(error):
    children = getattr(error, 'exceptions', None)
    return '; '.join(_reason(x) for x in children) if children else str(error)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--status-file')
    parser.add_argument('--port', type=int, default=int(os.environ.get('ROUTE_MANAGER_PORT', '18765')))
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('doctor')
    search = sub.add_parser('search')
    search.add_argument('query')
    save = sub.add_parser('save-genie')
    save.add_argument('--plan', required=True)
    save.add_argument('--scene-id', default='')
    move = sub.add_parser('move-object')
    move.add_argument('--scene-id', required=True)
    move.add_argument('--revision', required=True, type=int)
    move.add_argument('--object-id', required=True)
    move.add_argument('--position-json', required=True)
    for name in ('preview', 'apply', 'remove'):
        command = sub.add_parser(name)
        command.add_argument('--scene-id', required=True)
        if name in ('apply', 'remove'):
            command.add_argument('--expected-stage', required=True)
            command.add_argument('--expected-session', required=True)
        if name == 'apply':
            command.add_argument('--revision', required=True, type=int)
    args = parser.parse_args(argv)
    try:
        result = asyncio.run(run(args))
        state = {'running': False, 'ok': True, 'operation': args.command, 'result': result, 'message': '完成'}
        code = 0
    except Exception as error:
        state = {'running': False, 'ok': False, 'operation': args.command, 'message': _reason(error)}
        code = 1
    if args.status_file:
        _write(args.status_file, state)
    print(json.dumps(state, ensure_ascii=False, indent=2))
    return code


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""校验、回放或导出人形源轨迹。复制已封存的 HDF5、MP4 和引用资产。"""

import argparse
import json
import shutil
from pathlib import Path

if __package__:
    from .human_episode_store import (
        VERSION,
        Transaction,
        committed,
        dataset,
        fingerprint,
        manifest,
        recover,
        verify_asset,
    )
    from .human_episode_replay import episode_file, replay_frames, validate, version
else:
    from human_episode_store import (
        VERSION,
        Transaction,
        committed,
        dataset,
        fingerprint,
        manifest,
        recover,
        verify_asset,
    )
    from human_episode_replay import episode_file, replay_frames, validate, version


def export_episode(episode_dir, output_path, episode_id=None):
    source = episode_file(episode_dir, episode_id)
    output = Path(output_path).expanduser().resolve()
    if output.is_file():
        raise FileExistsError(output)
    if version(source) != VERSION:
        raise ValueError(f'{source}: 旧轨迹缺少接收时钟，保留原格式；使用 --replay 回放')
    report = validate(source)
    root, row, assets = committed(source)
    ep = row['episode_id']
    if output.suffix.lower() in ('.h5', '.hdf5'):
        if output.name != ep + '.hdf5' or output.parent.name != 'episodes':
            raise ValueError('请输入目标数据集目录，或 episodes/<episode_id>.hdf5')
        output = output.parent.parent
    tx = Transaction(output, ep)
    try:
        shutil.copyfile(source, tx.partial)
        if fingerprint(tx.partial) != dict(sha256=row['sha256'], size_bytes=row['size_bytes']):
            raise ValueError(f'{ep} 复制期间 HDF5 发生变化')
        staged = []
        for i, item in enumerate([*row['video_assets'], *assets]):
            tmp = tx.work / f'copy-{i}'
            shutil.copyfile(verify_asset(root, item), tmp)
            digest = fingerprint(tmp)
            if digest['sha256'] != item['sha256']:
                raise ValueError(f'{ep}: 引用资产复制校验失败')
            staged.append((tmp, dict(item, **digest)))
        tx.publish(row, staged)
    finally:
        tx.release()
    return dict(
        output=str(tx.final),
        training_ready=report['training_ready'],
        aligned_frame_count=row['aligned_frame_count'],
        episode_id=ep,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', help='已提交 HDF5，或 --replay 时的旧回合路径')
    parser.add_argument('output', nargs='?', help='目标数据集根目录')
    parser.add_argument('--episode-id', help='数据集内的轨迹编号，或历史 Lab 批次的环境编号')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--list', action='store_true', help='列出该数据集的已提交清单')
    modes.add_argument('--replay', action='store_true', help='输出全段回放 JSONL（包含不可训练帧）')
    modes.add_argument('--recover', metavar='ID', help='将此数据集内指定的未提交轨迹移至隔离目录')
    args = parser.parse_args()
    if args.list:
        root = Path(args.episode).resolve()
        dataset(root)
        for row in manifest(root).values():
            print(json.dumps(row, ensure_ascii=False))
        return
    if args.replay:
        for frame in replay_frames(args.episode, args.episode_id):
            print(json.dumps(frame, ensure_ascii=False))
        return
    if args.recover:
        print(recover(args.episode, args.recover))
        return
    result = (
        export_episode(args.episode, args.output, args.episode_id)
        if args.output
        else validate(episode_file(args.episode, args.episode_id))
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

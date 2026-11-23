"""轨迹提交的可见边界是清单。所有文件引用相对于同一个数据集。"""

import contextlib
import datetime
import fcntl
import hashlib
import json
import logging
import os
import re
import shutil
import tempfile
import uuid
from pathlib import Path, PurePosixPath

import h5py

SCHEMA = 'robot_ros.episode_hdf5'
VERSION = '5.0.0'
MANIFEST = 'manifests/episodes.jsonl'


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat().replace('+00:00', 'Z')


def dumps(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def identifier(value):
    if (
        not isinstance(value, str)
        or not value.strip()
        or value.startswith('.')
        or any(c in value for c in '/\\\0')
    ):
        raise ValueError(f'无效标识符 {value!r}')
    return value


def relative_file(root, uri):
    if not isinstance(uri, str) or not uri or '\\' in uri:
        raise ValueError(f'无效相对路径 {uri!r}')
    path = PurePosixPath(uri)
    if path.is_absolute() or '..' in path.parts or uri != path.as_posix() or uri == '.':
        raise ValueError(f'无效相对路径 {uri!r}')
    target = root / path
    if not target.resolve().is_relative_to(root.resolve()):
        raise ValueError(f'路径超出数据集 {uri}')
    return target


def fingerprint(path):
    with path.open('rb') as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
        return {'sha256': digest.hexdigest(), 'size_bytes': os.fstat(stream.fileno()).st_size}


def sync(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


@contextlib.contextmanager
def locked(root):
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        os.close(fd)


def atomic_text(path, text):
    with tempfile.NamedTemporaryFile(
        'w', encoding='utf-8', dir=path.parent, prefix='.' + path.name, delete=False
    ) as stream:
        tmp = Path(stream.name)
        try:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise
    try:
        os.replace(tmp, path)
        sync(path.parent)
    finally:
        tmp.unlink(missing_ok=True)


def dataset(root):
    meta = json.loads(relative_file(root, 'dataset.json').read_text())
    if (meta.get('schema_id'), meta.get('schema_version'), meta.get('manifest_version')) != (
        SCHEMA,
        VERSION,
        '2',
    ):
        raise ValueError(f'{root}/dataset.json: 不支持的 schema_id/schema_version/manifest_version')
    identifier(meta['dataset_id'])
    return meta


def _asset(root, item):
    path = relative_file(root, item['uri'])
    if (
        not re.fullmatch(r'[0-9a-f]{64}', item.get('sha256', ''))
        or type(item.get('size_bytes')) is not int
        or item['size_bytes'] < 0
    ):
        raise ValueError(f'{path}: 无效的文件摘要')
    return path


def manifest(root):
    rows = {}
    with relative_file(root, MANIFEST).open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            ep = identifier(row['episode_id'])
            counts = row['stream_sample_counts']
            if (
                ep in rows
                or row['path'] != f'episodes/{ep}.hdf5'
                or not isinstance(counts, dict)
                or any(not k.startswith('/') for k in counts)
                or any(type(v) is not int or v < 0 for v in [*counts.values(), row['aligned_frame_count']])
                or row['source_kind'] not in ('sim', 'real', 'mock', 'unknown')
                or row['control_source'] not in ('teleoperation', 'program', 'policy', 'mixed', 'unknown')
                or row['intervention_status'] not in ('unknown', 'none', 'present')
                or row['task_result'] not in ('success', 'failure', 'unknown')
                or row['quality_status'] not in ('PASS', 'INVALID')
                or not row['task_id']
                or not row['committed_at_utc'].endswith('Z')
                or not isinstance(row['video_assets'], list)
            ):
                raise ValueError(f'{MANIFEST}: {ep} 条目无效或重复')
            _asset(root, dict(row, uri=row['path']))
            for item in row['video_assets']:
                _asset(root, item)
                prefix, role, leaf = item['source_path'].rsplit('/', 2)
                if (
                    prefix != '/observation/images'
                    or leaf != 'rgb'
                    or item['uri'] != f'videos/{ep}/observation.images.{identifier(role)}.mp4'
                ):
                    raise ValueError(f'{MANIFEST}: {ep} 的视频路径无效')
            rows[ep] = row
    return rows


def verify_asset(root, item):
    path = relative_file(root, item['uri'])
    actual = fingerprint(path)
    if actual['sha256'] != item['sha256'] or (
        'size_bytes' in item and actual['size_bytes'] != item['size_bytes']
    ):
        raise ValueError(f'{path}: SHA-256 或字节数不符')
    return path


def read_json(group, key):
    return json.loads(group[key].asstr()[()])


def committed(path):
    """只接受数据集清单已提交的单条 HDF5，移动整个数据集后仍能回放。"""
    path = Path(path).absolute()
    root = path.parent.parent.resolve()
    ep = identifier(path.stem)
    try:
        dataset(root)
        row = manifest(root)[ep]
        if (
            path != relative_file(root, row['path']).absolute()
            and path.resolve() != relative_file(root, row['path']).resolve()
        ):
            raise ValueError(f'{path}: 与清单路径不符')
        verify_asset(root, dict(row, uri=row['path']))
        with h5py.File(path, 'r') as h5:
            m = h5['metadata']
            for key, expected in [
                ('schema_id', SCHEMA),
                ('schema_version', VERSION),
                ('episode_id', ep),
                ('source_kind', row['source_kind']),
                ('result', row['task_result']),
                ('task_id', row['task_id']),
                ('intervention_status', row['intervention_status']),
                ('control_source', row['control_source']),
            ]:
                if m[key].asstr()[()] != expected:
                    raise ValueError(f'{m.name}/{key}: 与清单不符')
            if m['complete'][()] != True or read_json(m, 'quality_json')['status'] != row['quality_status']:
                raise ValueError(f'{m.name}: 封存状态或质量不符')
            videos = [
                dict(v['asset'], source_path=v['source_path'])
                for v in read_json(h5['aligned'], 'videos_json').values()
            ]
            if videos != row['video_assets']:
                raise ValueError('aligned/videos_json 与清单不符')
            assets = (
                read_json(h5['simulation'], 'definition_json').get('assets', []) if 'simulation' in h5 else []
            )
            if len(h5['aligned/timestamp_ns']) != row['aligned_frame_count']:
                raise ValueError('aligned/timestamp_ns 与清单数量不符')
            if any(len(h5[k]['timestamp_ns']) != n for k, n in row['stream_sample_counts'].items()):
                raise ValueError('stream_sample_counts 与原始流数量不符')
        if any(not item['uri'].startswith('assets/') for item in assets):
            raise ValueError('simulation/definition_json: 资产不在 assets 目录')
        for item in [*videos, *assets]:
            verify_asset(root, item)
        return root, row, assets
    except (KeyError, ValueError, TypeError, OSError) as exc:
        raise ValueError(f'轨迹 {ep}（{path}）无法读取: {exc}') from exc


class Transaction:
    def __init__(self, root, episode_id):
        self.root = Path(root).resolve()
        self.ep = identifier(episode_id)
        self.root.mkdir(parents=True, exist_ok=True)
        with locked(self.root):
            info = relative_file(self.root, 'dataset.json')
            index = relative_file(self.root, MANIFEST)
            if info.exists():
                dataset(self.root)
            elif index.exists() and index.stat().st_size:
                raise ValueError(f'{info} 缺失且已有清单')
            else:
                atomic_text(
                    info,
                    dumps(
                        dict(
                            schema_id=SCHEMA,
                            schema_version=VERSION,
                            dataset_id=uuid.uuid4().hex,
                            manifest_version='2',
                        )
                    )
                    + '\n',
                )
            index.parent.mkdir(exist_ok=True)
            if not index.exists():
                atomic_text(index, '')
            self.final = relative_file(self.root, f'episodes/{self.ep}.hdf5')
            self.final.parent.mkdir(exist_ok=True)
            self.partial = self.final.with_name(f'.{self.ep}.partial')
            self.work = self.final.with_name(f'.{self.ep}.work')
            if self.ep in manifest(self.root) or any(
                os.path.lexists(p)
                for p in (
                    self.partial,
                    self.work,
                    self.final,
                    self.root / 'videos' / self.ep,
                    self.root / 'assets' / self.ep,
                )
            ):
                raise FileExistsError(f'轨迹 ID 已存在: {self.ep}')
            self.work.mkdir()
            self.fd = os.open(self.work, os.O_RDONLY | os.O_DIRECTORY)
            fcntl.flock(self.fd, fcntl.LOCK_EX)
            self.partial.touch(exist_ok=False)
            sync(self.final.parent)
            sync(self.root)

    def release(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def discard(self):
        with locked(self.root):
            if self.fd is None:
                raise RuntimeError('无法丢弃其它写者的文件')
            self.partial.unlink(missing_ok=True)
            shutil.rmtree(self.work)
            sync(self.final.parent)
            self.release()

    def publish(self, row, staged):
        """锁内重新读索引。崩溃留下的文件由 recover 隔离，不凭文件名发布。"""
        sync(self.partial)
        with locked(self.root):
            rows = manifest(self.root)
            if self.ep in rows or self.final.exists():
                raise FileExistsError(self.final)
            for src, item in staged:
                dest = relative_file(self.root, item['uri'])
                if dest.exists():
                    # 仅复用摘要相同的共享资产。
                    verify_asset(self.root, item)
                    continue
                dest.parent.mkdir(parents=True, exist_ok=True)
                sync(src)
                os.rename(src, dest)
                for parent in (dest.parent, dest.parent.parent):
                    sync(parent)
            os.rename(self.partial, self.final)
            sync(self.final.parent)
            sync(self.root)
            rows[self.ep] = row
            atomic_text(relative_file(self.root, MANIFEST), ''.join(dumps(v) + '\n' for v in rows.values()))
        try:
            shutil.rmtree(self.work)
            sync(self.final.parent)
        except OSError as error:
            logging.getLogger(__name__).warning('轨迹 %s 已提交，临时目录清理失败: %s', self.ep, error)
        finally:
            self.release()


def recover(root, ep):
    """显式隔离指定未提交轨迹，保留编码失败的源像素，拒绝活动写者。"""
    root, ep = Path(root).resolve(), identifier(ep)
    with locked(root):
        dataset(root)
        if ep in manifest(root):
            raise ValueError(f'{ep} 已提交')
        work = relative_file(root, f'episodes/.{ep}.work')
        with contextlib.ExitStack() as stack:
            if work.exists():
                fd = os.open(work, os.O_RDONLY | os.O_DIRECTORY)
                stack.callback(os.close, fd)
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            paths = [
                relative_file(root, uri)
                for uri in (f'episodes/.{ep}.partial', f'episodes/{ep}.hdf5', f'videos/{ep}', f'assets/{ep}')
            ] + [work]
            found = [p for p in paths if p.exists()]
            if not found:
                raise FileNotFoundError(ep)
            dest = relative_file(root, f'.recovery/{ep}-{uuid.uuid4().hex}')
            for src in found:
                target = dest / src.relative_to(root)
                target.parent.mkdir(parents=True, exist_ok=True)
                os.rename(src, target)
                sync(target.parent)
                sync(src.parent)
            return dest

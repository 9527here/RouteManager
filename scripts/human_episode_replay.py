"""只读回放。v5 以提交清单为入口，旧目录与旧 HDF5 保留原来的样本时钟。"""

import json
from pathlib import Path

import h5py
import numpy as np

if __package__:
    from .human_episode_store import SCHEMA, VERSION, committed, dataset, manifest, read_json, relative_file
    from .human_episode_hdf5 import SECOND, contiguous, previous_receive
else:
    from human_episode_store import SCHEMA, VERSION, committed, dataset, manifest, read_json, relative_file
    from human_episode_hdf5 import SECOND, contiguous, previous_receive

LEGACY = 'human_episode_v1'
LEGACY_H5 = 'human_episode_hdf5_v1'
LAB_V1 = 'humanoid_valve_contact_v1'


def episode_file(path, episode_id=None):
    path = Path(path).resolve()
    if path.is_dir() and (path / 'dataset.json').is_file():
        dataset(path)
        rows = manifest(path)
        if episode_id is None and len(rows) == 1:
            episode_id = next(iter(rows))
        if episode_id not in rows:
            raise ValueError(f'{path}: 请指定已提交的 episode_id')
        return relative_file(path, rows[episode_id]['path'])
    if path.is_dir() and (path / 'manifest.json').is_file():
        if json.loads((path / 'manifest.json').read_text()).get('schema') == LAB_V1:
            return path / 'episodes.h5'
    return path


def version(path):
    path = Path(path)
    if path.is_dir():
        return json.loads((path / 'metadata.json').read_text())['schema_version']
    with h5py.File(path, 'r') as h5:
        if 'metadata/schema_version' in h5:
            return h5['metadata/schema_version'].asstr()[()]
        return h5.attrs.get('schema_version', h5.attrs.get('schema', 'unknown'))


def legacy_rows(path, episode_id=None):
    path = Path(path)
    fmt = version(path)
    if fmt == LEGACY and path.is_dir():
        with (path / 'samples.jsonl').open(encoding='utf-8') as stream:
            for line in stream:
                if line.strip():
                    yield json.loads(line)
    elif fmt == LEGACY_H5 and path.is_file():
        with h5py.File(path, 'r') as h5:
            for line in h5['samples_jsonl'].asstr()[()].splitlines():
                if line.strip():
                    yield json.loads(line)
    elif fmt == LAB_V1:
        with h5py.File(path, 'r') as h5:
            groups = h5['episodes']
            key = next(iter(groups)) if len(groups) == 1 and episode_id is None else str(episode_id).zfill(6)
            if key not in groups:
                raise ValueError(f'{path}: 请用 --episode-id 指定历史环境编号')
            raw = groups[key]
            names = json.loads(raw.attrs['metadata_json'])['joint_names']
            rgb_at = {int(i): j for j, i in enumerate(raw.get('rgb_state_index', ()))}
            for i, t in enumerate(raw['next_time']):
                yield dict(
                    sample_index=i,
                    env_id=key,
                    sim_time=float(t),
                    pre_sim_time=float(raw['time'][i]),
                    joint_names=names,
                    joint_position=raw['next_q'][i].tolist(),
                    joint_velocity=raw['next_qd'][i].tolist(),
                    position_target=raw['action_position_target'][i].tolist(),
                    position_target_source='pre_step_physics_view',
                    phase=raw['phase'].asstr()[i],
                    rgb_source_row=rgb_at.get(i),
                )
    else:
        raise ValueError(f'{path}: 不支持的历史版本 {fmt}')


def validate(path):
    """独立核对实际字段、原始时间轴、网格与切段；不会解码或重写任何视频。"""
    root, row, assets = committed(path)

    def check(ok, key):
        if not ok:
            raise ValueError(f'{path}: {key} 缺失或不符合 {VERSION}')

    def read(ds, dtype, shape):
        check(ds.dtype == dtype and ds.shape == shape, ds.name)
        return ds[:]

    with h5py.File(path, 'r') as h5:
        m, group = h5['metadata'], h5['aligned']
        expected = {'metadata', 'observation', 'action', 'aligned', 'annotations'}
        if row['source_kind'] == 'sim':
            expected.add('simulation')
            sim = read_json(h5['simulation'], 'definition_json')
            check(
                sim['simulator'] and sim['source_clock'] and sim.get('step_ns', 1) > 0,
                'simulation/definition_json',
            )
        check(set(h5) == expected, '/')
        check(not len(h5['annotations']) and not len(h5['annotations'].attrs), '/annotations')
        for key in (
            'schema_id',
            'schema_version',
            'episode_id',
            'source_kind',
            'control_source',
            'intervention_status',
            'task_id',
            'instruction',
            'result',
            'termination_reason',
            'created_at_utc',
        ):
            ds = m[key]
            string = h5py.check_string_dtype(ds.dtype)
            check(
                ds.shape == ()
                and string is not None
                and string.encoding == 'utf-8'
                and string.length is None
                and ds.asstr()[()].strip(),
                ds.name,
            )
        check(m['created_at_utc'].asstr()[()].endswith('Z'), 'metadata/created_at_utc')
        check(m['complete'].dtype == np.bool_ and m['complete'].shape == (), 'metadata/complete')
        check(
            m['end_timestamp_ns'].dtype == np.int64 and m['end_timestamp_ns'].shape == (),
            'metadata/end_timestamp_ns',
        )
        duration = int(m['end_timestamp_ns'][()])
        clock = json.loads(m.attrs['clock_json'])
        robot = json.loads(m.attrs['robot_json'])
        check(
            duration > 0
            and clock['clock_type'] == 'host_monotonic'
            and clock['unit'] == 'ns'
            and type(clock['origin_monotonic_ns']) is int,
            'metadata/clock_json',
        )
        check(robot['model'] and isinstance(robot['arms'], list), 'metadata/robot_json')
        quality = read_json(m, 'quality_json')
        check(quality['status'] == 'PASS' or bool(quality.get('reasons')), 'metadata/quality_json')
        intervals = [json.loads(v) for v in m['source_intervals_json'].asstr()[:]]
        end = 0
        for item in intervals:
            check(
                item['start_timestamp_ns'] == end
                and item['end_timestamp_ns'] > end
                and item['source'] in ('program', 'teleoperation', 'policy', 'unknown')
                and item['state'] in ('active', 'stopped', 'failed', 'unknown'),
                'metadata/source_intervals_json',
            )
            end = item['end_timestamp_ns']
        check(end == duration, 'metadata/source_intervals_json')
        sources = {i['source'] for i in intervals}
        check(
            row['control_source'] == (next(iter(sources)) if len(sources) == 1 else 'mixed'),
            'metadata/control_source',
        )
        definition = json.loads(group.attrs['definition_json'])
        training = json.loads(group.attrs['training_json'])
        check(
            definition['fps'] == 30
            and definition['method'] == 'previous_receive'
            and all(
                type(definition[k]) is int and definition[k] > 0 for k in ('max_age_ns', 'action_max_age_ns')
            ),
            'aligned/definition_json',
        )
        check(
            training['association_status'] == 'estimated'
            and training['filter'] == 'all_selected_valid_and_active_pass',
            'aligned/training_json',
        )
        n = (duration * 30 + SECOND - 1) // SECOND
        grid = read(group['timestamp_ns'], np.int64, (n,))
        check(np.array_equal(grid, np.arange(n, dtype=np.int64) * SECOND // 30), 'aligned/timestamp_ns')
        starts = np.array([i['start_timestamp_ns'] for i in intervals], np.int64)
        owner = np.searchsorted(starts, grid, side='right') - 1
        active = np.array([i['state'] == 'active' and i['source'] != 'unknown' for i in intervals])[owner]
        valid = active & (quality['status'] == 'PASS') & bool(definition['names'])
        width = len(definition['names'])
        check(width == len(definition['units']), 'aligned/definition_json units')
        for feature in ('observation.state', 'action'):
            values = read(group[feature], np.float32, (n, width))
            mask = read(group['valid/' + feature], bool, (n, width))
            check(np.all(values[~mask] == 0) and np.isfinite(values[mask]).all(), 'aligned/' + feature)
            valid &= mask.all(axis=1)
        counts = {}

        def stream(name, obj):
            if not isinstance(obj, h5py.Group) or 'timestamp_ns' not in obj:
                return
            path = obj.name
            count = counts[path] = len(obj['timestamp_ns'])
            check(count > 0, path)
            ts = read(obj['timestamp_ns'], np.int64, (count,))
            src = read(obj['source_timestamp_ns'], np.int64, (count,))
            check(
                ts[0] >= 0 and ts[-1] < duration and np.all(np.diff(ts) >= 0) and (src >= -1).all(),
                path + '/timestamp_ns',
            )
            info = json.loads(obj.attrs['definition_json'])
            check(
                bool(info['source']) and bool(info['source_clock']) and bool(info['fields']),
                path + '/definition_json',
            )
            for f in info['fields']:
                check(
                    all(k in f for k in ('name', 'unit', 'frame', 'reference_point', 'target_names')),
                    path + '/definition_json',
                )
            leaves = {f['name'] for f in info['fields']}
            if path.startswith('/observation/end_effector/'):
                check(
                    leaves == {'position', 'orientation'}
                    and obj['position'].shape == (count, 3)
                    and obj['orientation'].shape == (count, 4)
                    and 'pose' in obj['valid'],
                    path,
                )
                if path.endswith('/tcp'):
                    calibration = json.loads(obj.attrs['calibration_json'])
                    check(
                        calibration['status'] in ('known', 'unknown')
                        and not (
                            calibration['status'] == 'unknown'
                            and 'derivation' in info
                            and obj['valid/pose'][:].any()
                        ),
                        path + '/calibration_json',
                    )
            elif path.startswith('/observation/images/'):
                calibration = json.loads(obj.attrs['calibration_json'])
                check(
                    calibration['status'] in ('known', 'unknown') and calibration['camera_frame'],
                    path + '/calibration_json',
                )
                check(path.rsplit('/', 1)[1] in obj['valid'], path + '/valid')
            elif path.startswith('/observation/wrench/'):
                check(leaves == {'force', 'torque'} and 'wrench' in obj['valid'], path)
            else:
                for f in info['fields']:
                    k = f['name']
                    check(
                        k in obj
                        and k in obj['valid']
                        and obj[k].dtype in (np.float32, np.float64)
                        and obj[k].shape == (count, len(f['target_names']))
                        and len(f['unit']) == len(f['target_names']),
                        path + '/' + k,
                    )
            for k, ds in obj['valid'].items():
                shape = (count,) if k in ('rgb', 'depth', 'pose', 'wrench') else obj[k].shape
                check(ds.shape == shape and ds.shape[0] == count and ds.dtype == np.bool_, ds.name)
            action = path.startswith('/action/')
            idx = previous_receive(ts, grid, definition['action_max_age_ns' if action else 'max_age_ns'])
            if action:
                same = np.searchsorted(starts, ts[np.maximum(idx, 0)], side='right') - 1 == owner
                idx[~(active & same)] = -1
            actual = read(group['source_indices' + path], np.int64, (n,))
            check(np.array_equal(idx, actual), 'aligned/source_indices' + path)

        h5['observation'].visititems(stream)
        h5['action'].visititems(stream)
        check(counts == row['stream_sample_counts'], 'stream_sample_counts')
        if definition['control_mode'] == 'joint':
            for feature, paths in [
                ('action', definition['action_paths']),
                ('observation.state', definition['state_paths']),
            ]:
                values = group[feature][:]
                masks = group['valid/' + feature][:]
                if not any(p in h5 for p in paths):
                    check(not masks.any(), 'aligned/valid/' + feature)
                    continue
                widths = [
                    h5[p].shape[1]
                    if p in h5
                    else 1
                    if p.endswith(('/width', '_gripper_width/action'))
                    else None
                    for p in paths
                ]
                if widths.count(None) == 1:
                    widths[widths.index(None)] = width - sum(w for w in widths if w is not None)
                if None in widths:
                    check(not masks.all(axis=1).any(), 'aligned/valid/' + feature + ' 缺失源接口')
                    continue
                check(sum(widths) == width, 'aligned/definition_json ' + feature)
                offset = 0
                for p, w in zip(paths, widths):
                    check(w > 0, 'aligned/definition_json ' + p)
                    raw, leaf = p.rsplit('/', 1)
                    portion = slice(offset, offset + w)
                    if p in h5:
                        ix = group['source_indices' + raw][:]
                        selected = np.maximum(ix, 0)
                        raw_values = h5[p][:][selected]
                        good = (
                            (ix >= 0)[:, None]
                            & h5[raw + '/valid/' + leaf][:][selected]
                            & np.isfinite(raw_values)
                        )
                        check(
                            np.array_equal(good, masks[:, portion])
                            and np.array_equal(
                                np.where(good, raw_values, 0).astype(np.float32), values[:, portion]
                            ),
                            'aligned/' + feature + ' ' + p,
                        )
                    else:
                        check(not masks[:, portion].any(), 'aligned/valid/' + feature + ' ' + p)
                    offset += w
        videos = read_json(group, 'videos_json')
        for role in training['cameras']:
            feature = 'observation.images.' + role
            mask = read(group['valid/' + feature], bool, (n,))
            if feature not in videos:
                check(not mask.any(), 'aligned/valid/' + feature)
            else:
                video = videos[feature]
                raw = video['source_path']
                ix = group['source_indices' + raw][:]
                check(
                    video['codec'] == 'h264'
                    and video['container'] == 'mp4'
                    and video['fps'] == 30
                    and video['frame_count'] == n
                    and np.array_equal(mask, (ix >= 0) & h5[raw + '/valid/rgb'][:][np.maximum(ix, 0)]),
                    'aligned/videos_json/' + feature,
                )
            valid &= mask
        actual = read(group['training_valid'], bool, (n,))
        check(np.array_equal(actual, valid), 'aligned/training_valid')
        runs = contiguous(valid, owner)
        check(bool(runs) == ('segments_json' in group), 'aligned/segments_json')
        if runs:
            entries = [json.loads(s) for s in group['segments_json'].asstr()[:]]
            check(runs == [(s['start_frame'], s['end_frame']) for s in entries], 'aligned/segments_json')
            for seg in entries:
                stats = seg['video_stats']
                check(
                    set(stats) == {'observation.images.' + r for r in training['cameras']},
                    'aligned/segments_json/video_stats',
                )
                for v in stats.values():
                    check(
                        v['count'] == [seg['end_frame'] - seg['start_frame']]
                        and all(
                            np.asarray(v[k]).shape == (3, 1, 1) and np.isfinite(v[k]).all()
                            for k in ('min', 'max', 'mean', 'std')
                        ),
                        'aligned/segments_json/video_stats',
                    )
        return dict(
            row,
            schema_id=SCHEMA,
            schema_version=VERSION,
            dataset_root=str(root),
            quality=quality,
            training_ready=bool(runs),
            training_frame_count=int(valid.sum()),
            segments=runs,
            warnings=[],
            errors=[],
        )


def replay_frames(path, episode_id=None):
    """逐帧提供全段状态、动作、有效性及视频定位。历史回合按原样本顺序回放。"""
    path = episode_file(path, episode_id)
    fmt = version(path)
    if fmt != VERSION:
        for row in legacy_rows(path, episode_id):
            yield dict(row, training_valid=False)
        return
    validate(path)
    with h5py.File(path, 'r') as h5:
        group = h5['aligned']
        videos = read_json(group, 'videos_json')
        indices = {}

        def collect(name, obj):
            if isinstance(obj, h5py.Dataset):
                indices['/' + name] = obj[:]

        group['source_indices'].visititems(collect)
        cameras = json.loads(group.attrs['training_json'])['cameras']
        for i, t in enumerate(group['timestamp_ns']):
            images = {}
            for role in cameras:
                feature = 'observation.images.' + role
                video = videos.get(feature)
                images[feature] = dict(
                    uri=video['asset']['uri'] if video else None,
                    frame_index=i,
                    valid=bool(group['valid/' + feature][i]),
                )
            yield dict(
                frame_index=i,
                timestamp_ns=int(t),
                state=group['observation.state'][i].tolist(),
                action=group['action'][i].tolist(),
                state_valid=group['valid/observation.state'][i].tolist(),
                action_valid=group['valid/action'][i].tolist(),
                training_valid=bool(group['training_valid'][i]),
                source_indices={path: int(ix[i]) for path, ix in indices.items()},
                images=images,
            )

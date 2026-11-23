"""HDF5 5.0.0 源轨迹写入与对齐。只接受适配器交付的数值，不访问仿真。"""

import time

import h5py
import numpy as np

if __package__:
    from .human_episode_store import (
        SCHEMA,
        VERSION,
        Transaction,
        dumps,
        fingerprint,
        identifier,
        sync,
        utc_now,
        verify_asset,
    )
    from .human_episode_video import encode
else:
    from human_episode_store import (
        SCHEMA,
        VERSION,
        Transaction,
        dumps,
        fingerprint,
        identifier,
        sync,
        utc_now,
        verify_asset,
    )
    from human_episode_video import encode

SECOND = 1_000_000_000
MAX_AGE = 100_000_000
UTF8 = h5py.string_dtype('utf-8')


def field(name, names, units, frame=None, reference=None):
    return dict(name=name, target_names=list(names), unit=list(units), frame=frame, reference_point=reference)


def previous_receive(times, grid, max_age):
    indices = np.searchsorted(times, grid, side='right').astype(np.int64) - 1
    present = indices >= 0
    indices[present] = np.where(grid[present] - times[indices[present]] <= max_age, indices[present], -1)
    return indices


def contiguous(valid, interval):
    rows = np.flatnonzero(valid)
    if not len(rows):
        return []
    breaks = np.flatnonzero((np.diff(rows) != 1) | (np.diff(interval[rows]) != 0)) + 1
    return [(int(run[0]), int(run[-1]) + 1) for run in np.split(rows, breaks)]


class Stream:
    """每批扩容写入。晚出现的可选字段，其先前各行保持填充值及 false mask。"""

    def __init__(self, group, definition, calibration):
        self.group = group
        self.definition = definition
        self.calibration = calibration
        group.attrs['definition_json'] = dumps(definition)
        self.rows = []
        self.count = 0
        self.last = -1
        if calibration is not None:
            group.attrs['calibration_json'] = dumps(calibration)

    def append(self, stamp, source_ns, values, valid):
        if stamp < 0 or stamp < self.last:
            raise ValueError(f'{self.group.name}/timestamp_ns: 接收时钟倒退')
        self.last = stamp
        self.rows.append(
            dict(
                timestamp_ns=np.int64(stamp),
                source_timestamp_ns=np.int64(source_ns),
                **values,
                **{'valid/' + k: np.asarray(v, dtype=bool) for k, v in valid.items()},
            )
        )
        if len(self.rows) >= 128:
            self.flush()

    def flush(self):
        if not self.rows:
            return
        group = self.group
        end = self.count + len(self.rows)
        for key in set().union(*(r.keys() for r in self.rows)):
            sample = np.asarray(next(r[key] for r in self.rows if key in r))
            if key not in group:
                group.create_dataset(
                    key,
                    shape=(self.count, *sample.shape),
                    maxshape=(None, *sample.shape),
                    dtype=sample.dtype,
                    chunks=(128, *sample.shape),
                    compression='lzf',
                )
        # 所有已建字段同步增行。组内未提供的可选值对齐到同一时间轴，但始终无效。
        keys = [k for k, v in group.items() if isinstance(v, h5py.Dataset)]
        keys += ['valid/' + k for k in group['valid']]
        for key in keys:
            ds = group[key]
            ds.resize(end, axis=0)
            if any(key in r for r in self.rows):
                zero = np.zeros(ds.shape[1:], dtype=ds.dtype)
                ds[self.count : end] = np.asarray([r.get(key, zero) for r in self.rows], dtype=ds.dtype)
        self.rows.clear()
        self.count = end

    def finish(self):
        self.flush()
        info = dict(self.definition)
        info['fields'] = [
            f for f in info['fields'] if f['name'] in self.group or 'valid/' + f['name'] in self.group
        ]
        self.group.attrs['definition_json'] = dumps(info)


class EpisodeWriter:
    def __init__(
        self,
        root,
        ep,
        *,
        robot,
        layout,
        cameras,
        task,
        instruction,
        simulation,
        source='unknown',
        state='unknown',
        clock=None,
    ):
        if not str(task).strip() or not str(instruction).strip():
            raise ValueError('task_id 与 instruction 必须非空')
        self.robot, self.layout = robot, layout
        self.cameras = [identifier(role) for role in cameras]
        self.task, self.instruction = task, instruction
        self.simulation = simulation
        self.source_kind = 'sim'
        self.clock = clock or time.monotonic_ns
        self.changes = []
        self.control(source, state, stamp=0)
        self.streams, self.pixels = {}, {}
        self.errors, self.events = [], []
        self.dropped_samples, self.write_errors = 0, []
        self.tx = Transaction(root, ep)
        try:
            self.h5 = h5py.File(self.tx.partial, 'w')
            for key in ('metadata', 'observation', 'action', 'aligned', 'annotations', 'simulation'):
                self.h5.create_group(key)
            self.pixel_file = None
            self.origin, self.created = self.clock(), utc_now()
            m = self.h5['metadata']
            for key, value in dict(
                schema_id=SCHEMA,
                schema_version=VERSION,
                episode_id=self.tx.ep,
                source_kind=self.source_kind,
                intervention_status='unknown',
                created_at_utc=self.created,
                task_id=self.task,
                instruction=self.instruction,
            ).items():
                m.create_dataset(key, data=value, dtype=UTF8)
            m.attrs['robot_json'] = dumps(self.robot)
            m.attrs['clock_json'] = dumps(
                dict(clock_type='host_monotonic', origin_monotonic_ns=self.origin, unit='ns')
            )
            m.create_dataset('complete', data=np.bool_(False))
            self.h5.create_dataset('simulation/definition_json', data=dumps(simulation), dtype=UTF8)
            self.h5.flush()
        except BaseException:
            self.tx.release()
            raise

    def now(self):
        return self.clock() - self.origin

    def control(self, source, state, stamp=None):
        if source not in ('program', 'teleoperation', 'policy', 'unknown') or state not in (
            'active',
            'stopped',
            'failed',
            'unknown',
        ):
            raise ValueError('无效控制来源或运行状态')
        stamp = self.now() if stamp is None else stamp
        if self.changes:
            last, s, t = self.changes[-1]
            if stamp < last:
                raise ValueError('控制状态接收时间倒退')
            if (s, t) == (source, state):
                return
            if stamp == last:
                self.changes.pop()
        self.changes.append((stamp, source, state))

    def event(self, kind, source, message, data):
        self.events.append(
            dict(timestamp_ns=self.now(), type=kind, source=source, message=message, data=data)
        )

    def append(self, path, definition, values, masks, stamp, source_ns, calibration=None):
        stream = self.streams.get(path)
        if stream is None:
            stream = self.streams[path] = Stream(self.h5.require_group(path), definition, calibration)
        stream.append(stamp, source_ns, values, masks)

    def rgb(self, role, rgb, stamp, source_ns, source, source_clock, calibration, valid=True):
        if role not in self.cameras:
            raise ValueError(f'未登记相机 {role}')
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or not all(rgb.shape):
            raise ValueError(f'{role} RGB 类型或形状错误')
        if self.pixel_file is None:
            self.pixel_file = h5py.File(self.tx.work / 'source_pixels.h5', 'x')
        if role not in self.pixels:
            self.pixels[role] = self.pixel_file.create_dataset(
                role,
                shape=(0, *rgb.shape),
                maxshape=(None, *rgb.shape),
                chunks=(1, *rgb.shape),
                compression='lzf',
                dtype=np.uint8,
            )
        pixels = self.pixels[role]
        if pixels.shape[1:] != rgb.shape:
            raise ValueError(f'{role} 相机图像尺寸发生变化')
        index = len(pixels)
        pixels.resize(index + 1, axis=0)
        pixels[index] = rgb
        self.append(
            f'/observation/images/{role}/rgb',
            dict(source=source, source_clock=source_clock, fields=[field('rgb', [], [], role)]),
            {},
            {'rgb': valid},
            stamp,
            source_ns,
            calibration,
        )

    def _align(self, duration, quality):
        group = self.h5['aligned']
        grid = np.arange((duration * 30 + SECOND - 1) // SECOND, dtype=np.int64) * SECOND // 30
        group.create_dataset('timestamp_ns', data=grid)
        starts = np.asarray([c[0] for c in self.changes], np.int64)
        interval = np.searchsorted(starts, grid, side='right') - 1
        active = np.asarray([s != 'unknown' and t == 'active' for _, s, t in self.changes])[interval]
        indices = {}
        group.create_group('source_indices')
        for path, stream in self.streams.items():
            times = stream.group['timestamp_ns'][:]
            if times[-1] >= duration:
                raise ValueError(f'{path}/timestamp_ns 超出录制区间')
            selected = previous_receive(times, grid, MAX_AGE)
            if path.startswith('/action/'):
                same = np.searchsorted(starts, times[np.maximum(0, selected)], side='right') - 1 == interval
                selected[~(active & same)] = -1
            group.create_dataset('source_indices' + path, data=selected)
            indices[path] = selected
        names = [n for part in self.layout for n in part['names']]
        units = [u for part in self.layout for u in part['units']]
        definition = dict(
            fps=30,
            method='previous_receive',
            max_age_ns=MAX_AGE,
            action_max_age_ns=MAX_AGE,
            control_mode='joint',
            pose_target=None,
            rotation_representation=None,
            names=names,
            units=units,
        )
        valid = active & (quality['status'] == 'PASS') & bool(names)
        missing = []
        for key, feature in [('state', 'observation.state'), ('action', 'action')]:
            values = np.zeros((len(grid), len(names)), np.float32)
            mask = np.zeros_like(values, dtype=bool)
            offset = 0
            definition[key + '_paths'] = [part[key] for part in self.layout]
            for part in self.layout:
                width = len(part['names'])
                path, leaf = part[key].rsplit('/', 1)
                if path in indices and leaf in self.h5[path]:
                    rows = indices[path]
                    present = rows >= 0
                    take = rows[present]
                    raw = self.h5[path][leaf][:]
                    good = self.h5[path]['valid/' + leaf][:][take] & np.isfinite(raw[take])
                    values[present, offset : offset + width] = np.where(good, raw[take], 0)
                    mask[present, offset : offset + width] = good
                else:
                    missing.append(part[key])
                offset += width
            group.create_dataset(feature, data=values)
            group.create_dataset('valid/' + feature, data=mask)
            valid &= mask.all(axis=1)
        for role in self.cameras:
            path = f'/observation/images/{role}/rgb'
            good = np.zeros(len(grid), bool)
            if path in indices:
                rows = indices[path]
                present = rows >= 0
                good[present] = self.h5[path + '/valid/rgb'][:][rows[present]]
            else:
                missing.append(path)
            group.create_dataset('valid/observation.images.' + role, data=good)
            valid &= good
        if missing:
            quality['missing_fields'] = missing
        group.create_dataset('training_valid', data=valid)
        group.attrs['definition_json'] = dumps(definition)
        group.attrs['training_json'] = dumps(
            dict(
                cameras=self.cameras,
                association_status='estimated',
                filter='all_selected_valid_and_active_pass',
            )
        )
        return indices, contiguous(valid, interval), int(valid.sum())

    def seal(self, duration, result, reason, *, assets=()):
        """失败时释放写锁，保留 partial 和源像素供隔离/恢复；清单不接纳半成品。"""
        try:
            if (
                duration <= 0
                or self.changes[-1][0] >= duration
                or any(e['timestamp_ns'] >= duration for e in self.events)
            ):
                raise ValueError('控制区间或事件超出实际录制时长')
            for stream in self.streams.values():
                stream.finish()
            self.h5.flush()
            if self.pixel_file is not None:
                self.pixel_file.flush()
            quality = (
                dict(status='INVALID', reasons=list(self.errors)) if self.errors else dict(status='PASS')
            )
            if self.dropped_samples:
                quality['dropped_samples'] = self.dropped_samples
            if self.write_errors:
                quality['write_errors'] = list(self.write_errors)
            indices, segments, train_count = self._align(duration, quality)
            group = self.h5['aligned']
            staged, videos = [], {}
            episode = self.tx.ep
            sim = dict(self.simulation)
            sim['assets'] = list(sim.get('assets', ()))
            for item in sim['assets']:
                source = verify_asset(self.tx.root, item)
                sync(source)
                sync(source.parent)
            if not sim['assets']:
                del sim['assets']
            for src, asset_type in assets:
                uri = f'assets/{episode}/{src.name}'
                item = dict(uri=uri, sha256=fingerprint(src)['sha256'], asset_type=asset_type)
                staged.append((src, item))
                sim.setdefault('assets', []).append(item)
            self.h5['simulation/definition_json'][()] = dumps(sim)
            m = self.h5['metadata']
            intervals = [
                dict(start_timestamp_ns=t, end_timestamp_ns=end, source=s, state=v)
                for (t, s, v), end in zip(self.changes, [c[0] for c in self.changes[1:]] + [duration])
            ]
            sources = {s for _, s, _ in self.changes}
            control = next(iter(sources)) if len(sources) == 1 else 'mixed'
            for key, value in dict(
                control_source=control, result=result, termination_reason=reason, quality_json=dumps(quality)
            ).items():
                m.create_dataset(key, data=value, dtype=UTF8)
            m.create_dataset('end_timestamp_ns', data=np.int64(duration))
            m.create_dataset('source_intervals_json', data=[dumps(r) for r in intervals], dtype=UTF8)
            if self.events:
                m.create_dataset('events_json', data=[dumps(e) for e in self.events], dtype=UTF8)
            self.h5.flush()
            segment_rows = [dict(start_frame=a, end_frame=b, video_stats={}) for a, b in segments]
            for role, pixels in self.pixels.items():
                feature = 'observation.images.' + role
                path = f'/observation/images/{role}/rgb'
                if self.streams[path].count != len(pixels):
                    raise ValueError(f'{path}: 源像素与接收行数不符')
                tmp = self.tx.work / ('.' + feature + '.partial.mp4')
                info, digest, stats = encode(
                    tmp, pixels, indices[path], group['valid/' + feature][:], segments
                )
                asset = dict(uri=f'videos/{episode}/{feature}.mp4', **digest)
                videos[feature] = dict(source_path=path, asset=asset, **info)
                staged.append((tmp, asset))
                for row, stat in zip(segment_rows, stats):
                    row['video_stats'][feature] = stat
            group.create_dataset('videos_json', data=dumps(videos), dtype=UTF8)
            if segment_rows:
                group.create_dataset('segments_json', data=[dumps(r) for r in segment_rows], dtype=UTF8)
            self.h5['metadata/complete'][()] = True
            frame_count = len(group['timestamp_ns'])
            self.h5.close()
            row = dict(
                episode_id=episode,
                path=f'episodes/{episode}.hdf5',
                **fingerprint(self.tx.partial),
                source_kind=self.source_kind,
                control_source=control,
                intervention_status='unknown',
                task_id=self.task,
                task_result=result,
                quality_status=quality['status'],
                video_assets=[dict(source_path=v['source_path'], **v['asset']) for v in videos.values()],
                stream_sample_counts={p: s.count for p, s in self.streams.items()},
                aligned_frame_count=frame_count,
                committed_at_utc=utc_now(),
            )
            if self.pixel_file is not None:
                self.pixel_file.close()
            self.tx.publish(row, staged)
            return dict(
                row,
                episode_path=str(self.tx.final),
                dataset_root=str(self.tx.root),
                training_frame_count=train_count,
                training_ready=train_count > 0,
                quality=quality,
            )
        finally:
            self.close()

    def close(self):
        try:
            self.h5.close()
            if self.pixel_file is not None:
                self.pixel_file.close()
        finally:
            self.tx.release()

    def discard(self):
        self.h5.close()
        if self.pixel_file is not None:
            self.pixel_file.close()
        self.tx.discard()

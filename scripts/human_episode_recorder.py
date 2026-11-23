"""主线程采集 Isaac 反馈和已下发的绝对目标。封存器不推进物理。"""

import gzip
import math
import re
from pathlib import Path

import numpy as np

if __package__:
    from .human_episode_hdf5 import EpisodeWriter, SECOND, field
    from .human_episode_store import SCHEMA, VERSION, dumps, fingerprint
else:
    from human_episode_hdf5 import EpisodeWriter, SECOND, field
    from human_episode_store import SCHEMA, VERSION, dumps, fingerprint

SIM_CLOCK = 'isaac_simulation_time'
ARM = re.compile(r'(left|right)_arm_(\d+)(?:_joint)?$')


def _plain(value):
    if isinstance(value, (np.ndarray, np.generic)):
        return _plain(value.tolist())
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (int, float, bool, str)):
        return value
    return str(value)


def _part(name):
    match = ARM.fullmatch(name)
    if match:
        return match[1] + '_arm', int(match[2])
    if name in ('left_wrist_joint', 'right_wrist_joint'):
        return name.split('_')[0] + '_arm', 100
    if 'gripper' in name and name.startswith(('left_', 'right_')):
        return name.split('_')[0] + '_gripper_joints', 0
    return 'body', 0


def _units(art):
    result = []
    for kind in art.get_dof_types():
        name = str(getattr(kind, 'name', kind)).lower().split('.')[-1]
        if name not in ('rotation', 'translation'):
            raise ValueError(f'关节类型未核定: {kind}')
        result.append('m' if name == 'translation' else 'rad')
    return result


def camera_calibration(path):
    return dict(
        status='unknown',
        intrinsics=None,
        distortion=None,
        camera_frame=path,
        parent_frame=None,
        parent_T_camera=None,
    )


class HumanEpisodeRecorder:
    schema = SCHEMA

    def __init__(
        self,
        executor,
        output_dir,
        action_id,
        camera_paths=(),
        sample_period_s=1 / 30,
        *,
        clock=None,
        joint_units=None,
        external_cameras=False,
    ):
        self.executor = executor
        # 旧构造参数仍以 root/id 标识一条轨迹，正式文件由统一清单寻址。
        dest = Path(output_dir).expanduser().absolute()
        self.root, self.ep = dest.parent, dest.name
        self.episode_path = self.root / 'episodes' / (self.ep + '.hdf5')
        self.action_id, self.period = str(action_id), float(sample_period_s)
        if not self.action_id.strip() or not math.isfinite(self.period) or self.period <= 0:
            raise ValueError('action_id 和正的采样周期必填')
        self.camera_paths = tuple(camera_paths)
        self.roles = {}
        for path in self.camera_paths:
            base = (
                'third_person' if path == '/OmniverseKit_Persp' else re.sub(r'[^\w-]', '_', Path(path).name)
            )
            role = base
            while role in self.roles.values():
                role += '_' + str(len(self.roles))
            self.roles[path] = role
        if len(self.roles) != len(self.camera_paths):
            raise ValueError('相机路径不能重复')
        self.external_cameras = external_cameras
        self.clock, self.joint_units = clock, joint_units
        self.errors = []
        self.count = self.image_count = 0
        self.camera_counts = dict.fromkeys(camera_paths, 0)
        self.last_time = self.last_sample_time = self.last_image_time = None
        self.started = self.finished = False
        self.diag = None
        self.phase = None

    def start(self, metadata=None):
        if self.started or self.finished:
            raise RuntimeError('回合不能重复开始')
        meta = dict(metadata or {})
        art = self.executor.articulation
        if art is None:
            raise RuntimeError('机器人 articulation 不可用')
        for path in self.camera_paths:
            if not self.external_cameras and path not in self.executor._cameras:
                raise ValueError('相机未注册：' + path)
        bound = getattr(self.executor, '_collection_model_source', None)
        if bound and bound[0] is art:
            path = Path(bound[1])
            meta.update(
                robot_model=path.stem, model_filename=path.name, model_sha256=fingerprint(path)['sha256']
            )
        scene = getattr(self.executor, '_collection_scene_source', None)
        if scene and scene[0] is art:
            path = Path(scene[1])
            meta.update(scene_filename=path.name, scene_sha256=fingerprint(path)['sha256'])
        self.articulation = art
        self.names = list(art.dof_names)
        units = list(self.joint_units) if self.joint_units is not None else _units(art)
        if (
            len(units) != len(self.names)
            or len(set(self.names)) != len(self.names)
            or not self.names
            or any(u not in ('m', 'rad') for u in units)
        ):
            raise ValueError('关节名称、类型或数量错误')
        parts = {}
        for i, name in enumerate(self.names):
            key, order = _part(name)
            parts.setdefault(key, []).append((order, i))
        link_paths = getattr(getattr(art, '_physics_view', None), 'link_paths', [])
        self.link_paths = {str(p).rsplit('/', 1)[-1]: str(p) for row in link_paths for p in row}
        self.pad_support = {}
        if self.link_paths and not self.external_cameras:
            self._load_pad_support()
        self.parts, self.states, self.commands = {}, {}, {}
        layout = []
        wanted = meta.get('arms', ['left_arm', 'right_arm'])
        arms = [p for p in ('left_arm', 'right_arm') if p in parts and p in wanted]
        for part, items in parts.items():
            ids = [i for _, i in sorted(items)]
            names, u = [self.names[i] for i in ids], [units[i] for i in ids]
            self.parts[part] = np.asarray(ids)
            self.states[part] = dict(
                source='PhysX articulation feedback',
                source_clock=SIM_CLOCK,
                fields=[
                    field('joint_position', names, u),
                    field('joint_velocity', names, [v + '/s' for v in u]),
                    field('joint_effort', names, ['N' if v == 'm' else 'N*m' for v in u]),
                ],
            )
            self.commands[part] = dict(
                source='PhysX absolute position target setter',
                source_clock=SIM_CLOCK,
                fields=[field('action', names, u)],
            )
        for part in arms:
            side = part.split('_')[0]
            u = self.states[part]['fields'][0]['unit']
            layout.append(
                dict(
                    names=[f'{side}_joint{i + 1}' for i in range(len(u))],
                    units=u,
                    state=f'/observation/joint_state/{part}/joint_position',
                    action=f'/action/{part}_absolute/action',
                )
            )
            if side + '_gripper_joints' in parts:
                layout.append(
                    dict(
                        names=[side + '_gripper_width'],
                        units=['m'],
                        state=f'/observation/gripper/{side}/width',
                        action=f'/action/{side}_gripper_width/action',
                    )
                )
        sim = dict(simulator='Isaac Sim', version='6.2', engine='PhysX', source_clock=SIM_CLOCK)
        get_dt = getattr(self.executor.world, 'get_physics_dt', None)
        if callable(get_dt):
            dt = round(float(get_dt()) * SECOND)
            if dt <= 0:
                raise ValueError('固定仿真步长无效')
            sim['step_ns'] = dt
        if meta.get('scene_mode'):
            sim['scene'] = meta['scene_mode']
        if meta.get('genie'):
            sim['randomization'] = _plain(meta['genie'])
        if meta.get('seed') is not None:
            sim['seed'] = int(meta['seed'])
        sim['realized'] = _plain(meta)
        robot = dict(
            model=meta.get('robot_model', 'unknown'),
            arms=arms,
            prim_path=getattr(self.executor, 'robot_prim_path', None),
        )
        self.writer = EpisodeWriter(
            self.root,
            self.ep,
            robot=robot,
            layout=layout,
            cameras=self.roles.values(),
            task=self.action_id,
            instruction=meta.get('instruction') or f'执行任务 {self.action_id}',
            simulation=sim,
            source=meta.get('control_source', 'unknown'),
            state=meta.get('control_state', 'unknown'),
            clock=self.clock,
        )
        self.writer.errors = self.errors
        self.started = True
        return self

    def _load_pad_support(self):
        import omni.usd
        from pxr import UsdGeom

        if __package__:
            from .valve_feedback import pad_collision_points
        else:
            from valve_feedback import pad_collision_points
        stage = omni.usd.get_context().get_stage()
        cache = UsdGeom.XformCache()
        if UsdGeom.GetStageMetersPerUnit(stage) != 1.0:
            return
        for name, path in self.link_paths.items():
            if name.endswith(('_gripper_left_pad_link', '_gripper_right_pad_link')):
                try:
                    _, points = pad_collision_points(stage, cache, path)
                except RuntimeError:
                    continue  # 该模型没有可用的内表面几何时，省略开口流。
                self.pad_support[name] = points

    def problem(self, message, *, lost=0, write=False):
        self.writer.dropped_samples += lost
        if write and str(message) not in self.writer.write_errors:
            self.writer.write_errors.append(str(message))
        message = str(message)
        if message not in self.errors:
            self.errors.append(message)

    def diagnostic(self, kind, data, stamp=None):
        try:
            if self.diag is None:
                self.diag = gzip.open(self.writer.tx.work / 'diagnostics.jsonl.gz', 'xt', encoding='utf-8')
            self.diag.write(
                dumps(
                    dict(
                        timestamp_ns=self.writer.now() if stamp is None else stamp,
                        type=kind,
                        data=_plain(data),
                    )
                )
                + '\n'
            )
        except Exception as error:
            self.problem('诊断记录写入失败: ' + str(error), lost=1, write=True)

    def set_phase(self, phase):
        if phase is not None and phase != self.phase:
            self.phase = str(phase)
            self.writer.event('phase', 'controller', self.phase, {})

    def control(self, source, state):
        if self.started and not self.finished:
            self.writer.control(source, state)

    def dispatched(self, indices, values, source_ns=None):
        """只在 setter 成功后调用。局部下发保留本行的分量 mask，不延续以前的值。"""
        try:
            if self.executor.articulation is not self.articulation:
                raise ValueError('回合内机器人已更换')
            stamp = self.writer.now()
            if source_ns is None:
                source_ns = round(float(self.executor.world.current_time) * SECOND)
            indices = np.asarray(indices, dtype=int).reshape(-1)
            values = np.asarray(values, np.float32).reshape(-1)
            if values.shape != indices.shape or np.any((indices < 0) | (indices >= len(self.names))):
                raise ValueError('最终下发的关节索引/维度不符')
            full = np.full(len(self.names), np.nan, np.float32)
            full[indices] = values
            sent = np.zeros(len(full), bool)
            sent[indices] = True
            for part, ids in self.parts.items():
                if sent[ids].any():
                    vec = full[ids]
                    self.writer.append(
                        f'/action/{part}_absolute',
                        self.commands[part],
                        {'action': vec},
                        {'action': np.isfinite(vec)},
                        stamp,
                        source_ns,
                    )
        except Exception as error:
            self.problem('最终下发记录失败: ' + str(error), lost=1, write=isinstance(error, OSError))

    def feedback(self, q, qd, effort, stamp, source_ns):
        fields = {}
        for key, value in [('joint_position', q), ('joint_velocity', qd), ('joint_effort', effort)]:
            if value is None:
                continue
            vec = np.asarray(value, np.float32).reshape(-1)
            if len(vec) != len(self.names):
                raise ValueError(key + ' 维度异常')
            fields[key] = vec
        if not fields:
            raise ValueError('缺少关节反馈')
        for part, ids in self.parts.items():
            values = {k: v[ids] for k, v in fields.items()}
            self.writer.append(
                '/observation/joint_state/' + part,
                self.states[part],
                values,
                {k: np.isfinite(v) for k, v in values.items()},
                stamp,
                source_ns,
            )
        self.count += 1

    def pose(self, side, kind, position, wxyz, stamp, source_ns):
        part = side + '_arm'
        reference = side + '_gripper_base_link'
        frame = reference if kind == 'flange' else side + '_pad_midpoint'
        pos, ori = (
            np.asarray(position, np.float32).reshape(3),
            np.roll(np.asarray(wxyz, np.float32).reshape(4), -1),
        )
        valid = np.isfinite(pos).all() and abs(np.linalg.norm(ori) - 1) < 1e-4
        definition = dict(
            source='PhysX link transforms',
            source_clock=SIM_CLOCK,
            fields=[
                field('position', ['x', 'y', 'z'], ['m'] * 3, 'world', frame),
                field('orientation', ['qx', 'qy', 'qz', 'qw'], ['1'] * 4, 'world', frame),
            ],
        )
        calibration = None
        if kind == 'tcp':
            # 指垫中点随开口改变。保留仿真推导值，未知工具变换不算有效 TCP。
            definition.update(
                derivation='mean of both pad link origins; orientation of gripper base',
                source_paths=[
                    f'/observation/end_effector/{part}/flange',
                    *[
                        self.link_paths[f'{side}_gripper_{finger}_pad_link']
                        for finger in ('left', 'right')
                        if f'{side}_gripper_{finger}_pad_link' in self.link_paths
                    ],
                ],
            )
            calibration = dict(
                status='unknown', tool_id=None, flange_frame=reference, tcp_frame=frame, flange_T_tcp=None
            )
            valid = False
        self.writer.append(
            f'/observation/end_effector/{part}/{kind}',
            definition,
            dict(position=pos, orientation=ori),
            dict(pose=valid),
            stamp,
            source_ns,
            calibration,
        )

    def measured_gap(self, side, width, stamp, source_ns):
        name = side + '_gripper_width'
        definition = dict(
            source='PhysX pad poses and collision support points',
            source_clock=SIM_CLOCK,
            derivation='project the two pad collision surfaces onto the measured jaw axis; mm to m',
            source_paths=[
                self.link_paths[f'{side}_gripper_{finger}_pad_link']
                for finger in ('left', 'right')
                if f'{side}_gripper_{finger}_pad_link' in self.link_paths
            ],
            fields=[field('width', [name], ['m'])],
        )
        # 轻微穿入时保留原始有符号读数并置无效，不将它当作负开口。
        self.writer.append(
            '/observation/gripper/' + side,
            definition,
            {'width': np.array([width], np.float32)},
            {'width': [np.isfinite(width) and width >= 0]},
            stamp,
            source_ns,
        )

    def image(self, path, rgb, stamp, source_ns=-1, calibration=None, source_clock='unknown'):
        good = rgb.size > 0 and rgb.mean() > 2
        if not good:
            self.problem('相机图像全黑或近黑：' + path)
        self.writer.rgb(
            self.roles[path],
            rgb,
            stamp,
            source_ns,
            path,
            source_clock,
            calibration or camera_calibration(path),
            good,
        )
        self.image_count += 1
        self.camera_counts[path] += 1

    def _sample_state(self, source_ns):
        art = self.executor.articulation
        if art is not self.articulation or list(art.dof_names) != self.names:
            raise ValueError('回合内关节名称或顺序发生变化')
        q = art.get_joint_positions()

        def optional(obj, name):
            getter = getattr(obj, name, None)
            if callable(getter):
                return getter()

        try:
            qd = optional(art, 'get_joint_velocities')
        except Exception as error:
            qd = None
            self.problem('关节速度读取失败: ' + str(error))
        try:
            effort = optional(art, 'get_measured_joint_efforts')
        except (AttributeError, NotImplementedError):
            effort = None
        except Exception as error:
            self.problem('关节力矩读取失败: ' + str(error))
            effort = None
        stamp = self.writer.now()
        self.feedback(q, qd, effort, stamp, source_ns)
        table = optional(self.executor, '_link_pose_table') or {}
        pose_stamp = self.writer.now()
        for side in ('left', 'right'):
            flange = table.get(side + '_gripper_base_link')
            if flange is None:
                continue
            self.pose(side, 'flange', *flange, pose_stamp, source_ns)
            pads = [table.get(side + '_gripper_' + finger + '_pad_link') for finger in ('left', 'right')]
            if all(p is not None for p in pads):
                self.pose(
                    side, 'tcp', np.mean([p[0] for p in pads], axis=0), flange[1], pose_stamp, source_ns
                )
                keys = [side + '_gripper_' + finger + '_pad_link' for finger in ('left', 'right')]
                if all(k in self.pad_support for k in keys):
                    from scipy.spatial.transform import Rotation

                    jaw = np.subtract(pads[1][0], pads[0][0])
                    length = np.linalg.norm(jaw)
                    width = np.nan
                    if length > 1e-9:
                        jaw /= length
                        projections = [
                            self.pad_support[k] @ Rotation.from_quat(np.roll(p[1], -1)).inv().apply(jaw)
                            + np.dot(p[0], jaw)
                            for k, p in zip(keys, pads)
                        ]
                        width = projections[1].min() - projections[0].max()
                    self.measured_gap(side, width, pose_stamp, source_ns)
        # 根位姿与驱动寄存器读回属于运行诊断，不进入绝对下发动作接口。
        view = getattr(art, '_physics_view', None)
        diagnostic = dict(source_timestamp_ns=source_ns, joint_names=self.names, phase=self.phase)
        for obj, method in (
            (art, 'get_world_poses'),
            (view, 'get_dof_position_targets'),
            (view, 'get_dof_velocity_targets'),
        ):
            try:
                diagnostic[method] = optional(obj, method)
            except Exception as error:
                diagnostic[method + '_error'] = str(error)
        self.diagnostic('physics_readback', diagnostic)

    def sample(self, phase=None, rendered=False):
        if not self.started or self.finished:
            return False
        previous = self.count
        try:
            now = float(self.executor.world.current_time)
            if not math.isfinite(now) or now < 0:
                raise ValueError('仿真时间无效')
            if self.last_time is not None and now < self.last_time:
                self.problem('仿真源时间倒退')
                self.last_sample_time = self.last_image_time = None
            self.last_time = now
            self.set_phase(phase)
            if self.last_sample_time is None or now - self.last_sample_time >= self.period - 1e-9:
                self.last_sample_time = now
                try:
                    self._sample_state(round(now * SECOND))
                except Exception as error:
                    self.problem('状态采集失败: ' + str(error), lost=1, write=isinstance(error, OSError))
            if rendered and (
                self.last_image_time is None or now - self.last_image_time >= self.period - 1e-9
            ):
                self.last_image_time = now
                for path in self.camera_paths:
                    try:
                        camera = self.executor._cameras[path]
                        rgba = np.asarray(camera.get_rgba())
                        stamp = self.writer.now()
                        if rgba.ndim != 3 or rgba.shape[-1] not in (3, 4):
                            raise ValueError('RGB 形状无效')
                        self.image(path, rgba[:, :, :3], stamp)
                        getter = getattr(camera, 'get_current_frame', None)
                        if callable(getter):
                            frame = getter()
                            if isinstance(frame, dict):
                                self.diagnostic(
                                    'renderer_readback',
                                    dict(
                                        camera=path,
                                        read_sim_time=now,
                                        exposure_verified=False,
                                        **{
                                            k: frame[k]
                                            for k in ('rendering_frame', 'rendering_time')
                                            if k in frame
                                        },
                                    ),
                                    stamp=stamp,
                                )
                    except Exception as error:
                        self.problem(
                            '相机采集失败 ' + path + ': ' + str(error),
                            lost=1,
                            write=isinstance(error, OSError),
                        )
        except Exception as error:
            self.problem('采集失败: ' + str(error))
        return self.count > previous

    def finish(self, status, result=None, *, end_ns=None, assets=()):
        if not self.started or self.finished:
            raise RuntimeError('回合未开始或已经结束')
        if status not in ('completed', 'failed', 'interrupted'):
            raise ValueError('无效结束状态')
        duration = self.writer.now() if end_ns is None else end_ns
        self.finished = True
        result = result if isinstance(result, dict) else {}
        outcome = 'unknown'
        if result.get('task_outcome') != 'unlabeled' and status != 'interrupted':
            flags = [result[k] for k in ('success', 'pass') if type(result.get(k)) is bool]
            if flags:
                outcome = 'success' if all(flags) and status == 'completed' else 'failure'
        if not self.count:
            self.problem('未采集到状态样本')
        for path, count in self.camera_counts.items():
            if not count:
                self.problem('没有采集到相机图像：' + path)
        summary = dict(
            schema_id=SCHEMA,
            schema_version=VERSION,
            action_id=self.action_id,
            status=status,
            action_success={'success': True, 'failure': False, 'unknown': None}[outcome],
            errors=self.errors,
            sample_count=self.count,
            image_count=self.image_count,
            camera_frame_counts=self.camera_counts,
            training_ready=False,
            result=result,
            episode_id=self.ep,
        )
        try:
            self.diagnostic('task_result', dict(status=status, result=result), stamp=duration)
            if self.diag is not None:
                self.diag.close()
                assets = [*assets, (Path(self.diag.name), 'route_manager_diagnostics')]
            reason = {
                'completed': 'operator_save',
                'failed': 'controller_failure',
                'interrupted': 'operator_stop',
            }[status]
            summary.update(
                self.writer.seal(
                    duration, outcome, 'write_error' if self.writer.write_errors else reason, assets=assets
                )
            )
            summary['recording_status'] = 'failed' if self.errors else 'completed'
        except Exception as error:
            self.problem('封存失败: ' + str(error))
            self.writer.close()
            summary.update(
                recording_status='failed', quality_status='INVALID', partial_path=str(self.writer.tx.partial)
            )
        return summary

    def discard(self):
        if not self.started or self.finished:
            raise RuntimeError('回合未开始或已经结束')
        if self.diag is not None:
            self.diag.close()
        self.writer.discard()
        self.finished = True

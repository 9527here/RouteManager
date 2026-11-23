"""工作站人形数采界面的状态与主线程执行适配。"""
from pathlib import Path


MODE_LABELS = {'bench': '固定底盘阀门台架', 'cabinet': '固定底盘动力柜台架',
               'mobile': '行走工作场景'}


def _resolve(action_id):
    try:
        from .verified_human_actions import resolve
    except ImportError:
        from verified_human_actions import resolve
    return resolve(action_id)


def collection_view(executor):
    """只读 Python 状态，供渲染回调显示；不得在这里触碰物理对象。"""
    runner = getattr(executor, '_human_collection_runner', None)
    if runner is None:
        return {'text': '未开始采集', 'episode_dir': '', 'busy': False}
    state = runner.status()
    status = state.get('status', 'idle')
    episode = state.get('episode_path') or state.get('episode_dir', '')
    if status == 'recording':
        recorder = runner.recorder
        errors = list(getattr(recorder, 'errors', ()))
        if errors:
            text = '采集异常，动作仍在执行：' + str(errors[0])
        else:
            text = '正在采集：状态 {} 帧，图像 {} 帧'.format(
                getattr(recorder, 'count', 0), getattr(recorder, 'image_count', 0))
            station = getattr(executor, '_l3_station', None)
            detail = getattr(station, '_status', '') if state.get('action_id') == 'l3_green' else ''
            if detail:
                text += '\n' + str(detail)
        return {'text': text, 'episode_dir': episode, 'busy': True}
    if status == 'idle':
        return {'text': '未开始采集', 'episode_dir': '', 'busy': False}
    recording = state.get('recording') or {}
    if status == 'completed' and recording.get('recording_status') == 'completed' and recording.get('action_success') is True:
        text = '采集完成：状态 {} 帧，图像 {} 帧'.format(recording.get('sample_count', 0), recording.get('image_count', 0))
    elif status == 'interrupted':
        errors = recording.get('errors') or []
        text = ('已停止：' + str(errors[0])) if errors else '已停止，已保存中断结果'
    else:
        errors = recording.get('errors') or []
        result = state.get('result') or {}
        reason = errors[0] if errors else result.get('error', '')
        text = '采集未完成' + ('：' + str(reason) if reason else '')
    return {'text': text, 'episode_dir': episode, 'busy': False}


def _check_stopped(executor, expected_epoch):
    if getattr(executor, '_workcell_stop_epoch', 0) != expected_epoch:
        raise InterruptedError('用户已停止，采集没有启动')


def run_collection(executor, config):
    """由 HTTP 任务在仿真主线程调用；不在界面更新回调里调用。"""
    import numpy as np

    row = _resolve(config['action_id'])
    expected_epoch = config['stop_epoch']
    _check_stopped(executor, expected_epoch)
    if getattr(executor, '_workcell_mode', None) != row['mode']:
        raise RuntimeError('请先切换至' + MODE_LABELS[row['mode']] + '；切换会恢复场景初态')
    runner = getattr(executor, '_human_collection_runner', None)
    if runner is not None and runner.recorder is not None:
        raise RuntimeError('已有采集进行中')
    if getattr(executor, '_workcell_human_executing', False) or getattr(executor, '_base_cmd', None) is not None:
        raise RuntimeError('请先等待或停止当前动作')
    station = getattr(executor, '_l3_station', None)
    if station is not None and (getattr(station, '_robot_busy', False) or getattr(station, 'queue', None)
                                or getattr(station, '_legacy_job', None) or station._approach_busy()):
        raise RuntimeError('请先等待或停止当前动作')
    # 先拒绝无效随机化，避免相机预热推进物理后才发现背景不存在。
    options = config.get('genie')
    if options and 'background_source' in options:
        from scripts.collection_randomization import validate_before_capture
        options = validate_before_capture(executor, options)
    cameras = []
    if config.get('rgb'):
        path = (options or {}).get('camera_path') or '/OmniverseKit_Persp'
        executor.register_collection_camera(path)
        camera = executor._cameras[path]
        # RTX 相机在暂停状态仅 app.update 不会出帧；保持现有驱动目标，
        # 在主线程先走有界物理步预热，退出时恢复原先暂停状态。
        ready = False
        was_playing = executor.world.is_playing()
        if not was_playing:
            executor.world.play()
        try:
            for _ in range(240):
                _check_stopped(executor, expected_epoch)
                executor.step(render=True)
                _check_stopped(executor, expected_epoch)
                if getattr(executor, '_physics_view_fault', None):
                    raise RuntimeError(executor._physics_view_fault)
                try:
                    image = np.asarray(camera.get_rgba())
                except RuntimeError:
                    continue
                if image.ndim == 3 and image.shape[2] in (3, 4) and image.size and float(image[:, :, :3].mean()) > 2.:
                    ready = True
                    break
        finally:
            if not was_playing:
                executor.world.pause()
        if not ready:
            raise RuntimeError('相机画面尚未准备好，请检查场景视角后重试')
        cameras.append(path)
    _check_stopped(executor, expected_epoch)
    root = str(Path(config['output_root']).expanduser())
    parameters = {'output_root': root, 'camera_paths': cameras}
    if options:
        parameters['genie'] = options
    return executor.collect_verified_human_action(row['id'], **parameters)

"""在采集插件内编辑随机化选项；界面回调只操作普通设置。"""
from scripts.collection_randomization import normalize, settings


def build(executor, ui, submit=None):
    from scripts.factory_backgrounds import catalog
    factory_ids = ['random']+[row['id'] for row in catalog()]
    factory_labels = ['按种子随机切换']+[row['label'] for row in catalog()]
    floor_ids=['random','concrete','epoxy','tiles','marked']
    floor_labels=['按种子随机地面','混凝土地坪','环氧地坪','工业地砖','通道标线地坪']
    saved = settings(executor)
    try:
        import json
        from pathlib import Path
        cached=json.loads((Path(__file__).resolve().parents[1]/'outputs/view_randomization/nvidia_factories/assets/manifest.json').read_text())
        asset_count=len(cached['parts'])
    except (OSError,ValueError,KeyError):asset_count=0
    syncing = [False]
    last_synced = [saved.copy()]
    with ui.HStack(height=32):
        def preview(new_seed):
            import secrets
            try:
                if new_seed:
                    seed.model.set_value(str(secrets.randbits(32)))
                options = snapshot()
                options['enabled'] = True
                options = normalize(options)
                options['stop_epoch'] = getattr(executor, '_workcell_stop_epoch', 0)
                if submit:
                    submit('view_randomize', options)
            except ValueError as error:
                status.text = str(error)
        random_preview = ui.Button('随机背景／光照预览', clicked_fn=lambda: preview(True))
        seed_preview = ui.Button('按当前种子预览', clicked_fn=lambda: preview(False))
        restore_preview = ui.Button('恢复外观', clicked_fn=lambda: submit and submit('view_restore',
            {'stop_epoch': getattr(executor, '_workcell_stop_epoch', 0)}))
    with ui.HStack(height=28):
        enabled = ui.CheckBox(width=24)
        enabled.model.set_value(saved['enabled'])
        ui.Label('采集前启用视觉域随机化')
    with ui.CollapsableFrame('随机化设置（采集视野／背景／光照）', collapsed=True):
        with ui.VStack(spacing=3):
            ui.Label('已缓存 {} 类NVIDIA资产；{}种场景／4种地面'.format(asset_count,len(factory_ids)-1),height=22)
            with ui.HStack(height=28):
                lights = ui.CheckBox(width=24)
                lights.model.set_value(saved['lights'])
                ui.Label('顶部工厂灯组：较亮照明／小幅色温变化')
            with ui.HStack(height=28):
                background = ui.CheckBox(width=24)
                background.model.set_value(saved.get('background', True))
                ui.Label('NVIDIA 网格厂房（机器人与操作目标保持）')
            with ui.HStack(height=28):
                ui.Label('工厂场景', width=95)
                factory = ui.ComboBox(factory_ids.index(saved.get('factory_id', 'random')),
                                      *factory_labels)
            with ui.HStack(height=28):
                surface = ui.CheckBox(width=24)
                surface.model.set_value(saved.get('surface_materials', False))
                ui.Label('随机地面材质与纹理')
            with ui.HStack(height=28):
                ui.Label('地面样式',width=95)
                floor=ui.ComboBox(floor_ids.index(saved.get('floor_style','random')),*floor_labels)
            with ui.HStack(height=28):
                ui.Label('采集相机', width=95)
                camera = ui.StringField()
                camera.model.set_value(saved.get('camera_path', '/OmniverseKit_Persp'))
            with ui.HStack(height=28):
                ui.Label('本次种子', width=95)
                seed = ui.StringField()
                seed.model.set_value(str(saved['seed']))
            with ui.HStack(height=28):
                advance = ui.CheckBox(width=24)
                advance.model.set_value(saved.get('advance_seed', False))
                ui.Label('提交采集后，下一次种子加 1')
            ui.Label('种子控制NVIDIA设备组合、布局和地面；顶部灯组向下照明。仅影响背景，机器人与任务目标保持。先暂停再预览。',
                     height=56, word_wrap=True)
    status = ui.Label('', height=38, word_wrap=True)

    def snapshot():
        return normalize({'enabled': enabled.model.get_value_as_bool(),
            'lights': lights.model.get_value_as_bool(), 'layout': False,
            'background': background.model.get_value_as_bool(), 'visible_only': True, 'view_version': 1,
            'factory_enabled': True, 'factory_version': 1, 'mesh_factory_version': 1,
            'factory_variety_version': 2,
            'factory_id': factory_ids[factory.model.get_item_value_model().get_value_as_int()],
            'surface_materials': surface.model.get_value_as_bool(),
            'floor_style':floor_ids[floor.model.get_item_value_model().get_value_as_int()],
            'camera_path': camera.model.get_value_as_string().strip(),
            'seed': seed.model.get_value_as_string(),
            'background_source': 'auto',
            'advance_seed': advance.model.get_value_as_bool()})

    def save(*_):
        if syncing[0]:
            return
        try:
            executor._genie_ui_settings = snapshot()
        except ValueError as error:
            status.text = str(error)

    for model in (enabled.model, lights.model, background.model, surface.model, camera.model, seed.model, advance.model):
        model.add_value_changed_fn(save)
    factory.model.add_item_changed_fn(save)
    floor.model.add_item_changed_fn(save)

    def update(busy):
        current = settings(executor)
        syncing[0] = True
        try:
            # 种子文本保留正在编辑的值；只有外部推进种子时才主动改写。
            for widget, key in ((enabled, 'enabled'), (lights, 'lights'), (background, 'background'),
                                (surface, 'surface_materials'), (advance, 'advance_seed')):
                if widget.model.get_value_as_bool() != current[key]:
                    widget.model.set_value(current[key])
            if current['seed'] != last_synced[0]['seed']:
                seed.model.set_value(str(current['seed']))
            if current.get('camera_path') != last_synced[0].get('camera_path'):
                camera.model.set_value(current.get('camera_path', '/OmniverseKit_Persp'))
            if current.get('factory_id') != last_synced[0].get('factory_id'):
                factory.model.get_item_value_model().set_value(factory_ids.index(current.get('factory_id', 'random')))
            if current.get('floor_style')!=last_synced[0].get('floor_style'):
                floor.model.get_item_value_model().set_value(floor_ids.index(current.get('floor_style','random')))
            last_synced[0] = current.copy()
        finally:
            syncing[0] = False
        enabled.enabled = not busy
        for widget in (lights, background, surface, factory, floor, camera, seed):
            widget.enabled = not busy
        advance.enabled = not busy and current['enabled']
        for widget in (random_preview, seed_preview, restore_preview):
            widget.enabled = not busy
        try:
            options = snapshot()
        except ValueError as error:
            status.text = str(error)
            return
        record = getattr(executor, '_collection_view_last_record', None)
        command = getattr(executor, '_view_randomization_status', None)
        if command:
            try:
                import json
                from pathlib import Path
                result = json.loads(Path(command).read_text())
                if result.get('running') or result.get('ok') is False:
                    status.text = result.get('message', '正在预览')
                    return
            except (OSError, ValueError):
                pass
        scene = (record or {}).get('factory_background') or {}
        if scene and not busy:
            try:
                import omni.usd
                from scripts.view_randomization import camera_info, same_camera
                actual = camera_info(omni.usd.get_context().get_stage(), options['camera_path'])
                if not same_camera(record['camera'], actual):
                    status.text = '视角已改变，请重新预览工厂背景以刷新裁剪，再开始采集。'
                    return
            except ValueError as error:
                status.text = str(error)
                return
        floor_names={'concrete':'混凝土','epoxy':'环氧','tiles':'地砖','marked':'标线'}
        actual_floor=next((r.get('floor_style') for r in (record or {}).get('background_materials',[]) if r.get('floor_style')),None)
        status.text = ('预览种子 {}；{}；地面{}；顶部灯{}盏'.format(record['seed'],
            scene.get('scene', {}).get('label', '背景表面 '+str(len(record.get('background_materials', [])))+' 处'),
            floor_names.get(actual_floor,'未变化'),sum(x.get('type')=='RectLight' for x in record.get('lights', []))) if record else
            '输入种子复现，或点击随机预览；仅预览时不会采集或驱动机器人。')

    def next_seed(value):
        seed.model.set_value(str(value))

    return {'enabled': enabled, 'lights': lights, 'background': background, 'camera': camera, 'seed': seed,
            'factory': factory, 'surface': surface,'floor':floor,
            'random_preview': random_preview, 'seed_preview': seed_preview, 'restore_preview': restore_preview,
            'advance': advance, 'status': status,
            'snapshot': snapshot, 'update': update, 'next_seed': next_seed}

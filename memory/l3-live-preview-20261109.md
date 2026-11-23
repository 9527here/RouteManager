# Isaac Lab 批采实时画面（2026-11-09）

## 需求与范围

用户要求直接在GUI看多个环境同时采集。已有批采是独立6.2/Lab3无头进程；保留当前RouteManager场景/机器人，不把采集场景导入桌面。仍为L3 `fixture_effort`，不是并行人形接触。

## 接入

- `collect_l3_isaaclab.py --preview`：默认CLI关闭；GUI新增“显示多环境实时画面”并默认勾选，与“保存彩色图像/--rgb”独立。GUI有“查看实时画面”重开窗口。
- `l3_live_preview.py`：仅预览时用Replicator固定前4路480×360 RGB，按真实`env_origins`放在工位前0.85米、look-at；源RGB已启用时复用Lab相机。约4Hz合成四宫格，原子发布JPEG及包含hash/任务/实际q与反馈/相机位置/物理时间的JSON。只保留最近3张监看图，不自动写训练RGB。
- GUI `ByteImageProvider.set_data_array(np.frombuffer(...,np.uint8),size,strict=True)`显示，主线程app更新事件轮询。单独关闭窗口不停止采集，重开可继续看；新批次清空旧图；结束明确标最后一帧。预览与停止回调不调用桌面World.play/step/reset。
- 渲染前后检查`sim.get_physics_step_count()`相等，保证监看渲染不增加采样物理步；模拟时间用`get_physics_step_count()*get_physics_dt()`。

## 实际踩坑

1. Lab3的SimulationContext没有`current_time`，应使用上述公开方法。首试失败保留`采集_20261109_172215_188079`及launcher.log/partial数据，未用于验收。
2. Kit `ByteImageProvider.set_bytes_data`不能直接接受Python bytes，会报C++ cast错误。单像素初始化传int列表；连续RGB上传用`set_data_array`和严格尺寸检查。热建新源文件还需`importlib.invalidate_caches()`，否则Kit模块发现缓存会报ModuleNotFound；无须重启主场景。
3. 在8环境场景中仅给前4个env建立Lab CameraCfg会失败：SensorBase拿clone plan总数8，Camera视图只有4。不要改官方计数/伪造env数量。监看改为Lab Sensor之外的4个Replicator render products；CameraCfg仅作为启动配置扫描中的RTX渲染提示，不加入待实例化的scene。失败记录`采集_20261109_172525_535350`保留。
4. 无Kit可视化器时，`sim.render()`本身不泵Kit RTX，直接读Replicator annotator会反复得到第一张图。已遇到85帧只有1个不同图像hash（`seen_frames_stale.json`），此时数采反馈仍可通过，不能以此声称画面正常。`PreviewCameras.read_rgb`必须调用Lab官方`isaaclab_physx.renderers.isaac_rtx_renderer_utils.ensure_isaac_rtx_render_update(force=True)`；它同步Fabric、暂时禁用隐式物理更新、泵app并等待纹理。修后实测130帧130个不同hash，截图中0°/90°/−45°旋钮外观与q一致。旧静帧试验数据及证据不删（`stale_preview_*`）。

## 验收证据

集中在`outputs/l3_live_preview_20261109/`，原桌面PID894792保持。

- 最终固定4路监看：`采集_20261109_173132_782898`，4环境旋钮15/15，495状态/0训练RGB，34.19秒；`final_validation.json`完整性/行为均pass，130帧真实变化，`final_live_sample.jpg/json`为四格不同角度的同帧数据。
- 预览+训练RGB：`采集_20261109_172757_713004`，2环境按钮8/8、224状态/224RGB；`rgb_validation.json`独立读回全部通过。
- 8环境/4路监看及真实窗口停止：`采集_20261109_172654_829331`保存8个被中断回合、48状态；`scale_cancel_validation.json`完整性pass，行为false/cancelled=true符合停止语义。此项验证相机数量/布局与停止；最终渲染刷新修正后的动态验收使用上面的4环境完整批次。
- 真正app更新事件中点击开始/停止/关闭后重开Widget，13组原生状态及回调期间物理时间保持，World.play=0，原场景模式仍manipulation。`final_ui.json`确认GUI图像provider有效、窗口可见、明确显示完成最后一帧。原用户4环境/按钮10回合/无RGB/输出父目录已恢复；预览默认开。
- 22项相关回归通过（新4项帧交换/尺寸/hash/有限缓存测试，原进度/队列/模式/接触契约）；README和TODO同步，代码仍为本机未提交研发。

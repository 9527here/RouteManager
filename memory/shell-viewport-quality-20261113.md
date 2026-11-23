# 外壳预览视口改高清（2026-11-13）

用户反馈Isaac Sim视窗分辨率低，要求提高。现场读取当前自由视角`/OmniverseKit_Persp`仅640×480、fill_frame=false、DLSS execMode=0（性能档）；旧面板将视口分辨率直接绑定Sensor的640预览，并在预算/出线近景切换时重置到960。

已将`scripts/mount_shell_cameras.py`的总览、相机切换和预览预算改为独立1920宽：普通视图1920×1080，640×400相机对应1920×1200，右腕640×480对应1920×1440保持4:3。`add_ctag_glands.py`、`ctag_metal_lookdev.py`近景同步1920×1440；切镜头不再退回低分辨率。DLSS设为质量档execMode=2，保留30FPS预算与Sensor按需策略。向IAppWindow.resize请求1920×1080，已最大化窗口实际回报2474×1376（显示器2560×1440），不把旧app/window初始配置1440×900当作当前实际客户区。

所有11相机内外参/局部挂载逐项相同，10个Sensor产品分辨率保持，右腕实测标定imageSize仍640×480。当前原生物理view有效，Sensor常更0，保留用户当前自由视角。未导出USD。

证据`outputs/viewport_quality_20261113/before.json`、`applied.json`及`viewport_1920.png`。实际视口截图核对1920×1080、约1.70MB，视觉已检查。capture.wait_for_result返回后磁盘PNG可稍晚落盘，遇到瞬时FileNotFound先检查写入是否完成，不要立刻重建摄像机。

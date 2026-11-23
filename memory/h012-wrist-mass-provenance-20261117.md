# 腕部0.20976kg来源与新版差异（2026-11-17）

用户询问截图中组合腕部质量是否由agent计算。重新直接解析原文件：URDF20261112/urdf/URDF20261112.urdf的Y6、Z6均声明mass=0.20976kg（行687、1088），并附原质心/惯性。当前装配和单臂沿用这份旧值，未按网格体积或密度估质量。scripts/build_h012_official_assembly.py:164的apply_custom_wrist_mass只读取原USD质量，把COM/惯性主轴换到官方法兰坐标；质量不因坐标转换变化。官方6FB-V裸link_6为0.14434kg（URDF行344）。

关键纠正：此前assembly:massSource和说明把旧值确定描述为“CAD aggregate of custom wrist shell/camera/flange”过于肯定。URDF没有拆分BOM/称重记录，不能确认质量包括哪些相机/腕壳/法兰零件，更不能把差值0.06542kg当作D435实重。

新URDF20261116/URDF/urdf/URDF.urdf的Y6=0.401798326786822kg、Z6=0.401798440800781kg，同样在行687/1088，质心与惯性也已变化。当前包尚未采用这组末端物性；11-16用于雷达/结构核对不表示所有新物性已替换。应向结构方核对两版该link的组成、质量/惯量来源及坐标定义，再决定聚合替换或拆分；未擅自更新USD质量，未把0.4018或旧0.20976称作实测值。

## 后续更新

以上是旧包历史溯源。后续已按用户最终指定口径更新为官方裸J6加11-16 CAD附件，约0.546138kg；其余臂段回归官方，夹爪独立。当前交付及验证见[h012-official-arm-cad-attachments-mass-20261117.md](h012-official-arm-cad-attachments-mass-20261117.md)。

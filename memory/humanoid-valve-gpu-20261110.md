# GPU PhysX与CUDA批量人形阀门控制（2026-11-10）

## 用户范围与结论

用户要求把物理和控制迁入GPU批量执行，保留真实接触、独立视觉随机化、实时画面，再和单环境比较。GPU入口已实现和独立验收；但本机4环境GPU仍慢于CPU，不能宣称GPU标签带来加速。GUI默认保留更快CPU，勾选“GPU物理＋GPU批量控制”才明确启动CUDA；不静默回退。固定台架阀门1，每环境1回合、1～4环境。

证据根`outputs/humanoid_valve_gpu_20261110/`，入口`comparison.json/datasets.json/final_verification.json`。所有中间失败与停止产物保留，训练图像只取catalog中的accepted_gpu_dataset。

## 实现与边界

- 同一个Lab进程/物理时钟，`--device cuda:0 --controller gpu`。实际读回`enableGPUDynamics=true`、`broadphase=GPU`、关节/目标/接触缓冲全`cuda:0`；一个批量ArticulationView，目标矩阵N×50，每物理步一次批量位置及速度目标写入。世界固定台架、96碰撞形状、源机器人/阀门、增益、力/速度上限、质量/惯量/摩擦/限位保留。
- `humanoid_valve_gpu_ik.py`融合Warp CUDA内核，每环境一个线程执行准确URDF FK、TCP解析雅可比和6轴DLS；不用PhysX绕质心的雅可比。独立URDF有限差分与融合求解测试通过，toy FK位置误差约6.7e-8米。
- `humanoid_valve_gpu_runtime.py`：GPU生成pre/descent/turn/retreat完整目标表，动前以原CPU全身几何做完整扫掠，执行已验轨迹并240Hz保留实际全身几何/接触/滑移/驻车门控。接触开合用240Hz闭环；其余60Hz控制表插值到240Hz。完整几何审计与落盘仍在CPU，所以不是纯GPU端到端流程。
- `humanoid_valve_gpu_views.py`：原生Torch CUDA视图、同tick合并读取及CPU审计适配。机器人刚体位姿从批量ArticulationView读，独立阀门刚体才用RigidBodyView；不要用含61个关节链连杆的通用RigidBodyView反复取GPU姿态。USDRT视觉桥的缓存必须在渲染前/后都清除，防止缓存掩盖隐式物理推进。
- CUDA RigidContactView以N个轮盘sensor过滤各自61个机器人身体，`get_normal_contact_data(dt=1)`直接读标量法向冲量Ns、接触计数及分离/穿深；按pair求和，正冲量才承载。显式检查每对128点及总容量/起始索引，不允许截断后冒充无接触。sensor轮盘有API即可，filter身体无需全启CPU接触事件；保留源轮盘/双指垫API。
- GPU PhysX不支持CCD，显式禁用并写入数据；240Hz离散接触/穿透/退出另行验收，不能说与CPU后端完全等价。GPU Tensor后端没有kinematic-target setter，固定Mount只在reset恢复pose并用实际反馈验证，不在运行中改夹具或轮盘状态。
- 独立背景/地坪/9盏顶部灯、种子复现、lightLink/shadowLink、单个平铺渲染产品和原生位姿可视同步沿用上一轮。可临时暂停原桌面视口渲染、保留原物理与四宫格，结束恢复。原桌面是CPU物理且timeline仍播放；没有停止或重置原场景。

## GPU接触差异与失败教训

最初GPU能真实夹持转90°，但快开给零驱动轮盘留下反向角速度，退出后83°左右，严格判失败。无驱动轮盘不能通过写角度、加驱动、改摩擦或焊夹爪修结果。

最终GPU闭爪完成既有0.5mm总squeeze边界，再通过逐物理步MechanicalHold：双侧连续正承载、全部手指关节与两指垫实际运动、漂移及0.15秒dwell共同判断，不能用四步平均掩盖振荡。开爪先在受载时按既有慢速预算卸载；单指仍承载时读取实际阀轴有符号角速度，积分估计开爪切向速度并由手臂反向补偿，脱离后恢复1000刻度/秒快开；实际全开、leader停稳、双指接触计数清零后才能退。

**contact offset中的接触点可在法向冲量为零后继续存在。** 制动控制只能用正冲量，不能把counts>0当成还在承载，否则会开合循环不收敛。最终脱离判据仍看counts，不能把无承载改标为已脱离。`gpu_release_trace.json`保存原始角速度→反向速度/角度目标→实际冲量数据。

历史：run01/02/03/05为退出漂移失败，run04源文件热开发时导入失败，run06取消未收敛卸载，run07超时，run08补偿过强产生正向漂移；run09/10真实成功，run11相对运动距离证书虽精确影子校验全通过但更慢，最终禁用预测证书；run12完整轨迹预检后成功。上述均不是最终训练批。

## 最终重复对照与验收

RTX A5000 24GB / i7-14650HX，原桌面PID894792保留，视口渲染暂停但桌面CPU物理仍播放，所有配置独立随机化/RGB/预览开启、240Hz物理、每路480×360 RGB30Hz，各2次顺序测量。不是独占机器基准；CUDA事件仅计IK，不是GPU帧延迟。

| 模式 | 1环境×1回合运行均值 | 4环境共4回合运行均值 | 4环境合格回合/分钟 |
|---|---:|---:|---:|
| CPU | 14.789秒 | 55.700秒 | 4.309 |
| GPU | 34.828秒 | 73.769秒 | 3.253 |

GPU4对GPU1吞吐1.888倍；对CPU4吞吐低24.49%。CUDA IK计算约0.1秒/批，GPU物理/同步约19秒，完整几何审计与成像为其余主要开销。不能把GPU模式或相对GPU单环境的并行收益误写为绝对优于CPU。本机4环境推荐CPU，更大规模和GPU几何查询未验。

最终GPU训练批`gui_runs/人形阀门_20261110_121509_334949`：真实GUI按钮启动，4/4退出后实际88.6543/89.2326/89.0905/88.2234°，每套1041状态/130RGB，共4164/520。4环境全场397/每机96碰撞体；原始接触、全开接近、承载、退出、时间/图像/物理指垫及独立视觉随机化均通过。`validate_humanoid_valve_gpu.py`核对真实GPU标志/缓冲/下发计数/逐步夹稳/四段完整预检，并从HDF5原生全身位姿做独立CPU Coal精确几何复核（stride8，关闭全部距离下界缓存）。

停止批`stop_runs/人形阀门_20261110_122045_838675`：实际四套均承载转动时点击监看窗口停止Widget，4个中断回合各507状态/63RGB，共2028/252；cancelled=true、success=false，STOP保留；标准allow-interrupted、视觉和GPU/独立几何校验通过，无自动恢复。

GUI开始/停止/重开5组报告：13组原生状态/参数与回调物理时钟保持，World.play调用0；最终原视口恢复true、GPU默认checkbox false，显示合格GPU批次最后一帧。`final_gui.png`及`gui_finish.json`。相关141项离线回归通过（GPU6、人形11、原阀门108、预览/进度/工作站16），语法和diff检查通过。源码本机未提交/推送。

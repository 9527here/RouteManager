# SimReady 电控面板、示波器和柜体（2026-11-24）

H012 固定台架的 2.6 mm 有效按压阈值超出了 NVIDIA 仓库电控面板三枚按钮的原生行程。为新工位设阈值时应读取具体控件的关节限位。官方 fixture_switch_a01 的物理层中没有可动关节，名称相近的 equipment_powerOutlet_autoswitch_a01 有摇臂关节。

官方 nvidia/simready-assets 修订 99bb6c7c1247ff3a1f63e484996336e9e35b9cf8 的 warehouse_EF_electricPanel_a01 定义了三个直线关节，行程均约 0.436 mm。在独立 Isaac Sim 6.2 CPU PhysX 场景中启用 PhysX 变体、固定面板、关闭重力，并临时加线性驱动。240 Hz 下每阶段 120 步，同时从 0 指令到 −0.4 mm，再回到 0。三枚按钮刚体各移动 0.3998 mm，返回残差均为 0.00018 mm。此项验收覆盖机构驱动与反馈；H012 指垫接触和松手自回仍需另测。

示波器 testingTool_oscilloscope_a01 定义 21 枚直线按钮、6 枚无限位旋钮和一只可转提手。1 号按钮行程约 2.35 mm，其余 20 枚约 3 mm。另已核对消防墙面开关、柜门、抽屉、工具箱等共 17 项官方资产的物理层。文件含原始关节名、类型、限位、官方出处、物理层 SHA-256 及电控面板读回结果。[核验明细](../outputs/simready_controls_20261124/inventory.json)
## 在 Isaac Sim 6.2 里按描述搜索

项目菜单“仿真工具 → 中文资产搜索”可跨 NVIDIA SimReady 官方目录、智元 Genie 本机 USD 和 Oxford 三种操作机构按名称与中文关键词检索。SimScene 仍负责静态背景方案。使用 Isaac Sim 6.2 的 Kit 菜单回调与窗口控件实测“急停按钮”“纸箱”“带三个按钮的电控面板”，读回各次导入后的可视几何，确认原有物体仍在，撤销和重做均通过；电控面板读回三个直线关节。首次在线导入按固定修订下载所选资产，后续使用数据盘缓存。[逐项记录](../outputs/asset_search_acceptance_20261124/results.json)

旧插件漏索引 Genie 的 robot/，且 Kit 字符串框的程序赋值测试未覆盖输入法上屏。已索引智元 G1/G2 的五个入口，加入本地中英文语义检索与其他库候选。Linux 下点击搜索词或“中文输入”会打开 GTK 系统输入窗。此机的 Isaac 进程声明 fcitx5，实际桌面运行 Fcitx 4；输入子进程在这种情况下选用 XIM。独立 X11 与 Fcitx 4 会话的 Kit 窗口实测逐键输入 shiboqi、空格选词、回车，搜索框收到“示波器”。在 SimReady 搜 agibot 时可选看智元库的五项结果；在验证场景导入 G2_90d 后读回 53 个 USD 关节和 77 个几何 prim。按用途搜索也已通过。[拼音、跨库与语义检索验收](../outputs/asset_search_acceptance_20261124/ime/results.json)

在 Content 面板选择 NVIDIA 在线 SimReady 文件夹，右键选 AssetSearch here，向导的 Search Mode 选 AI Search，将自然语言填入 Phrase，再点 Search。本地普通文件夹使用文件索引。搜索框默认引擎是 File Search，也可手动切到 SimReady Search。扩展名为 omni.simready.content.browser。

2026-11-24 使用本机扩展附带的 simready.search 客户端及默认服务，分别发送“带三个按钮的电控面板”“带按钮和旋钮的示波器”和英文描述。当天语言解析接口返回 503，客户端自动改用短语检索。未限制目录的面板查询设置最多八项，返回四个传感器等候选，未命中目标。搜索结果的控件数量与类型仍需通过 USD 关节核验。本次没有在 GUI 中实际点击。

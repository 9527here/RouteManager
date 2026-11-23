# Genie／SimScene 场景与数采集成

适用：本机 Genie Sim 3.2 源码及资产、RouteManager 的 Isaac Sim 6.2 工作站。当前为本机研发功能。

## 已接入内容

| 环节 | 实现范围 |
|---|---|
| 自然语言描述 | 调用本机已登录的 Codex CLI，从候选资产中选择物体；模型在线运行，沿用账号可用权限和额度 |
| 场景生成 | 读取 Genie 资产索引，直接调用其 `LayoutGenerator` SAMPLE 布局、Scene Language DSL 和 USD 导出器 |
| 场景管理与编辑 | Genie 结果转为 SimScene 独立物体，保存版本、测量包络；支持在插件中修改物体位置并预览、应用 |
| 每回合随机化 | 已有场景光源的亮度、色温；背景物体的位置、朝向；独立种子，回合内固定 |
| 操作与记录 | 使用原有机器人真实接触执行器；`randomization.json` 记录随机值，`simscene.json` 记录方案版本、资产来源与实际世界变换；HDF5 保留元数据 |

这里的“生成物体”指从已有资产组合场景。新生成层目前为静态视觉背景；新操作机构、目标位置和物理参数随机化需要另行适配及接触验收。Isaac Lab 接触任务需依据实际任务源码单独适配。

## 插件操作

1. 在工作站选择采集动作，准备对应场景。
2. 点击 **Genie／SimScene 背景管理（可选）**，填写描述，例如“工业工位背景，一个纸箱和两个饮料瓶”，点击 **Codex 选择物体并生成**。
3. 打开 **SimScene 场景方案**，点击 **Genie 结果存入 SimScene**。名称可留空自动生成；也可输入已有方案名后点击 **读取并预览方案**。
4. 可选择物体并编辑世界位置，点击 **保存物体位置** 创建新版本。该操作只更新方案；暂停并结束当前动作后再 **应用 SimScene 方案**。修改已应用的方案后，先移除旧背景，再应用新版本。
5. 回到采集面板，选择 **SimScene 已附着背景**，勾选光照/布局随机化、设置种子，再点击 **开始采集**。仅随机光照可关闭物体布局项，无需生成背景。

同一已应用方案、同一种子可复现随机化参数；更换种子获得新变化。Codex 的资产选择结果以保存的方案为准，不能仅用种子复现一次新的模型调用。Genie 仍保留直接应用入口；应用 SimScene 方案时自动收起 Genie 直接背景，避免同批物体重复显示。

SimScene 检索入口只查询候选元数据；不会自动下载大型资产。选定的外部资源仍需检查依赖、许可和真实尺度，再通过现有 SimScene 资产工具接入。

## 命令行

```bash
python3 scripts/genie_bridge.py doctor
python3 scripts/genie_bridge.py generate --llm --seed 73 --count 3 \
  --prompt '工业工位背景，一个纸箱和两个饮料瓶'
# 将上一步输出的 plan_path 传入：
python3 scripts/genie_bridge.py apply --plan /生成目录/plan.json

# 已准备匹配工作站并应用背景后，按新种子采集一次：
python3 scripts/collect_human_episode.py run valve_1_positive \
  --randomize-lights --randomize-background --seed 74 --wait
```

GUI 的 RGB 选项会准备已有第三人称相机；以上 CLI 示例仅采状态，需要图像时沿用 `--camera` 指定已注册相机。Docker 编译器未就绪时执行 `python3 scripts/genie_bridge.py build`。Codex 沿用 `codex login`；也支持通过 `--llm-backend openai` 接 OpenAI 兼容接口，配置示例见 `assets/genie/llm.example.json`。

SimScene 入口由独立控制环境运行，不向 Isaac 环境安装依赖：

```bash
~/simscene/.controller-venv/bin/python scripts/simscene_bridge.py doctor
~/simscene/.controller-venv/bin/python scripts/simscene_bridge.py save-genie \
  --plan /生成目录/plan.json
~/simscene/.controller-venv/bin/python scripts/simscene_bridge.py preview \
  --scene-id 上一步返回的方案ID
```

其它部署通过 `ROUTE_MANAGER_SIMSCENE_PYTHON` 指定 SimScene 控制解释器。应用请求绑定预览版本、当前 stage 和会话，版本或会话变化时拒绝旧请求。

## 运行与验收边界

- 从 `geniesim3` 的挂载信息定位源码、资产，派生 CPU 编译镜像；原容器及资产只读使用，不启动其 Isaac Sim 5.1。
- 所有 USD/物理反馈操作在现有 6.2 主线程；GUI 只提交请求。背景剥离物理、相机和灯光，检查实际网格包络、机器人/机构隔离区及已有相机视锥。
- 随机化在会话层生效，写后校验实际值；原生关节、根位姿、目标、增益、限位、质量与惯量保持一致。参数范围为工程参考，未作硬件标定。
- 方案保存资产编号、资产索引 hash、源码 hash、Docker 镜像 ID、DSL、布局图及 USD；回合记录实际参数。图像曝光同步、相机标定和正式训练格式仍按原数采待办验收。

本机证据：Genie 基线位于 `outputs/genie/`；SimScene 联动位于 `outputs/genie_simscene_20261106/`。当前不据此推断其它任务或并行吞吐。

参考：[Codex 非交互调用官方说明](https://developers.openai.com/codex/noninteractive/)。第三方源码及资产沿用各自许可。

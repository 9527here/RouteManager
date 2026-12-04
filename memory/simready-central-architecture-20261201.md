# SimReady Central 资产库架构调查（2026-12-01）

用户希望了解 NVIDIA SimReady Central 的实现，供以后建设类似资产管理网站参考。本次核对了实际网页、Hugging Face 运行信息、公开 Docker 部署、前端构建产物、搜索接口和官方资产登记文档。本文记录可复用方法；尚未建设或部署新平台。

## 部署与 GPU 用途

现场查询 `https://huggingface.co/api/spaces/nvidia/simready-central` 返回 `stage=RUNNING`，当前与申请硬件均为 `rtx-pro-6000`，当前/申请副本数均为 1。Space 提交为 `77b1106994c4c10a736a08b6823650fd04d2bc12`；README 声明 `sdk: docker`、`app_port: 7860`、`hardware: rtx-pro-6000`。这表示应用使用带该 GPU 的服务器，资产原文件仍由存储系统提供。

Dockerfile 和 supervisord 显示，这是把多个服务装在同一 Docker 容器中的部署：

- Nginx：前端静态文件、统一 HTTP 入口、代理与缓存。
- Python/FastAPI：搜索、资产图查询、打包下载等接口。
- OpenSearch：文字、属性和向量检索；配置启用 k-NN 与 SigLIP2 的 1536 维向量字段。
- Triton + SigLIP2 ONNX：本机文字和图片编码；编码器配置使用 CUDA。这是公开配置能直接确认的在线 GPU 工作。
- Neo4j + asset-graph-service：USD 资产图查询；实时 OpenAPI 还公开依赖图及空间查询接口。
- Redis：检索排序游标、图片解析、视觉判断等缓存；配置存在不代表每项可选功能都已启用。
- hf-storage-api + package-download：从登记的 Hugging Face 包读取文件并提供完整包或依赖下载。
- 启动恢复任务：从 S3 制品存储恢复索引、图数据、模型权重和预览媒体。

部分选项可由 Space 运行变量覆盖。公开 Dockerfile、注释和历史压测不能代替当前 GPU 利用率、显存占用或并发实测。

## 资产原件、目录和预览分开管理

发布方在自己的 Hugging Face Dataset 托管资产，保留所有权、发布和许可证管理权。中央登记库收录审核通过的包引用，而非要求所有模型合并进网站源码仓库。

`submissions/<namespace>/<dataset>` 是文本清单，每行引用一个 `resolve/<40位提交哈希>/<资产目录>/com.nvidia.simready.packaging.json`。更新、增加或删除通过中央 Dataset 的 PR 审核；GitHub 仓库是已接受清单的只读镜像。读取公开清单和使用资产不需要申请贡献者身份。

现场抽查的包装定义含 `format_version`、`package_id`、`license`、BOM 引用和 SHA-256、`content_hash`、`package_hash`。更完整的档案分布在根 USD 的 SimReady_Metadata、包装定义和 `.metadata/` 的验证/benchmark sidecar 中；不能假设单个包装 JSON 就含全部物理与验收信息。

下载服务支持完整 package 与 USD dependency graph 两种范围，流式输出 ZIP。应保留目录、材质、纹理和相对引用。预览衍生文件与原始仿真运行包分开。

## 网页与预览实现

现场页面展示 4,810 项资产。左侧按发布方体系和物理条件筛选，中间是渐进加载的缩略图列表，右侧资产详情不打断列表浏览。筛选包括 profile、刚体数量、质量、许可证和尺寸。详情显示发布者、尺寸、profile、源文件、许可证和下载体积；复杂属性在更多信息中展开。

前端公开构建产物确认使用 React、Three.js 的 WebGLRenderer/GLTFLoader/KTX2Loader，以及 Web USD reader 的 worker 和 WASM。实时 `/config.js` 返回 `viewerFormat: "usd"`、1536 维检索向量配置、下载开启，`libraryMediaRoot` 为空，即走当前站点媒体路径。代码还支持 GLB 和可选 CloudFront 媒体根，但不能把可选路径写成本站正在使用的路径。

三个预览入口承担不同工作：

1. Interactive USD：浏览器端读取面向网页的 USD 衍生包并交互显示。公开媒体约定包含 `usd/asset.usdc`、高清层、碰撞层、`usd/articulation.json` 和 KTX2 纹理；这不同于为每个浏览者启动完整 Isaac Sim。
2. RTX 360°：预生成的多视角帧，网页切换视角。
3. RTX Motion：预生成的运动视频。公开媒体管线将离线渲染产物发布到媒体存储，网站启动时安装/提供它们；物理试验片段也有独立生成路径。

因此不能把“Running on RTX PRO 6000”解释为每个在线预览都由这张卡实时渲染。交互浏览、离线高质量渲染和正式物理验收应分别设计。

## 可复用接口与官方示例

本次实际调用 `GET /search?description=oscilloscope&limit=1` 成功返回 1 项：NVIDIA `testingTool_oscilloscope_b01`，源版本为 `653d91e182011f357cf1644013cc94ddf194d349`，含源 USD URL 和 score。score 是检索排序，不是物理可用性证明。

实时 OpenAPI 的标题为 USD Search and Asset Graph Search APIs，包含 `/search`、`/search_hybrid`、`/images`、`/download/asset`、属性统计、USD prim/空间查询和依赖图接口。面向人员的网页与面向 Isaac 插件、脚本、Agent 的 API 可以共用目录。

官方已有轻量本地库范例：固定版本的登记清单 → `simready-manage pull --no-convert` → `library.json` → `library.html`。脚本读取来源、包版本、许可证、USD 元数据、validation 与 benchmark 结果。这是从小库开始的参考，不是完整生产目录服务，也不需要在浏览时运行 Isaac Sim。

## 对 RouteManager 的采用建议

以下是本项目后续方案建议，不是 NVIDIA 现有实现，也不代表已列入正式开发或通过验收。

### 先建立可追溯的目录

保留现有 L0 原始档案、L1 制作资产、L2 仿真运行、L3 前端展示分层与外部模型位置，用统一资产 ID 和版本清单连接各层。网站管理记录与引用，避免为了上架再复制一套巨大的原件。发布包固定版本和 hash；“当前版本”只作为可变入口，采集与评测记录应保存解析后的固定版本。

每项资产最先补齐：中文名称/用途、来源、ID/版本/hash、授权、尺寸/单位、预览文件、根 USD、依赖、Isaac Sim 6.2 兼容性，以及关节、碰撞、质量惯量、可操作部件和验收证据。来源声明、推定参数、静态检查、机构驱动、机器人真实接触及真机验证分别记录；未知字段保留未知。

### 网站与重任务分别部署

首版可采用中文 React 目录 + FastAPI + PostgreSQL + 对象存储（内部可先使用现有文件库），实现分类、过滤、搜索、轻量预览、完整包下载与导入当前 Isaac 场景。Three.js/GLB 是首版预览候选；需要保留 USD 语义时再评估 Web USD。先做可靠目录与版本发布，再按规模加入向量索引、任务队列和多机扩容。

沿用现有 `exts/routemanager.asset_search` 的跨库来源适配与中文检索经验。当前 `catalog.py` 已固定 NVIDIA 资产修订，`semantic.py` 用多语 MiniLM ONNX 的 CPUExecutionProvider、384 维向量和磁盘缓存；它与本站 SigLIP2 图文检索能力不同，新增以图搜图应单独评估。

GPU 任务节点负责新增/更新资产的缩略图、转台、动作片段、物理验证与批量向量提取。正式仿真验证统一使用 Isaac Sim 6.2，浏览网站复用预生成结果。GPU 型号与数量由包大小、更新量、在线图文查询量和验收吞吐测量后确定，当前研究不支持推定一定需要 PRO 6000。

### 建议交付次序

1. 固定资产身份、元数据、依赖与证据格式；选现有机器人、电柜、控件和工厂样本验证目录。
2. 中文搜索、列表与详情、轻量预览、固定版本完整下载、Isaac 插件导入共用 API。
3. 入库自动校验、离线预览生成、审核发布与回滚；需要时增加语义/图片检索和独立 GPU worker。

不要把“收录”“预览正常”“机构可动”合并成“可以直接进行机器人接触训练”。验收证据应绑定资产版本、仿真器版本、具体任务和测试条件。

## 复查入口

- [在线应用](https://huggingface.co/spaces/nvidia/simready-central) · [运行信息 API](https://huggingface.co/api/spaces/nvidia/simready-central)
- [固定版本 README 与硬件配置](https://huggingface.co/spaces/nvidia/simready-central/blob/77b1106994c4c10a736a08b6823650fd04d2bc12/README.md)
- [固定版本 Dockerfile](https://huggingface.co/spaces/nvidia/simready-central/blob/77b1106994c4c10a736a08b6823650fd04d2bc12/Dockerfile)
- [服务编排](https://huggingface.co/spaces/nvidia/simready-central/blob/77b1106994c4c10a736a08b6823650fd04d2bc12/docker/hf-space/supervisord-gpu.conf)
- [媒体恢复与 Web USD 约定](https://huggingface.co/spaces/nvidia/simready-central/blob/77b1106994c4c10a736a08b6823650fd04d2bc12/pipeline/library_media.py)
- [前端发布目录](https://huggingface.co/spaces/nvidia/simready-central/tree/77b1106994c4c10a736a08b6823650fd04d2bc12/services/explorer/dist)
- [实时网页配置](https://nvidia-simready-central.hf.space/config.js) · [实时 OpenAPI](https://nvidia-simready-central.hf.space/openapi.json)
- [官方中央登记与发布说明](https://huggingface.co/datasets/nvidia/simready-central-library)
- [官方本地库示例说明](https://github.com/NVIDIA-Omniverse/simready-central/blob/main/docs/index-to-library-guide.md)
- [官方 SimReady 工作流](https://docs.omniverse.nvidia.com/simready/latest/simready-central.html)

公开材料与轻量接口已核实；本次未部署其容器、未下载资产模型、未运行其物理试验，也未测量线上服务资源占用。

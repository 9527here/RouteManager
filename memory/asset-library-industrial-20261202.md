# 工业资产库扩充与部署实测（2026-12-02）

用户要求新增更多资产，并要求新增资产都有预览图，同时评估网站和后续部署对显卡的需求。

## 入库范围

从 NVIDIA SimReady 的公开登记中选出 30 个工业候选，按官方包的提交和 CC BY 4.0 许可下载。首批 20 项通过，覆盖 4 个按钮或开关、2 个柜体、5 个工具或仪表、5 个工厂设备、2 个设施和 2 个容器或包装。示波器、剪叉平台等 10 项超过本批 240 MB 单包预算，候选和原因保留在入库报告。

新原件位于 `L2_仿真运行/第三方资产/NVIDIA_SimReady`，每个版本保留完整的 `simready_usd` 目录。20 个包均带发布方、固定来源、许可证和逐文件 SHA-256 清单。OpenUSD 逐包打开，默认物体存在，所有递归依赖在对应包内，组合和依赖检查无缺项。缩略图生成自实物模型几何，允许材质近似。未做机构动作或机器人接触验收。

网站更新到 1,405 项。新来源标签为「NVIDIA SimReady · 工业扩充」。HTTP 逐项验证 20 张 640×480 非空 PNG 和 20 个 GLB。浏览器检查输送机 A05 交互预览及来源链接。原件合计 2.11 GB，GLB 派生合计 265 MB，缩略图合计 0.67 MB。验收图和报告在 `.asset_library/nvidia-industrial-20261202-*`。

## 实测与部署

- 扩充前的本机网站进程约 25 MiB 常驻内存。回环地址实测各 160 次中文搜索，单并发 p95 2.57 ms，8 并发 p95 15.11 ms。结果反映本机服务基线。
- 本批 20 个 OpenUSD 预览在 CPU 上生成，单件 0.72–7.03 秒，中位 2.07 秒，最高单进程峰值约 1.24 GiB。服务器缓存响应走 CPU 和磁盘，交互 WebGL 走访问者的浏览器设备。
- H012 现有整机 GLB 约 48 MB。远程部署更需要关注模型传输，同一预览从浏览器读取时无需发送原运行包全量。浏览器渲染改为按需触发，浏览器隐藏或画布离开视口时停止重绘。
- 网站单独部署可用 CPU 主机和 SSD。现有 RTX A6000 48 GB 已在礼嘉 D3 单工位实测，可继续承担类似的 Isaac Sim 6.2 仿真负载。需要更多大场景、多相机或多实例显存余量时，再按实测选择 RTX PRO 6000 Blackwell 96 GB。官方规格和本项目既有工位记录结合使用。
- 12 项离线回归和真实本机 HTTP 测试通过。网站与 Isaac 编辑器的桥接已在此前验收，本批未向活动编辑场景写入。

候选版本清单为 [nvidia-industrial-20261202.json](../asset_library/sources/nvidia-industrial-20261202.json)。入库脚本为 [expand_asset_library.py](../scripts/expand_asset_library.py)。硬件实测参照[现有 D3 单卡工位](lijia-d3-single-gpu-20261202.md)和 [NVIDIA RTX PRO 6000 Blackwell 系列规格](https://www.nvidia.com/en-us/products/workstations/professional-desktop-gpus/rtx-pro-6000-family/)。

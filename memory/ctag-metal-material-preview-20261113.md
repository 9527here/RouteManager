# CTAG银白销轴和黑色金属外观预览（2026-11-13）

## 现象与用户要求

用户要求夹爪上的钉子用银白金属配色，夹爪本身也有金属高光，不要当前哑光效果。保留先前两指黑色、腕壳/相机/本体白色及机身灰色要求，继续只在18765服务预览，不更新旧USD交付。

## 根因与处理

原官方ROS STL将贯穿销轴与活动连杆合成同一网格，旧材质把销轴一起涂成黑色；不能把整个link改银色。核对原三角网格，in/R3/Slip各有两条约Ø4mm销轴，在原局部XY坐标用半径包络选择完全落在销轴内的原三角面。`scripts/ctag_metal_lookdev.py`通过12个SilverPins面子集分配银白材质，共3216面，没有改顶点/拓扑、补假螺钉或涂孔壁。

24个活动机构网格用有高光的黑色金属、4个指垫用黑色橡胶、2个夹爪白色本体用有清漆高光的白色涂层。银白metallic1/roughness0.18，黑色metallic0.72/roughness0.23，白色metallic0.06/roughness0.22；这些是视觉参考值，非厂家BRDF实测值。格兰头/线材保持原材质。使用UsdPreviewSurface并做sRGB到线性色转换。

`outputs/ctag_gland_preview_20261113/bootstrap_clean_preview.py`已加入材质应用入口，位于补件之后、Sensor与物理view建立之前。当前会话则热改材质并完成字段核对，无需重启。服务内`scripts`包名称有冲突，`from scripts import ctag_metal_lookdev`失败；用独立字典exec编译该脚本可可靠加载。

## 验证和当前状态

证据目录`outputs/ctag_metal_material_20261113/`：`material_manifest.json`、`validation.json`、`render_checks.json`及左右近景、右侧同视角前后图。

- 前后摘要一致：2780项物理属性/关系、1603项几何/变换、644项相机字段。
- 12个银白Subset索引有效、绑定读回正确；49DOF/58刚体原生view仍有效，无故障。
- 当前暂停，Sensor持续更新0；只保留外部ReviewCamera视口，最终切到右夹爪金属近景。
- 1280×960左右截图约0.91MB，均值RGB约92.65/89.37，视觉检查有银白销轴端面/柱面与黑色连杆高光。
- 四个旧导出USD的SHA256保持原值，未重新导出；新材质与先前钟向校正/格兰头仍只属于服务预览。

本次纯外观更新未重跑动力学；不把先前动态结果当成材质版新动态验收。

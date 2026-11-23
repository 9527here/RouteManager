# CTAG2F120格兰头缺件与安装方向证据修正（2026-11-13）

## 用户问题与已确认结论

用户给腕部近景CAD图，问为何当前模型没有凸出的“像线的东西”，并要求查询CT夹爪哪一侧朝上。已联网查到厂家产品/服务页面，并从经销渠道取得厂家原始STEP和尺寸图；没有修改机器人模型、朝向、已交付USD或服务场景。

**该件是M10格兰头及短出线段**，不是腕壳上的装饰线。STEP原始字节为GB18030名称，`PRODUCT('M10格兰头',...)`和SHAPE_REPRESENTATION均明确命名；FreeCAD默认导入标签乱码不能据此猜件名。主体及短线为两个solid，原始装配坐标包络x±8.001mm、y17.427~32.573mm、z30~69.363mm。CAD长轴沿Y，格兰头向Z+突出。因此**以这份原始CAD的Z为上方查看时，格兰头一侧在上侧**；这是CAD参考摆放，不是厂家规定必须“接头永远朝地面上方”安装。所读尺寸图没有给出此类安装朝上规定，不能宣称手册确认任意方向安装（官方操作手册CDN未成功获取）。

当前夹爪主体来自ROS包`base_link.STL`，10444三角面、最大径向距离44.327mm；出线区域15~40mm轴向切片半径仅37.500mm，无STEP中径向伸至69.36mm的完整格兰头/短线外形。下载目录、资产库、旧9.9包三份STL SHA256相同：`a1cefce91a6d937c8b2fbcb46dd532a357b368931f87584af00119c5a3ba6d69`。当前USD本体沿用同一网格；不是本轮导出漏存了一个已有接头prim。

## 对此前方向结论的修正

以前`socket_orientation.json`把简化STL局部+Y特征称为“插口”。坐标变换本身仍可验证：当前该+Y方向约为世界-Z（向下），相机在上方；但**简化STL不含完整格兰头，原+Y=实际插口面的识别证据不充分，不应继续据此声称真实接口方向已经确认**。

用户此前“插孔不在相机那一面”的要求继续有效；需用完整CAD或实机核定格兰头面、法兰定位与相机的相对关系，再决定是否调整夹爪相对法兰的安装角度。不能仅旋转腕轴来改变相机与夹爪相对朝向，不能据产品图摆放认定唯一世界上方，也不能贸然自动翻回180度。尚未把新STEP整体替换到旧URDF（新旧外壳几何版本有差别，不能未经对齐就替换碰撞/惯量）。

## 来源与本机证据

- 厂家产品页：https://en.changingtek.com/diandong/158
- 厂家服务下载页：https://en.changingtek.com/service （含CAD/尺寸图/睿尔曼操作指南/官方ROS仓库入口）
- 官方CAD CDN不可读取，所用厂家STEP镜像：https://cdn.shopify.com/s/files/1/0673/6848/5000/files/ChangingTek_Robotics-CTAG2F120.step?v=1780220549
- 厂家尺寸图镜像：https://cdn.shopify.com/s/files/1/0673/6848/5000/files/ChangingTek_Robotics-CTAG2F120-Drawing.pdf?v=1777452079
- 官方ROS入口指向：https://gitee.com/Ice_Panda/changingtek/tree/d6f910c12add961a6c828a7175522dd23090b280

本机`outputs/ctag_orientation_audit_20261113/`保存STEP、原始PDF、PDF渲染、STL四向诊断图、mesh_sources.json、step_components.json、current_orientation.json和findings.json。FreeCAD headless已读取，`step_components.json`记录M10两个实体。`manufacturer_full_model.stl`是包含无效/重复辅助几何的失败诊断输出（bbox无效），不能用于机器人替换或交付。

`drawing_aifitlab.png`核对了整页尺寸图：图中确有侧向格兰头及短线，底部是连接法兰。系统PATH中的捆绑Poppler因GLIBC_2.38不可用，使用`/usr/bin/pdftoppm`成功渲染。

联网搜索首选byted-web-search本次invalid_api_key且错误处理脚本自身NameError；改用内置网页搜索完成，未索要或输出任何凭证。

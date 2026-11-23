# 新工作场景“移动到所选资产前”无反应（2026-11-04）

现场按钮已收到请求、mobile自由底盘、Tensor有效，但phase立即failed，提示只有“运输准备中止：”。安全建模StopIteration被str(error)吞成空字符串。

根因：旧snapshot_collision_scene把保留但jointEnabled=false的BenchWorldFixedJoint算进机器人树，base_link被当有父节点，CollisionModel找不到根。过滤禁用关节、把世界锚定单列记录后，继续暴露人物Capsule不支持，以及厘米角色尺度与逻辑AvoidanceTrigger误作实体的问题。

修：导出disabled_joints/world_anchors分别记录，不删除/改变实际约束；支持Capsule/Sphere保守外包盒，保留刚体祖先固有缩放，因为Native刚体Pose不含该缩放；PhysxTriggerAPI只从实体距离模型排除，人物BodyCollider仍保留，未关闭任何真实碰撞。粗导航同步忽略Trigger。CollisionModel缺唯一根时报明确ValueError；请求失败记录error_type/traceback，不再空提示。

GUI默认暂停时，安全准备成功的request负责world.play启动物理回调；已经到位的机构动作也恢复播放。失败不播放，固定台架拒绝且不写轮指令，终态在没有_base_cmd时不凭空重新启动零速任务。

实测通过真实UI callback：从通道到object_0工作位，底盘净位移6.433m（不是路径总长），最终arrived、正对操作面、停稳；暂停后按压/复位再次自动播放，机构pass，50q有限。最终暂停停在所选资产前。4项启动/暂停/拒绝契约、3项固有缩放坐标等价测试及4项统一工作站拒绝测试通过。

outputs/approach_fix_20261104/保存result.json、paused_action_validation.json与model_audit.json。审计根为base_link、机器人96形状，禁用BenchWorldFixedJoint不入树；人物实体盒为0.2928×1.8030×0.2928米，AvoidanceTrigger不入实体集合；最终at_target=true、base_cmd空、playing=false。

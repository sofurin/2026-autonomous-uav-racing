# 首门观测记忆、有限接近与带速穿门（2026-09-10）

本次修改针对 20260909_232008 首门长时间等待：完整视觉观测间断、轻微反向速度被拒绝，以及起飞/搜索与穿门之间缺少可执行接近段。队友仓库的单次检测先锁定和边前进边修正作为参考；没有照搬未知门尺寸或取消定位/跟踪检查。

## 行为

1. 首门收到两份源时刻不同、跨度至少 0.03 秒且同 track/几何一致的完整观测，并有匹配引导，即可确认；不必重新等满静止保持时间。接入时保留至多 0.50 秒的原始观测时效。目标漂移大于 0.10 米、法向差大于 0.10 弧度、track 改变、无效/部分数据覆盖或源时刻回退会清除证据和旧 worker 请求。清除后重新识别不能复活旧计算结果。
2. 同一引导消息只转换一次世界坐标，避免飞行中把旧机体系误差反复叠加到新位姿。使用已有有效引导事件序号/形状，避免后续 invalid Bool 在 timer 前到达时吞掉有效观测；重复消息不能充当新的完整观测或延长其 0.50 秒期限。事件形状只是任务标签；ROS 入口另核对原始 typed track.shape 与首门配置一致，已知实际形状冲突在 Bool=false 时也清除证据。
3. 穿门规划允许最多 0.05 m/s 的初始后退，保留真实 PVA。候选必须证明 1 秒内结束倒退、恢复期间距门平面至少 0.25 米、恢复后向前、首次穿越仍经过规划中心；原走廊、动力学和跟踪限制保留。不满足即拒绝。
4. 启用 `planner_first_gate_approach` 后，单份可信完整观测可生成停止接近段，边前进边修正高度/侧向位置。名义控制点距门平面至少 0.90 米，终点速度/加速度为零，端点位移最多 1.20 米。未获得进一步确认则停下搜索，独立状态 `first_gate_approach` 不计门。缺失观测不延长越门授权。
5. 接近中获得确认，可从原轨迹未来 0.10 秒的 PVA 接入穿门段；保留纠偏反馈速度/加速度，检查实测速度时包含该反馈。切换绝对时刻以原轨迹最后更新时间为基准，避免 timer 更新到 worker 请求派发之间的毫秒偏差错过接点。时钟缩放、错过接点、定位/目标变化时丢弃新结果，继续原停止段。定位坐标系 reset 终止接近执行，不能沿旧坐标系继续。

## 配置与边界

`planner_first_gate_approach` 默认 false，已接入 offboard 节点以及 offboard_mission/hardware launch 参数。下一次试飞需同时启用：

```
planner_first_gate_handoff:=true
planner_first_gate_approach:=true
```

要求原有显式 controller-aligned trial、已配置的门序/首门形状和健康定位；tracking allowance 必须小于 0.90 米。当前 0.16 米配置未改。0.90 米是名义参考轨迹距平面的距离，不是飞行器外形/桨叶的实测避碰认证。

新单帧接近只处理首门完整观测。后续门原有部分观测接近和记忆接续继续使用原实现。这次没有实现任意开口内最优偏心穿越，也没有把“单帧接近”当成“单帧立即穿门”。接近候选使用有界时长搜索，并非全局时间最优。

## 验证

- 全包构建成功；10 个 CTest 目标，338 个 C++ 用例全部通过。
- 新回归覆盖：短暂 invalid Bool、重复源时间、缺检测停止、冲突后旧请求、冻结世界锚点、带非零速度/加速度及反馈接续、定位 reset、反向速度与近门反例。
- localhost ROS domain 199，所有 `/fmu/in` 输出重映射到测试话题：
  - `verify_first_gate_handoff_ros.py --single-approach`：只有一次检测，接近后停在 x≈0.600、z≈-1.000，门平面 x=1.500，计门 0。
  - `--confirm-approach`：先单帧接近，再确认并带速穿越首门，计门 1。补齐请求派发与轨迹时钟对齐后，本次复测不再出现 missed_approach_seam。
  - `--single-approach --wrong-shape`：错误形状的单帧不能启动首门接近或穿越。
  - `--no-observation`：完成普通起飞到约 1.46 米后搜索，无规划卡低空。
  - `verify_generic_gate_sequence_ros.py`：circle/rectangle 交替六门完成，门 2—6 保持原记忆接续。
- ROS 使用合成感知与理想跟踪器，验证节点/异步 worker/消息链路，不证明实飞速度、成功率或抗噪性能。
- 本次未部署、重启或操作 NUC/飞控。下一次实飞重点对比：首次有效观测到运动的时间、接近到穿门的速度连续性、因目标/时钟/跟踪而拒绝的具体次数。

本地验证记录：`/tmp/first_approach_ctest.log`、`/tmp/first-gate-single-approach-ros/result.json`、`/tmp/first-gate-confirm-approach-ros/result.json`、`/tmp/first-gate-no-observation-final/result.json`、`/tmp/generic-sequence-first-approach-final/result.json`。

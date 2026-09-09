# 首门起飞高度捕获修正

## 录包依据

版本 60861e6 的 2026-09-09 19:53 飞行，从 Takeoff 到首次 GateCross 用了
11.081 s，其中首次 GateAlign 占 5.679 s。约 2.86 s 时，位置目标从 local
z=-1.474 m 切到 -0.898 m，机体仍在以约 0.53 m/s 上升，门中心还高约
0.31 m。此前候选悬停逻辑给出静止位置目标，随后的竖直对准目标变化率仅
0.10 m/s；检测断续又暂停了这段修正。

原始证据保存在本地 `analysis_outputs/first_gate_start_20260909/`。

## 行为变化

新增 `smooth_first_gate_capture`，节点和通用硬件启动入口默认 false，
三门试飞的 `deploy/three_gate_trial/gate_alignment_unified.launch.py` 开启它。

- 首次上升采用现有受速度、加速度约束的五次轨迹，替代远处固定高度目标。
- 可信、正确形状、足够新鲜且在首门竖直接入范围内的候选，可触发向观测高度的
  短轨迹。观测确认与移动并行；确认提前完成也不会中断减速轨迹。
- 当前上升参考与机体距离不超过 0.15 m 时，接续参考的位置、速度、加速度。
  否则以测量位置、速度重新初始化，加速度取零；这条后备路径不宣称参考 C2 连续。
  VIO 时间缩放在生成、执行之间只应用一次，避免接续时速度再次被缩小。
- 高度目标只在捕获时冻结一次，并受已有竖直修正范围和高度边界限制。
  整条曲线还需通过高度范围、水平每轴 ±0.15 m 范围的保守包络检查，包含制动越界。
  无法证明约束满足或缺少有效速度时，保留原有候选悬停/搜索行为。
- 暂时丢帧不重启原来的 1.5 m 上升目标。轨迹结束且机体到位、速度收敛后，
  有充分的新鲜证据则进入 GateAlign；候选已丢失则从该终点进入 GateSearchHold。
  原来的阶段超时、VIO 和飞控状态检查继续生效。

这次修正不合并后续的 GateApproach / 再次 GateAlign，也不新增首门部分框的
穿越授权。捕获仍需满足原有完整引导的候选准入；部分框执行继续使用已有的门后关联路径。

## 验证

- 先复现旧代码在候选捕获时没有速度前馈的问题，再实现修正。
- 296 项 C++ 测试通过，包括 5 项新增测试：代表性高度/速度捕获、丢帧和恢复、
  原有超时与形状/新鲜度条件、制动越界和非法配置、普通/VIO 缩放下的 PVA 接续。
- `racing_px4_control` 构建成功；`racing_bringup` 使用已有
  `/tmp/uav-final-install` 依赖构建成功。第一次构建后者缺少依赖前缀，补齐环境后通过。
- `ros2 launch racing_bringup hardware.launch.py --show-args` 能枚举新增参数；
  三门启动文件和 ROS 验证脚本通过 Python 语法检查。
- 两个隔离 localhost ROS 场景通过，使用实际 `offboard_mission` 节点和理想参考跟随器，
  全部飞控输入命令重映射到测试话题：正常检测时进入 GateAlign，持续丢帧时进入
  GateSearchHold。两者捕获至状态切换约 1.40 s，终点高度 1.21 m；
  捕获后相邻采样的最大高度目标变化约 0.036 m，输出保持速度/加速度限值。
  均未发送解锁或降落命令。

新增 ROS 探针为 `ros2_ws/src/racing_px4_control/test/verify_first_gate_capture_ros.py`，
运行要求 `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199`；用 `--dropout` 切换持续丢帧场景。
输出在本地 `analysis_outputs/first_gate_capture_20260909/`。

以上是源码、构建、回归和 ROS 接口证据，不是实飞提速结论。验证模型没有相机视野、
真实飞控响应、定位延迟或空气动力学。下一次实飞应核对 Takeoff 内的
`continuous_trajectory_active`、位置/速度/加速度参考、机体高度回落、首次 centered
以及 GateCross 时间；不能直接将模型耗时与旧实飞的 11.081 s 相减。

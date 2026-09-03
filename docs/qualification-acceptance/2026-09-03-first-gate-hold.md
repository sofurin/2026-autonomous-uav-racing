# 第一门获取期间保高：软件验证，未部署

日期：2026-09-03。控制基线 `883c732`，分支 `codex/post-gate-continuity`。

## 已修复范围

在旧控制 Takeoff / gate_search_hold_mode 中，达到已有搜索最低高度后，若可信候选已经进入获取流程、垂直误差处于原有可对准范围，则捕获当前高度等待原有确认条件成熟。短暂掉检只在原有候选宽限内保留高度；候选失效后恢复原爬升/搜索。既不直接进入穿门，也不降低保持时长、观测数、身份、漂移、净空或定位保护。

连续起飞轨迹不会覆盖保高；释放后从当前遥测重建，而非继续旧曲线。保高维持起飞点 X/Y，不采用降落点偏移。保留原有 phase_timeout；已经保高的候选不会因接近起飞高度上限而提前跳转、重置阶段计时。首次在上限处获取仍走原 GateSearchHold 流程。未改 yaw 搜索策略、门 2+、3+3 转场或影子逻辑。

## 验证

- 六个 `FirstGateTakeoff*` 回归覆盖：最低高度、未满 0.4 s 不放行、短/长掉检、重新确认、无效/错形状/过期消息、阶段超时、连续轨迹停止/重启、降落点偏移、上限附近的已有候选。
- 原始缺陷及内部审查发现的横向偏移、上限抢先跳转均先记录 RED，再修为 GREEN。
- 完整构建 `offboard_mission` 成功；CMake/CTest 两个测试目标通过：127 个控制测试、34 个六门测试。
- 独立内部复核的两项意见均已修正；用户明确跳过额外跨模型复核。
- 未替换 NUC 安装、未修改启动入口或 PX4 参数、未运行 ROS 飞行栈、未起飞。测试通过不等于真机三门/六门成功。

复现（本地 WSL，仓库根）：

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/local_setup.bash
cmake --build ros2_ws/build/racing_px4_control -j2
ctest --test-dir ros2_ws/build/racing_px4_control --output-on-failure
```

## 与视觉候选的接入边界

NUC 当前视觉仍为 `perception-08b8713`。新的完整方框几何候选独立位于 `/home/lenovo/uav/worktrees/perception-first-gate`、分支 `codex/perception-first-gate-20260903`，不得把本控制分支内较旧的视觉源码当作真机视觉重新构建。

四包共 20 帧原深度中，几何/批次非空候选由 12 帧提高到 18 帧，但这不是旧控制有效引导率。实际样本 `success3_3p3` 被正确输出为 rectangle 后，既有 circle 形状锁拒绝它；原记录的 circle 则可被同一锁选中。形状仲裁、旧目标锁与影子原始多候选之间需要先明确接续语义，不能靠删除锁或直接允许跨形状跳转绕过。本轮按用户“若识别需求冲突先分析不改”的约束，不部署视觉候选，不改目标锁。

详细派生证据：`/home/lenovo/uav/flight_data/first_gate_20260903/findings.md`、`fixed_depth_comparison.json`、`probe_depth.cpp`。下一次真机运行应显式记录所选控制、视觉、影子三个安装前缀，并保持录包；本记录不是起飞指令。

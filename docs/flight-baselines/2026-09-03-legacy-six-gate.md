# 旧控制器 3＋3 六门模式

## 范围与验收契约

用户要求在成功穿三门的 fe62f91 基线上增加第二排，不修改共用识别、影子规划或 VIO 保护。不触发起飞。

- `enable_three_plus_three=false` 默认关闭，原三门行为保持不变。
- 开启时要求 `gate_count=6`（若有 task_sequence，其长度也须为 6）、开启门对准/穿越、`hold_takeoff_yaw=true`。形状顺序与高度不写死；默认 task_sequence 为空。
- 第三次 GateCross 完成后进入 `RowBrake → RowShift → RowTurn → GateSearchHold`，计数始终为 3；第六次完成后沿用原任务收尾。
- 刹停使用第三门原有穿后终点，不叠加 post_gate_forward_continue_m。稳定后保持高度、第一排航向向右平移 `row_shift_right_m=2.1` 米；右侧由起飞时第一排航向定义，而不是固定世界 Y。
- 平移设定点最大速率 `row_shift_speed_m_s=0.30`，原地掉头最大速率 `row_turn_yaw_rate_rad_s=0.35`，单次积分 dt 最多 0.2 秒。追踪误差过大时停止推进设定点。
- 每阶段到位需位置误差不超过 gate_cross_tolerance_m、实际三维速度不超过 preflight_max_speed_m_s，并连续保持 inter_gate_settle_s；掉头需实际 yaw 误差不超过 0.10 rad。相关数值开启时必须有限、合法。
- 掉头完成后将锁定航向改为第一排航向＋π，home 坐标/边界参考不变。继续原上下搜索，不开启 yaw 扫描。
- 转场不采纳门观测。完成后清空旧目标锁/获取证据，只采纳掉头完成之后收到的新观测；保留已完成门的排除记录和门计数。
- 转场保留失控/VIO/位置新鲜度/Offboard/边界/超时/人工降落保护；平移整条线段必须在已配置飞行边界内。

## 验证与使用边界

回归需覆盖：默认三门、六门全流程、非零起飞航向、跨 ±π、慢速到位与追踪暂停、旧观测隔离、第二排锁 yaw/上下搜索、边界与健康中断、重启复位、启动参数传递。

这是针对已知两排布置的旧控制器任务扩展，不是避障地图或多门全局规划。边界检查不等于防护网/障碍物间隙证明；实际场地需确认第三门穿后终点及右移通道有足够净空。上一包在第三门后出现 VIO 健康退出，此问题仍保留、未放宽阈值。单元测试/构建不能宣称真机已经飞完六门。

影子待办继续保存在 rolling-multi-gate-planner 的 `docs/flight-baselines/2026-09-03-shadow-admission-incremental.md`，本次不改变其输入或控制权。

## 已实现与验证（2026-09-03）

- 本地 `racing_px4_control` 构建、安装成功。
- C++ 原控制器 121 项 + 新六门 19 项，共 140 项通过。
- Python 启动契约 4 项 + 既有 VIO 启动契约 14 项，共 18 项通过。
- 已验证安装后的 offboard launch 可见四个新增参数，以及 gate_alignment → hardware → 延迟启动的 offboard 子 launch 继承新参数；测试只求值声明和参数，不启动进程。
- 内部复核发现两处遗漏，均先复现再修复：换排三个状态未响应人工降落；掉头前缓存的门法向仍可被新中心观测重新采用。现人工降落覆盖三个状态，门中心与法向都按换排完成时间隔离。按用户此前指示跳过外部跨模型复核，内部复查完成。
- 单元测试为理想设定点跟随，不是飞行动力学仿真、SITL 或真机试飞。

复验命令（WSL）：

```bash
source /opt/ros/humble/setup.bash
cd /home/lenovo/uav/worktrees/post-gate-continuity
cmake --build ros2_ws/build/racing_px4_control --target test_six_gate_mission test_mission_controller offboard_mission -j2
ctest --test-dir ros2_ws/build/racing_px4_control --output-on-failure
python3 -m pytest -q tests/test_legacy_six_gate_launch.py tests/test_vio_launch_contract.py
```

## 待命入口与部署边界

新增 `scripts/launch_legacy_six_gate_standby.sh`，在已加载经过核对的设备运行时、此候选控制器和当前影子 overlay 后使用。它先只读检查控制器 launch 提供六门参数，避免旧 overlay 静默忽略新功能；部署仍需核对二进制版本。它沿用既有 bringup，固定六门、锁 yaw、关闭 yaw 搜索、原离散穿门、录包、原地收尾；保留原上下搜索参数。可传入 `row_shift_right_m:=2.1` 等转场参数及当前影子配置。该脚本**只启动待命进程，不调用任务开始服务或解锁命令**。

NUC 原三门入口 `launch_fe62f91_hold_yaw_standby.sh` 不覆盖。六门版须装在新候选目录，并单独生成六门待命入口；保留 perception-08b8713、原 VIO 和 shadow-05c90c7，不覆盖整套 bringup。

本轮暂未完成 NUC 部署：WSL 与 Windows 原生 SSH 到旧地址 `10.184.1.126` 均在认证前断开。电脑当前热点 `realme GT Neo6 SE` 的地址为 `10.149.59.106/24`；当前子网单次 TCP/22 探针未发现可连接主机。这些证据不能证明 NUC 损坏或密码错误；需确认其当前热点地址/连通性。未启动飞行栈、未解锁、未起飞。

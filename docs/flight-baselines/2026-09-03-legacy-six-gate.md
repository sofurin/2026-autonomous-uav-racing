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

首次部署尝试被网络阻断：WSL 与 Windows 原生 SSH 到旧地址 `10.184.1.126` 均在认证前断开。电脑热点地址为 `10.149.59.106/24`；首次当前子网 TCP/22 探针未发现可连接主机。当时未启动飞行栈、未解锁、未起飞。后续连接与部署结果如下。

## NUC 部署完成与检查失误记录

- 通过针对 `nuc-13.local` 的 mDNS 查询找到 **10.149.59.126**。MAC `d4:94:a9:59:45:cf` 与用户截图一致，SSH ed25519 公钥与原地址记录一致。原地址当时被路由到 Mihomo，握手失败不能直接归因于 NUC。
- 控制器源码 241d908 部署到 `/root/docker_ws/candidate_worktrees/control-six-241d908`，NUC 构建耗时约 29 秒，121 项旧控制器 + 19 项六门测试全部通过。
- NUC 可执行文件 SHA256：`63f9d29ce76e8cf1f540b06d4989a45c1856da57f4e30f7d6e87550a266e8e89`。独立入口核对该 hash 和控制器/视觉/VIO/影子包前缀。
- 独立入口：`/root/docker_ws/run/launch_legacy_six_241d908_standby.sh`。原三门入口未修改，SHA256 仍为 `43b3b89c70b0031c1dc45ddf5e593df62a830a8f35ab05b26f52727ac16f7142`。
- 设备 CLI 检查发现空的 `task_sequence:=` 参数非法；2b6ca43 删除该多余覆盖，继续使用 launch 的空顺序默认值，并用真实 ROS CLI 参数解析器补回归。

**检查失误（已向用户说明）：** 随后的检查使用 shell function 拦截 ros2，但末端 `exec ros2` 绕过了函数，实际启动了待命栈而非只读检查。发现后读取到飞控未解锁，向确认为本次启动的 ros2 launch PID 448 发送 SIGINT，确认控制器、影子、相机、VIO、录包进程全部退出。没有触发任务开始、解锁或起飞。

保留的地面 bag：`/root/docker_ws/flight_data/rosbags/2026-09-03/gate_alignment_20260903_121156_260050`。只用于核对启动状态，不用它评价门识别或穿门性能：

- 159 条 vehicle_status 的 arming_state 全部为 1（DISARMED）。
- 任务状态记录只有 standby；vehicle_command 数量为 0。
- 参数事件确认 `gate_count=6`、`enable_three_plus_three=true`、`hold_takeoff_yaw=true`、右移 2.1 m、平移 0.3 m/s、转向 0.35 rad/s、`task_sequence=""`、`auto_start=false`、`allow_arming_command=false`。

2801c9c 增加显式 `--check-only` 模式，并把检查选项放到完整参数列表末尾，避免依赖拦截或错误的 CLI 选项位置。部署目录中的通用启动脚本现为该版本；控制器二进制仍为上面的 241d908 构建，未变。最新版 Python 启动/VIO 契约共 **19 项通过**。NUC 运行以下只读命令成功退出，前后均无飞行节点：

```bash
docker exec ros2_humble_main bash /root/docker_ws/run/launch_legacy_six_241d908_standby.sh --check-only
```

`--check-only` 输出的是 ROS launch 声明的默认参数，不等于启动时覆盖后的实参；实际六门参数以上面的 bag 参数事件为证。部署最终状态：容器运行、六门待命入口已准备，**飞行栈已停止**。仍未做六门真机飞行验证。

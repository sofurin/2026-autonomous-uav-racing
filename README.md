# 2026 Autonomous UAV Racing

浙江工业大学 2026 无人机自主飞行竞速项目的唯一代码仓库。

本仓库以 2026-08-14 从 NUC 实机冻结的源码为飞行事实基线，不再以本地
`racing_*` 重构版本推断实机状态。完整快照已打标签
`baseline/nuc-live-20260814`，受保护的飞行配置和源码由 SHA-256 清单守卫。

## 当前事实边界

- NUC 活动源码：`uav_bringup`、`uav_controller`、`uav_perception`、修改后的
  OpenVINS、`px4_msgs` 和 `px4_ros2_cpp`。
- 飞控：CUAV FMU-V6X，PX4 `v1.17.0`，提交
  `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`。
- 机载链路：D435 双红外、PX4 IMU、OpenVINS、ROS 2 Humble、Micro
  XRCE-DDS、PX4 Offboard。
- 两份保留 ULog 证明真实离地，但均在数秒内因外部视觉融合丢失进入
  failsafe；不能称为稳定悬停或任务成功。
- 2026-08-11 的旧 Python 单方门链有历史穿门成功证据，已完整保存在
  `legacy/nuc-20260811/`；当前 C++ `obs_crossing` 尚无真机穿门证据。
- 原本地 `racing_*` 代码仅作为 donor、仿真和回归材料，不能替换 NUC
  飞行纵链，也不能在硬件启动中与 `uav_controller` 同时发布 `/fmu/in/*`。

## 仓库结构

```text
ros2_ws/src/
├── uav_bringup/                    # 当前唯一硬件编排入口
├── uav_controller/                 # IMU/VIO 桥接与飞行控制
├── uav_perception/                 # 当前单矩形障碍感知
├── open_vins/                      # NUC 修改版运行包与 D435 配置
├── px4_msgs/                       # NUC 精确版本 86d8239（vendored）
├── px4-ros2-interface-lib/         # NUC 精确 px4_ros2_cpp 4a3370f
└── racing_*/                       # donor/仿真，默认 NUC 构建不包含

nuc_baseline/20260814/              # 完整实机源码、清单和只读审计元数据
legacy/nuc-20260811/                # 历史成功单方门链
provenance/                         # 根仓配置和补丁来源
docs/                               # 架构、规则映射、证据和验收边界
```

第三方版本的机器可读锁定位于
[`dependencies.lock.yaml`](dependencies.lock.yaml)。PX4 Autopilot 和 Micro
XRCE-DDS Agent 由 [`dependencies.repos`](dependencies.repos) 拉取；NUC 的
PX4 ROS 2 消息包和 OpenVINS 直接由本仓库唯一持有，禁止再 source 第二套
`/opt/px4_msgs`。

## 干净构建

在 ROS 2 Humble 环境或本仓库容器内运行：

```bash
./scripts/build_workspace.sh
```

默认命令会：

1. 校验 28 个飞行基线路径；
2. 清除调用者继承的 ROS overlay 变量；
3. 在新的临时 `build/install/log` 前缀中顺序构建；
4. 只构建以 `uav_bringup` 为根的 NUC 依赖闭包；
5. 确认所有包都来自新 install，且不存在无源码的旧
   `gate_crossing_flight_node`。

构建并运行 ROS 包测试：

```bash
./scripts/build_workspace.sh --test
```

需要保留 install 时指定一个空目录：

```bash
./scripts/build_workspace.sh --stage /absolute/path/to/empty-stage
```

donor/仿真代码使用显式 profile，绝不是 NUC 部署默认值：

```bash
./scripts/build_workspace.sh --profile donor --test
```

仓库级工具测试单独运行：

```bash
python3 -m pytest -q
```

构建成功只证明源码和依赖闭环，不证明传感器通信、控制输出或真机飞行。

## 2026 规则映射

当前官方规则要求机载自主感知、定位、规划和避障；选拔赛包含方门和圆门，
决赛增加双门往返、上下翻转障碍和指定颜色刀旗绕行。赛道位置赛前随机，
30 秒内必须起飞，全程 300 秒，起飞后禁止继续遥控。

因此当前代码的主要缺口是圆门及 obs3–obs5、随机序列编排、全程 watchdog、
视觉失效时禁止继续向冻结目标前飞，以及完整指定区降落。新增能力应围绕冻结
飞行纵链实现，不重写已保护的 D435/OpenVINS/桥接/起飞配置。

## 安全约束

- 实机原 `/home/zjutdeus/docker_ws/uav` 保持为只读回退源；不在原目录
  `git clean`、`reset`、更新 submodule 或增量覆盖构建。
- `racing-mavlink-proxy` 在 NUC 上保持禁用。旧 `socat fork` 实现曾造成
  进程风暴；新单进程代理必须先配置 GCS `/32` 允许地址并完成失桨网络测试。
- 真实验收顺序必须是：静态/构建 → 回放 → 失桨 DDS → 台架 → 低悬停 →
  对准 → 穿门 → 赛道。每一级都绑定 Git 提交、参数、bag 和 ULog。
- 未完成真机阶段前，文档必须写“未验证”，不能把单测、构建或仿真表述为
  成功飞行。

## 关键文档

- [`docs/architecture.md`](docs/architecture.md)：唯一仓架构与迁移门禁
- [`docs/decisions/ADR-004-nuc-authoritative-single-repository.md`](docs/decisions/ADR-004-nuc-authoritative-single-repository.md)：以 NUC 为准的决策
- [`docs/evidence/2026-08-08-px4-firmware.md`](docs/evidence/2026-08-08-px4-firmware.md)：飞控版本证据与边界
- [`docs/stage-0-acceptance.md`](docs/stage-0-acceptance.md)：分级验收标准
- [`docs/nuc-integration.md`](docs/nuc-integration.md)：NUC 部署和硬件边界

# main 合并验证：2026-09-14

将以下两个保存点集成为同一源码树：

- 感知、消息、规划：`26b134f518da99f79bdc6d8cb876c5e28cb24d95`。
- 执行器和接续：`2ca70e8297b08fe93f60a3a5416b8a25b0e81ef5`。

原 `main` 为 `53acd966e4772d3e6ec998e1bcbe19ececb963a4`，保留全部分支提交历史。

## 合并处理与审查

- 唯一文本冲突在 `racing_interfaces/CMakeLists.txt`，保留新增的 `PartialPassageAssessmentBatch` 和 `FrameBoundaryDiagnostic` 消息生成项。
- 合并后的 `racing_interfaces`、`racing_planning`、`racing_planning_ros`、`racing_perception_cpp` 与感知、规划保存点一致。
- 执行器保留消费分支实现，同时保留生产分支对最小轨迹时长的边界检查与回归测试；该检查使控制器配置与规划库支持的最短时长一致。
- 保留两边独立增加的启动、录包和 Python 感知改动。
- 修正启动测试中已过期的默认速度断言（既有提交 `4c7a1c0` 已将值改为 0.90 m/s），以及模拟控制器参数列表遗漏 `row_gate_extra_clearance_m` 的问题；补充仅含六门开关但缺少转弯参数时应拒绝的检查。没有为通过测试修改飞行参数。
- 仓库内无未解决冲突；差异空白检查通过。

## 验证结果

在 WSL Ubuntu 22.04、ROS 2 Humble 中，从本次整合源码建立独立 build/install 目录。

| 检查 | 结果 |
|---|---|
| `colcon build --packages-up-to racing_bringup`，Release + BUILD_TESTING | 11 个包全部成功 |
| 全部 11 个包的测试，含 ROS 诊断运行测试 | colcon 汇总 1423 tests，0 errors，0 failures，0 skipped |
| 仓库级 pytest | 109 passed |
| 无需 C++ 后端参数的规划工具测试 | 82 passed |
| 使用本次构建的 `offline_minco_resolve` 的四组工具测试 | 19 passed（4 + 5 + 6 + 4） |

首次仓库级测试调用缺少 ROS Python 环境，修正调用后执行。规划工具测试使用匹配的系统 NumPy/SciPy；四个需要后端可执行文件路径的测试按其 CLI 入口运行。仿真工具首次因测试环境隐藏用户目录中的 `pymavlink` 而导入失败，恢复该依赖的可见路径、保持系统 NumPy 优先后，仅重跑失败项通过。未通过修改源码来绕过依赖问题。

构建有一条继承的测试代码编译器警告：GCC 对已明确 resize 为 2 或 3 的测试向量调用 `back()` 报可能溢出；对应联合轨迹测试通过。生产逻辑没有因此修改。

## 验证边界

这是同一源码树下的构建、单元/契约测试及隔离 ROS 测试验证；不代表已重新回放全部实飞 rosbag，不代表新的实飞成功。未部署 NUC、未启动飞行或遥控解锁等待。09-08 双门候选与 09-10 未恢复的已知限制继续以 [项目保存点](project-checkpoint-20260914.md) 为准。

本地完整构建日志和测试结果保存在 `analysis/main-integration-20260914` 分析目录，编译产物不提交到仓库。

# 2026-09-02：旧任务第二门下绕、第三门未穿复盘

最新进展见文末“继续修复：歧义 partial 与前景顺序”。前面保留问题发现及首轮候选的历史结果，不能将它们当作最新候选的回放结果。

## 状态与验收边界

- 用户确认障碍顺序为方框、方框、圆环，第二门完全从下边框外绕过。
- 本次没有成功穿三门。程序进入两次 `gate_cross` 不等于真实穿过两个门洞。
- 飞行使用旧控制 `123c97b2`，共享识别与影子 `fa8683e`，未启用连续轨迹接管。
- 本轮仅离线分析与局部修复，不解锁、不发送起飞命令，不改 PX4 参数。
- 新旧消费者都需要真实开口中心，未发现本质识别要求冲突。partial 的字段语义不兼容单列处理，不用伪造测量尺寸解决。

## 证据位置

原始文件已复制到 `/home/lenovo/uav/flight_data/20260902_185845/`：

- `gate_alignment_20260902_185845_877605/`：主 bag，157.704 秒，112964 条消息。
- `rolling_minco_shadow_fa8683e_20260902_185845/`：影子 bag，144.294 秒，42820 条消息。
- 对应两个 `.log`；`telemetry.json`；带源时间核对的 `frame_*.jpg`、`contact_*.jpg`。
- `depth_0111.8.bin` 等为原 depth 帧解码后的派生数据，不是人工生成场景。
- `shadow_admission_analysis.json`、`shadow_offline_debug.log` 为离线诊断，不能冒充原始飞行输出。

以下时间均相对主 bag 起点（北京时间 18:58:46.348）。

| 时间 | 任务状态/观察 |
| --- | --- |
| 105.416 | 第一门对准 |
| 106.416—109.216 | 第一次 gate_cross |
| 110.216—112.016 | 第二门对准 |
| 112.016—114.117 | 第二次 gate_cross，实际从下边绕过 |
| 115.717—148.117 | 第三门反复搜索/对准，没有第三次 gate_cross |
| 148.117 | Offboard 丢失，转 abort_landing |
| 152.618 | aborted；最终录到落地、未解锁状态 |

## 第二门：错误的门心，不是简单高度跟踪误差

`frame_0111.8.jpg` 中，raw pose 的源 header 与 depth 帧相差 0.000 秒；其投影落在下横梁以下的支撑区域。用当前头文件重新编译检测器重放同一深度帧：

| 检测路径 | partial（修复前） | 光学坐标中心 x/y/z（米） | 外宽/外高（米） |
| --- | --- | --- | --- |
| full | false | -0.017900 / -0.060422 / 1.080333 | 1.613944 / 1.122426 |
| locked | false | -0.022352 / -0.106677 / 1.085266 | 1.559530 / 1.018440 |

locked 输出与原始 pose 一致。原算法只要求大量点位于包围框的任意边上，没有分别验证四条边。横梁加支腿组成的三边结构也可能获得 full 身份，包围框中点随即冒充开口中心。

111.977 秒的 guidance 垂直误差约 -0.088 米，机体高度约 0.976 米，俯仰约 +0.367 度；112.016 秒进入穿越。控制器沿错误目标运动，不能靠统一增加高度偏置修复。

### 本轮最小修复

完整矩形要求四边分别有分布式深度支撑：每边六个区间，排除两个角部区间，至少三个内部区间各有两个点。缺边继续走原 partial 分支；partial 不能新获取目标，但已有身份的近距跟踪仍保留。

合成三边支撑用例在修改前失败，修改后通过；同尺寸四边正例和已有 partial 续跟测试保持通过（48 项）。真实 111.8 秒错误结构在 full/locked 两路均降为 partial；105.8 秒第一门 full 中心不变。

限制：这只阻止三边结构以 full 身份新建目标，**不是完整门洞安全证明**。如果先前已经错误确认过目标，partial 仍可能沿旧身份继续；必须核对完整序列，不能只凭单帧宣称消除了所有下绕。

### 整段开环重放后的发布决定：不切真机

在 localhost-only 的独立 ROS domain 中，向实际编译的 detector 发布原始深度帧（解压 compressedDepth）、camera_info 和原任务 state/epoch/expected_shape，100—146 秒按原速重放。没有发布任何飞控命令。第一门窗口仍有 14 条 guidance；第二门原对准窗口只剩 2 条，目标约 `(-0.54, -0.23, 2.78)` 米，而不是本应处理的近处第二门。这暴露了“前门不完整时更远候选仍能获取目标”的顺序风险。

此外，同一 111.8 秒错误中心转为 partial 后，guidance fallback quality 从约 0.507 升至 0.886，已确认身份仍可能续跟。两项风险未闭环，因此本补丁只保存为候选，不部署到 NUC，也不宣称旧任务已经修复。原任务控制参数与 NUC 运行版本保持不变。开环重放强制沿用原任务状态，不能推导修复后实际闭环航迹。

构建验证：`racing_perception_cpp` Release 成功；该包的 48 个 detector + 9 个 batch 单元用例均通过（colcon 汇总另含 2 个 test 容器，显示 59）。单元测试通过并未覆盖上述完整序列风险。

## 第三门：近距离视野裁切，尚不能由这轮 bag 验证修复后效果

114 秒后圆环已近，115.5 秒起多处帧上下边缘超出视野。有效 ring guidance 常见距离约 0.70—0.90 米，输出断续；后续搜索和对准交替，但没有第三次穿越。

这是第二门错误穿越之后的初始条件。先修正第二门入口，避免同时通过放宽圆环完整性、强制穿越或未经后方净空验证的倒飞来补偿。第三门仍需下一次真实飞行验证；若仍卡住，再用新 bag 判断是否需要提前保持观测距离/调整穿后停止位置。

## 影子：没有进入 MINCO 求解

原始影子录到 1241 个 selection/result，eligible_candidate_count 与 prefix_gate_count 全为 0，MINCO 状态为 NotAttempted。不能据此评价 MINCO 路径效果或求解速度。

2509 个检测批次含 329 个序列化候选。日志中的转换拒绝为：1071 次降级空批次、132 次形状覆盖不足、64 次 cropped ROI。注意：`STATUS_FLAG_REJECTED_CANDIDATE` **不会无条件拒绝含有效候选的整个批次**；当前 adapter 只因该标志拒绝已经空掉的批次，不应把所有正批次损失都归给此标志。

离线采用同一参数、原始 VIO 与 detection 两个话题、独立 ROS domain/localhost 重放并开启已有 DEBUG。观察到 19 个 track、428 条 track state，confirmed 均为 0。其单帧/保留中心误差界限约 0.121—0.347 米；确认条件比较的是“两帧中心差 + 两个不确定度”与 0.25 米上限。许多方框样本即便中心完全不动，两倍误差界限也已超限。圆环还有观测跳动、形状切换和质量限制，不能只归因于一个阈值。

另外，正批次中 full 方框样本的组合质量都低于当前 course 阈值 0.5；高质量 partial 又不能用于新建持久 track。消息明确说明不同形状的 quality 不可直接比较，所以不能未经标定地统一调低阈值。

### partial 接口的确定兼容问题（本轮不篡改契约）

partial fitter 使用 `max(visible_height, expected_height)` 补全；凡真正发生高度补全，返回高度必等于 nominal。typed serializer 和 adapter 却要求 measured outer height 严格大于 nominal opening height，因此这种补全必被拒绝。旧 guidance 能使用它，影子不能。

正确方向是区分已测外框范围、模型补全与完整开口证据，让 partial 只续跟已有身份。不能把推算尺寸改大一点冒充实测，也不能为让 MINCO 工作删掉不确定度约束。该接口修订需要独立测试与契约变更，暂不混入本次几何修复。

## 已修复的独立 guidance 漏洞（尚未归因本次）

tracker 对大跳变拒收时返回旧的 confirmed center；发布端仍可用当前帧 header 和 confidence 将它作为新 guidance 发出。现已增加 `observation_accepted`：拒收保留内部身份与确认计数，但不刷新接受时间，也不发布新的 legacy pose/normal/confidence/guidance；`guidance_valid` 与 `centered` 为 false。typed 原始候选不变，可接受观测恢复后正常发布，正常 partial 续跟仍受原空间关联约束。

回归用例先运行失败（拒收帧仍被当 accepted，并可形成 guidance），修改后全包 49 个 detector + 9 个 batch 用例通过，Release 构建通过。另用实际 ROS 节点与合成深度帧验证：确认目标后输入两帧空间跳变，raw batch 仍有两帧，但新增 guidance 与 normal 都为 0；恢复两帧合理观测后 guidance 恢复两帧。此集成验证在 localhost-only 独立域完成，不含飞控节点。

该漏洞本身确定存在；仍不能把它当成本次第二门的已证实主因，也不能据此宣称三门飞行成功。

## 后续顺序与真实验收

1. 完成当前 full/partial 修复的整段开环重放与构建；保存可回退版本，不动旧控制器参数。
2. 拒收观测的 freshness 修复已独立验证；下一步处理“前门不完整时不能跳选后门”、有歧义的 partial 中心不能续跟，再单独修订 typed partial 契约与影子确认诊断。几何候选在这些问题闭环前不切真机。
3. 由用户确认场地与飞行时机后，旧控制执行、影子旁路、两路录包继续。下一次必须以相机/门洞几何确认真实穿越，不能只看计数。
4. 第二门进入真实洞内、第三门完成穿越前，旧任务目标仍未完成；离线测试通过不等于真机三门通过。

## 继续修复：歧义 partial 与前景顺序

用户决定继续以本仓库为主，队友 fbd03b3 仅作参考，不切换成队友整套软件。此次未改 PX4 参数或旧控制器，也没有起飞；NUC 只新增独立候选构建，未切换原启动入口。

### 已实现

- 三边结构的可见高度超过 nominal 开口模型时，原 partial fitter 并未补全缺失边，只返回包围框中点。保留这个候选作本地前景结构证据，但 geometry/guidance confidence 为零，不能新获取或续跟已确认目标。真正按模型补全的 0.35 m 可见高度 partial 仍能续跟。
- 获取新门、未确认目标继续关联、超时后重新获取，均检查是否有较近的可信 partial 位于目标视线上。利用已有 normal/axis_x 求交，不把局部门宽高当相机 XY 尺寸。旁侧、低质量、非法尺寸及近深度同门别名不作阻挡。已确认目标的正常续跟不受新获取前景检查影响。
- 影子消息序列化同样拒绝零几何置信度的 partial，并标记 rejected candidate。否则仅把置信度置零，影子已有 track 的 partial 分支仍可能更新 last_seen。这不是两套识别需求冲突：两边均不能把无可靠开口中心的结构作为门位姿。

### 验证

- 独立测试先复现了“已确认目标继续使用下横梁支腿中心”，正例真实缺边补全通过；修改后负例通过，正例保持通过。
- 跳选后门测试先失败。内部审查又找出 provisional 直接关联绕过、倾斜前景误阻断两项问题；均增加 RED 测试后修正并复核。按用户既有选择，仅内部审查，未调用额外跨模型工具。
- 影子零置信 partial 序列化测试先失败，再修正。Release 构建成功，54 个 detector/continuation + 10 个 batch 测试通过，没有禁用测试。
- 真实 `depth_0111.8.bin` 的 full/locked 错误中心均保留为 structural partial、guidance=0；`depth_0105.8.bin` 的第一门 full 几何中心不变。
- `perception_offline_aperture_guard_v1.json/log`：同一 100—146 秒原始深度与任务状态、独立 localhost ROS 域重放。105—109.2 秒第一门有 13 条引导；109.2—112.016 秒原错误第二门对准窗口为 **0 pose、0 guidance**，原先跳选约 2.78 m 后门的输出不再出现。113.61 秒之后仍有输出，因录包此时已按原控制前移，不能将其解释为修复后的闭环航迹。
- 加入影子序列化保护后的最终节点回放 `perception_offline_aperture_guard_v2.json/log`：第一门窗口 15 条引导，第二门原错误窗口仍为 **0 pose、0 guidance**；收到 381 个 typed batch、84 个候选，零置信 partial 输出为 0。两轮回放按 wall-clock 节流，帧取样会稍有差异，不能用 13→15 宣称成功率提升。这里验证的是影子输入，不是 MINCO 已求解或可接管。
- 这 84 个 typed 候选中方框仅 1 个、圆环 83 个；方框完整几何观测供给仍不足。此次消除了无可靠中心 partial 的错误输入，**没有证明影子 track 已能确认，更没有证明 MINCO 效果改善**。

### 边界与下一次实飞关注点

这是证据支持的局部修复，不是三门成功验收。开环回放沿用原来的飞行位置/状态，不能模拟拒绝第二门错误目标后无人机重新搜索、升高及下一次看见门的过程。第一门有引导也不等于已经证明修复后闭环通过。

有意收紧了“缺一边且可见高度已超过开口模型”的续跟，此类帧即使来自真实门也需要重新获得完整/可补全证据；不能宣称所有 partial 场景都无退化。此次没有放宽穿越条件、写死门高/顺序或新增无净空证据的倒飞。

下一次必须核对第二门实际开口中心、无引导时旧搜索能否把门重新带入视野，再验证第三门。MINCO 仍旁路；真正补全的 partial 与 typed 外框尺寸契约、影子 track 确认门槛标定仍是独立未完成项。

### NUC 独立候选准备

- 代码版本 `713ac4a`，独立目录 `/root/docker_ws/candidate_worktrees/perception-713ac4a`，未覆盖旧 `rolling-minco-shadow-aed38dd` 或 `post-gate-continuity`。
- Release 构建完成（42.2 s），NUC 本机实际执行 54 个 detector/continuation + 10 个 batch 测试，全部通过，XML 位于新目录 `ros2_ws/.nuc_build/{detector_verified,batch_verified}.xml`。
- 新感知 install：`/root/docker_ws/candidate_worktrees/perception-713ac4a/ros2_ws/.nuc_install`。在临时 subshell 验证 source 优先级后，`racing_px4_control` 仍解析到 post-gate-continuity，`racing_perception_cpp` 解析到此候选，`racing_planning_ros` 仍解析到原 aed38dd 目录的 `.nuc_shadow_install`。
- NUC 上用 localhost-only 独立 ROS domain 91 启动该感知二进制 3 秒，真实输出 detector ready 后按预设 SIGINT 停止。这只验证运行依赖与参数初始化，不是相机识别或飞控运行成功。
- 原启动入口/录包脚本未改，未启动完整任务，未发送 PX4 命令。下一次三门验证需明确采用该 perception overlay，并核对本次门数及末门后的停止/降落配置；不要误用仓库中默认四门的旧辅助脚本。

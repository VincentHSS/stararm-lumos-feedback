# Software validation · 0.6.39

## 2026-11-30 公开发布复验

两个版本保持独立：本仓库为 **Lumos 力反馈 V1 0.6.39（8767）**；固定阻尼＋夹爪单向锁止位于 [独立仓库](https://github.com/VincentHSS/stararm-lumos-unloaded-damping)（8768）。本次仅在新源码目录整理发布，未修改原安装、私有 SDK、校准、设置或控制实现，未连接或驱动机械臂。

- 使用 Python 3.12 和 Node，公开源码运行 837 项测试：**830 项通过，7 项因未提供私有 SDK 源码按预期跳过**。网页检查已执行，无 Node 相关跳过。
- 为这 7 项另外提供本地获准的原始 SDK 源码后，**7 项全部通过**；包括固定源码哈希、补丁失败保留、软件模拟控制器的编译/GIL 语义，不加载真实机械臂控制器。
- 复制的 V1 控制实现与现有正常绑定完全匹配；只读核验未导入设备 SDK、未连接硬件。
- 教程本地链接、Bash 命令块、启动脚本语法及差异空白检查通过。
- 本次源码包排除私有 SDK 源码包/二进制、wheel、本机配置/绑定、校准、当前设置及运行数据；测试中闭端观察值改为合成输入。既有 Git 历史未重写。

公开包不再附完整 SDK pybind 测试原文。通常的软件检查为：

```bash
PYTHONPATH=src python -B -m unittest discover -s tests -q
```

若已获准使用对应**原始、未打补丁**的 SDK 源码，可另行运行精确补丁与模拟构造器回归：

```bash
LUMOS_SDK_TEST_SOURCE=/path/to/原始SDK/src/pybind_0825testfast.cpp \
PYTHONPATH=src python -B -m unittest discover -s tests \
  -p test_sdk_constructor_gil_patch.py -q
```

该可选输入不会放宽任何运行时 SDK 哈希或绑定检查。新电脑安装、实际跟随、J2/J3 未整定试用、夹爪运动和阻尼手感仍需现场验证，不能把软件通过当作实机验收。

## 既有版本验证记录


0.6.39 完整 837 项软件测试通过，无跳过；Ruff、JavaScript 模块语法和差异检查通过。
新增覆盖六轴原 signs 的严格保存、旧调参请求兼容、夹爪物理开度速度与首帧／单步限制，
以及姿态力矩热色、七轴失鲜清空、量程、标注与 CPU 配色。夹爪目标速度可独立配置；
此轮未连接真机，不代表实际夹爪速度、跟随效果或阻尼手感验收。

All 837 software tests passed without skips for 0.6.39. Ruff, JavaScript module
syntax and diff checks passed. Added coverage includes strict saving of the existing
six signs, legacy tuning payload compatibility, gripper opening-speed units and
first-frame/step limits, plus torque heat colors, stale clearing for all seven axes,
scale/label controls and CPU coloring. The gripper target speed is independently
configurable. No hardware was connected in this change; these checks do not establish
physical gripper speed, tracking performance or damping feel.

0.6.38 完整 825 项软件测试通过，无跳过；Ruff、JavaScript 模块语法和差异检查通过。
新增覆盖网页遥操作／逐轴力反馈参数、严格范围及类型检查、运行期间禁写、当前配置
原子保存、正常重新绑定、资源变化拒绝与失败回滚，以及草稿、双语和轮询交互。
未改变当前参数数值、跟随发送、映射、校准、限位或动力学。软件检查不代表真机
跟随效果、固定参数或阻尼手感已验收。

All 825 software tests passed without skips for 0.6.38. Ruff, JavaScript module
syntax and diff checks passed. Added coverage includes web teleoperation and per-axis
feedback parameters, strict type/range validation, writes blocked during sessions,
atomic current-setting saves, normal rebinding, resource-change rejection and rollback,
as well as drafts, bilingual controls and polling. Current parameter values, following
writes, mapping, calibration, limits and dynamics are unchanged. These checks do not
establish hardware tracking performance, tuning acceptance or damping feel.

0.6.37 完整 808 项软件测试通过，无跳过；Ruff、JavaScript 模块语法及差异检查通过。
新增覆盖显式未整定试用的绑定声明、与已整定资格分离的逐轴输出、最终输出边界、
正负残差、预热、模型与原生事件保护、功率限制及中英文界面状态。仅显式声明的
试用轴增加输出资格，不改变现有参数或运行保护；这些检查不代表完成固定参数
整定、空载误差消除、负载区分或真机手感验证。

All 808 software tests passed without skips for 0.6.37. Ruff, JavaScript module
syntax and diff checks passed. Added coverage includes explicit bound unmeasured
trials, per-axis eligibility distinct from tuning readiness, the final output boundary,
both residual signs, warmup, model and native-event guards, power limits and bilingual
status. Only explicitly declared trial axes gain output eligibility; existing parameters
and runtime guards are unchanged. These checks establish neither tuning completion,
unloaded-error removal, load separation nor hardware damping feel.

0.6.36 完整 792 项软件测试通过，无跳过；Ruff、JavaScript 模块语法及差异检查通过。
新增覆盖诊断六轴目标保持、夹爪沿原路径控制、限速恢复、原生事件暂停、停止清理、
七轴守零、非零上限中止，以及本机接口授权和异步状态发布。未改动力学、增益、
限位、映射或通信保护；这些检查不能证明真实 CAN 时序、固定参数或阻尼手感合格。

All 792 software tests passed without skips for 0.6.36. Ruff, JavaScript module
syntax and diff checks passed. Added coverage includes diagnostic arm target hold,
the original gripper path, rate-limited release, native-event pauses, stop cleanup,
zero damping, nonzero-cap rejection, local request authorization and asynchronous
state publication. Dynamics, gains, limits, mapping and communication guards are
unchanged. These checks do not validate physical CAN timing, tuning or damping feel.

0.6.35 完整 770 项软件测试通过，无跳过；Ruff、JavaScript 模块语法及差异检查通过。
新增覆盖逐轴资格、未审定轴最终守零、旧七轴资格兼容、正常绑定变化，以及离线工具
的逐轴输出声明。这些检查不验证固定参数、带载区分或真机阻尼手感。

All 770 software tests passed without skips for 0.6.35. Ruff, JavaScript module
syntax and diff checks passed. Added coverage includes per-axis eligibility, final
zero output on unreviewed axes, legacy all-seven compatibility, normal rebinding,
and per-axis output declarations in offline tools. These checks do not validate
physical tuning, load separation or hardware damping feel.

0.6.35 的逐轴资格只表达绑定配置中的整定范围：`not_measured` 七轴守零，
`partially_measured` 仅允许 `fixed_threshold_review.axes` 所列轴，`measured`
保留七轴全部具备资格的语义。部分资格仍受功率上限和运行条件限制，不能解释为
已有非零输出或真机手感通过；中英文页面均显示实际资格轴。此改动不增加动力学
补偿、滤波或自动学习，也不补齐与 B601 尚存的功率低通、运动估计和速度余量差异。

Version 0.6.35 represents the tuning scope declared in the bound configuration:
`not_measured` keeps all seven axes at zero, `partially_measured` permits only axes
listed in `fixed_threshold_review.axes`, and `measured` retains all-seven eligibility.
Partial eligibility still depends on power caps and runtime conditions; it establishes
neither nonzero output nor hardware feel. Both interface languages identify the
qualified axes. This change adds no dynamics compensation, filtering or automatic
learning, and does not close the remaining B601 power-filter, motion-estimation or
speed-allowance differences.

0.6.34 完整 761 项软件测试通过，无跳过；Ruff、JavaScript 语法与差异检查通过。
新增覆盖显式免按钮等待、无事件初态不伪造验证、真实锁定及不完整组撤销准入、
超时不恢复初态例外、旧配置兼容、正常绑定变化，以及固定阈值未整定时的最终守零。
这些测试不验证实际启动瞬态、静态残差、固定参数或阻尼手感。

All 761 software tests passed without skips for 0.6.34. Ruff, JavaScript syntax
and diff checks passed. Added coverage includes explicit startup without a button
event, truthful unverified state, revocation on locks/partial groups, no unknown-state
fallback after timeout, compatibility, normal rebinding and the unmeasured output
boundary. These checks do not validate physical startup, static residuals, tuning
or damping feel.

## 中文

未发布的固定整定门控修复：752 项有效软件测试通过。完整发现运行 752 项，其中
16 项因 Node 不在 PATH 跳过，随后用已安装 Node 单独补跑这 16 项并全部通过。
Ruff、修改后的 JavaScript 模块语法及差异检查通过。新增回归覆盖缺失／未整定状态、
实测声明字段约束、非零功率上限和残留功率不能绕过守零、保持原跟随发送及正常绑定。
离线比较继续观察残差，不把守零解释为模型改善。未发布或部署该修复；固定参数
仍未完成实机整定。见 [B601 代码与模型／单位审查](docs/b601-review.md)。

0.6.33 完整测试集共 748 项全部通过，无跳过。新增 47 项覆盖六轴历史对齐、中心差分、异步接收与量化、原始帧时效及窗口上界、时间跳变、历史缺口、门控重置、持续外载、独立夹爪、确认与功率升降速率、末端原生按钮仲裁、配置正常绑定变化、模型时间与当前姿态分离、双语页面状态，以及无硬件或文件副作用的异步对比工具。全源码 Ruff、JavaScript 模块语法和差异检查通过。实际本机 profile 的异步量化合成对比也通过，但未连接真机，未恢复非零阻尼；静态偏差、实测阈值、真实传感器内部时序和真机手感仍未验收。`aligned_rnea` 为显式选择，旧配置默认保留 `filtered_acceleration`。见[观察器说明](docs/observer-comparison.md)。

随后补充离线动态观察器对比：新增 10 项回归，连同固定阈值与动力学模型共 39 项相关测试通过。覆盖物理一致的加减速轨迹、单轴运动引起静止轴耦合残差、协议量化、持续外载保留、缺帧断段、异轴时间戳拒绝、长预热及模型无效时不能输出误导性的零结果，以及硬件与文件输出隔离。全源码 Ruff 和差异检查通过。本次未重复运行完整测试集。工具、测试和双语说明没有修改生产控制路径；未重启硬件、恢复非零功率或更新本机绑定。合成候选的残差下降只验证时序假设，不证明真机效果，也不解释完全静止后的持续偏差。使用方法见[离线观察器对比](docs/observer-comparison.md)。

```bash
PYTHONPATH=src:tests python -B -m unittest \
  test_dynamic_observer_comparison test_fixed_threshold_damping test_feedback_model -q
```

随后补充待机页面修复：运行状态尚未生成时，从连接配置读取固定阈值策略；当前运行状态优先。新增 1 项回归覆盖待机、启动及旧策略恢复，相关 9 项页面测试通过，JavaScript 语法、Ruff 和差异检查通过。本次补充仅重跑相关页面测试，未重复运行完整测试集。

0.6.32 共 690 项软件测试全部通过，无跳过。新增 25 项回归覆盖固定阈值策略的完整模型输入、独立夹爪、启动带载不被学成基线、运动中预热、固定死区及速度／加速度余量、逐轴确认及限幅、缺帧和重复帧归零、真实完整释放与首次成功跟随发送准入、无到位或静止依赖、重锁、无效配置及正常绑定变更、禁止重新采集，以及中英文页面状态和旧模式恢复。Ruff、JavaScript 模块语法、Shell 语法和差异检查通过。测试使用合成反馈，不进行真机采集；Lumos 固定阈值尚待实测确定，不代表空载阻尼或带载手感已验收。

0.6.31 发布前，665 项软件测试全部通过，无跳过。新增 15 项回归覆盖显式空载声明、接口鉴权、零上限及原生释放准入、排队与采集中状态变化、取消后不恢复旧参考或自动补学、基线引用替换、跟随会话与目标保留、连接状态锁顺序，以及中英文页面交互。Ruff、JavaScript 模块语法、Shell 语法和差异检查通过。重新采集仍只建立当前姿态附近的参考；这些测试不证明全空间空载分离或真机阻尼手感。

0.6.30 发布前，650 项软件测试全部通过，无跳过。新增 21 项局部参考回归覆盖受力使残差绝对值下降、双向与跨零变化、单次连续窗冻结、全七轴姿态和静止门控、原始夹爪速度、模型变化余量、固定死区不可绕过、独立预热和确认、缺帧／禁止输出／离开区域后的状态清除、有限卸载尾迹、功率上限以及原绝对残差通道兼容性。另有 2 项本机契约和绑定测试、1 项双语页面显示回归。Ruff、JavaScript 模块语法、Shell 语法和差异检查通过。局部邻域仍为工程假设；这些合成测试不证明全空间空载分离或真机阻尼手感。

0.6.29 发布前，626 项软件测试全部通过，无跳过。新增 20 项回归覆盖初始化前补齐在途组、阻塞预检和 SDK 初始化期间持续接收、同批完整组后新半组、真实缺帧与原异常传播、取消、单读者串口锁、接收预算和线程停止交接。保留原 250 ms 半组期限、完整六轴确认和阻尼／运动保护。软件复现可重现并修复初始化暂停接收导致的同类错误，尚未确认本次真机故障的实际帧到达时间，也未验证新版真机手感。

0.6.28 发布前，606 项软件测试全部通过，无跳过。Ruff、JavaScript 模块语法、Shell 语法及差异空白检查通过。新增 13 项回归覆盖六轴／夹爪分组准入与静止窗口、夹爪静差不再阻断已就绪六轴、J4 独立负载响应、公共条件不可被分组覆盖、首组完成后关闭采集且运行中不补学、故障全轴归零，以及中英文分组显示与稳定 DOM。到位阈值、物理范围、整臂动力学、原生按钮及 SDK 初始化保持原实现。

覆盖范围包括整臂动力学与坐标单位、映射、限位、滤波及目标限速；CAN 时效、故障、温度、位置跳变与 SDK/CAN 一致性；按钮协议、原生事件门控、会话所有权、取消和清理；实验功率与速率契约、加速度观察器和空载基线采集时机；实测边界余量与严格目标边界；网页配置边界、稳定 DOM 和草稿；三维已收样本插值、不外推、失鲜冻结、静止停帧；SDK 构造函数及原生量程修正的源码回归。

使用已安装依赖的 Python 3.12 环境，在源码根目录执行：

```bash
PYTHONPATH=src python -B -m unittest discover -s tests
ruff check src tests tools
node --input-type=module --check < src/stararm_lumos_feedback/web/app.js
node --input-type=module --check < src/stararm_lumos_feedback/web/viewer.js
bash -n scripts/*.sh
git diff --check
```

测试替换硬件通信，使用合成配置和临时目录，不要求连接或使能机械臂。Node 和 Ruff 是开发检查工具。当前公开包不附完整 SDK 原文；精确补丁回归使用上文的本地可选输入。三维资源的来源和哈希见 [SOURCE.json](src/stararm_lumos_feedback/web/models/lumos-touch-v3/SOURCE.json)。

软件测试通过不代表真机跟随、全姿态空载分离、带载响应、原生按钮仲裁或阻尼手感已验收。显示插值不会修复 CAN 缺帧。单姿态空载基线不能证明所有运动状态下均无误阻尼；剩余力矩不是准确末端力。`experiment` 仍为实验功能，`run` 需要另行审核的本机配置与授权。

## English

Unreleased fixed-tuning gate fix: 752 effective software tests passed. Full discovery
ran 752 with 16 skipped because Node was absent from PATH; all 16 subsequently passed
using the installed Node runtime. Ruff, changed JavaScript module syntax and diff
checks passed. Regressions cover missing/unmeasured status, review-field validation,
nonzero caps and retained power failing to bypass zero output, preserved following
writes and normal binding. Offline tools still compare residuals without interpreting
gated zero power as model improvement. This fix is not released or deployed; physical
fixed-parameter tuning remains incomplete. See the [B601 review](docs/b601-review.md).

All 748 tests passed without skips for 0.6.33. Forty-seven added regressions cover shared arm history, centered acceleration, asynchronous reception and quantization, original sample freshness and bounded windows, clock changes, gaps, admission resets, sustained external loads, independent gripper torque, confirmation and slew timing, late native-button arbitration, normal configuration rebinding, model-time versus current-pose telemetry, bilingual UI states and a hardware/file-free asynchronous comparison tool. Full-source Ruff, JavaScript module syntax and diff checks passed. The asynchronous quantized synthetic comparison also passed using the local profile, without hardware connection or nonzero damping restoration. Static discrepancies, measured thresholds, real internal sensor timing and physical damping feel remain unvalidated. `aligned_rnea` is explicit; existing profiles default to `filtered_acceleration`. See the [observer guide](docs/observer-comparison.md).

A subsequent offline observer comparison adds ten regressions; all 39 related comparison, fixed-threshold and dynamics-model tests passed with the targeted command above. Coverage includes physically consistent acceleration, coupled residuals on stationary joints, protocol quantization, sustained external loads, gap resets, rejected unequal axis timestamps, long warmup and invalid-model failures instead of misleading zero summaries, and hardware/file-output isolation. Full-source Ruff and diff checks passed; the entire suite was not rerun for this addition. The tool, tests and bilingual documentation do not change production control. No hardware restart, nonzero-cap restoration or local binding change was performed. Reduced synthetic residuals support the timing hypothesis but do not establish hardware performance or explain persistent fully stationary discrepancies. See the [offline comparison guide](docs/observer-comparison.md).

A subsequent idle-page fix reads the fixed-threshold strategy from connection configuration before a runtime report exists; an explicit runtime strategy takes precedence. One added regression covers idle, active and legacy transitions. All nine related UI tests, JavaScript syntax, Ruff and diff checks passed. Only the related UI tests were rerun for this addition, not the full suite.

All 690 software tests passed without skips for 0.6.32. Twenty-five added regressions cover whole-arm model inputs, the independent gripper, startup loads not becoming a learned baseline, warmup during motion, fixed deadzones and velocity/acceleration margins, per-axis confirmation and caps, zero output on gaps and duplicate frames, complete real release and the first successful follow send, no arrival or stationary-window requirement, relocking, invalid contracts and normal binding changes, rejected recapture, and bilingual fixed/legacy UI transitions. Ruff, JavaScript module syntax, shell syntax and diff checks passed. Tests use synthetic feedback with no hardware data collection. Lumos fixed thresholds still require measured tuning; these results do not establish unloaded separation or loaded hardware feel.

All 665 software tests passed without skips before the 0.6.31 release. Fifteen added regressions cover explicit unloaded declarations, endpoint authentication, zero-cap and native-release admission, changes while queued or collecting, cancellation without restoring an old reference or automatic learning, baseline alias replacement, preservation of the following session and targets, connection lock ordering, and bilingual page interaction. Ruff, JavaScript module syntax, shell syntax and diff checks passed. Recapture still establishes only a reference near the current pose; these tests do not establish unloaded separation across the workspace or hardware damping feel.

All 650 software tests passed without skips before the 0.6.30 release. Twenty-one local-reference regressions cover loads that reduce absolute residual, both directions and zero crossing, a single continuous reference window, seven-axis pose and stationary gates, raw gripper velocity, model-change allowances, the fixed-deadzone floor, independent warmup and confirmation, state clearing after gaps/inhibition/out-of-region conditions, finite unloading decay, caps and compatibility with the original absolute channel. Two contract/binding tests and one bilingual dashboard regression were also added. Ruff, JavaScript module syntax, shell syntax and diff checks passed. The local neighborhood remains an engineering assumption; synthetic tests do not establish unloaded separation over the whole workspace or hardware damping feel.

All 626 software tests passed without skips before the 0.6.29 release. Twenty added regressions cover pending-group completion, RX continuity through blocking preflight and SDK initialization, a new partial group following a complete group in one read, real missing frames and original exception propagation, cancellation, single-reader UART locking, receive budgets and stopped/joined handoff. The 250 ms group deadline, six-axis confirmation and existing motion/damping guards remain. The software reproduction fixes a matching error caused by interrupted startup reception; arrival times in the failed physical session and the new hardware behavior remain unverified.

All 606 software tests passed without skips before the 0.6.28 release. Ruff, JavaScript module syntax, shell syntax and diff whitespace checks also passed. Thirteen added regressions cover grouped arm/gripper admission and stationary windows, gripper arrival error without blocking a qualified arm, independent J4 load response, mandatory common admission, collection closing before output without later learning, common-fault zero output, and bilingual group status with stable DOM. Arrival tolerances, physical ranges, whole-arm dynamics, native-button handling and SDK initialization are unchanged.

Coverage includes whole-arm dynamics and coordinate conversion; mapping, filtering and target limits; CAN freshness and faults; temperature, position and SDK/CAN agreement; button protocols and native-event gating; session ownership, cancellation and cleanup; experimental power/slew contracts and baseline timing; measured margins versus strict command limits; web API and immutable policies; stable DOM and cap drafts; motion preferences; received-pose interpolation without extrapolation; stale freezing and idle rendering; and source regressions for the SDK constructor and motor-range compatibility patches.

Run the commands above from the source root in a Python 3.12 environment with dependencies installed. Tests replace hardware I/O and use synthetic configuration and temporary directories; they do not require connecting or enabling a robot. Node and Ruff are development tools. The whitespace check excludes the byte-exact upstream SDK fixture because its original trailing spaces are part of the fixed-hash input. Geometry provenance and hashes are recorded in [SOURCE.json](src/stararm_lumos_feedback/web/models/lumos-touch-v3/SOURCE.json).

These results do not establish acceptance of physical tracking, unloaded separation over all poses, loaded response, native-button arbitration or damping feel. Presentation interpolation does not repair CAN loss. A single-pose baseline cannot validate every moving condition, and residual torque is not accurate end-effector force. `experiment` remains experimental; `run` requires a separately reviewed local profile and authorization.

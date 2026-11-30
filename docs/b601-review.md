# B601 → Lumos implementation review / 实现审查

## 中文

本次首先审查现有实现，再修复固定阈值尚未整定却可以输出阻尼的问题。
保留 0.6.26 作为原手感对照。开发源码修改不等于已部署、完成硬件整定或真机验收。
不改变原校准、映射、方向、限位、跟随发送路径或三维显示。另按用户要求增加
显式绑定的免首次按钮等待选项，继续被动监听实际锁定／释放，见下文。

### 参考代码核验

- [B601 0.6.2，c4ce25e](https://github.com/VincentHSS/stararm-b601-rs-feedback/tree/c4ce25e)：本地提交一致。
- [Star-Arm 0.7.2，604d60b](https://github.com/servodevelop/Star-Arm-102/tree/604d60b/python-sdk/102-hd-to-b601-rs)：本地浅克隆没有该提交对象；已用该提交保存的 Git tree 清单逐一核对 `dynamic.py`、`dynamics.py`、`gravity.py`、`tuning.py`、`pyproject.toml` 的 Git blob SHA。两份现有快照均匹配。
- 两版的整臂模型、普通反馈观察器、夹爪观察器与调参常量相同。

参考实际链路为整臂动力学 → 各轴实测减理论 → 有符号残差低通 → 绝对值 →
固定死区及运动余量 → 逐轴连续负载确认 → 功率映射 → 功率低通 → 升降速率。
约 0.25 秒的新数据初始化不是静止基线，也不要求跟随到位。
夹爪独立使用自身电机力矩；六轴理论力矩仍包括模型内夹爪刚体的质量和惯性。

| 项目 | B601 实际代码 | 当前 Lumos 开发实现 |
| --- | --- | --- |
| 六轴模型 | 全链质量、重心、惯量和 q/v/a 耦合计算 | 同构；不平均分配、不孤立建模 |
| 残差 | 每轴实测减模型，先滤有符号值再取绝对值 | 相同 |
| 运动估计 | 新位置差分、速度滤波、差分加速度再滤波 | 电机速度差分低通；另有可选 `aligned_rnea` |
| 速度余量 | 饱和到设定最大余量 | 当前为线性系数乘绝对速度 |
| 功率响应 | 功率低通后再限制升降速率 | 当前只有升降速率限制 |
| 夹爪 | 自身电机力矩、独立观察器 | 自身电机力矩；新帧及模型失效处理仍与六轴共享部分生命周期 |
| 固定参数依据 | 参考硬件的常量 | 工程生成值只有量化死区、零运动余量和诊断标尺，不能当作实测整定 |

这些响应差异需要分别验证；本次不同时修改它们。也不复制参考硬件的特定近零位
屏蔽或自动 HOLD 例外。它们不是解释 Lumos 静态偏差的依据。

### 模型、坐标和力矩核验

1. `model.py` 正确变换惯性坐标，并将每个刚体的重力、平动惯性、角惯性贡献累加
   到所有祖先关节。对实际绑定 URDF，用独立 NumPy 正运动学／Jacobian 质量矩阵、
   势能梯度及 Christoffel 拉格朗日计算核对 40 组离线状态：重力最大差约
   `2.67e-10 Nm`，完整动力学最大差约 `2.99e-10 Nm`；所测质量矩阵正定。
   这验证给定参数的计算实现，不验证参数与实物完全一致。
2. 六轴 SDK→URDF 没有重复度／弧度转换。位置、速度、力矩方向及功率一致性检查
   相符。CAN T 按 12 位及所绑定电机范围解码，未发现重复比例或重复反号。
3. 实际 SDK 二进制路径将解码的 T 按同一关节方向写入力矩缓存；getter 返回缓存，
   没有再次减去动力学、乘力矩常数或减速比。不能将它误认为 SDK 已扣重力的残差。
   但驱动 T 与真实输出轴力矩之间的增益和摩擦，仍不能由软件路径证明。
4. 使用正装重力。按已确认装配，TypeLJ 已包含在完整 URDF，`payload=null`，
   无需再次索取质量资料或叠加夹爪质量。固定夹爪刚体是现模型的近似，不能因此
   直接认定它是偏差来源。
5. 发送侧 SDK 重力前馈系数不是反馈模型的标定依据。没有证据时，不把它乘到
   残差模型上，不随意改变力矩比例、机械零位、URDF 质量或重心。

真实静止时模型只剩 G(q)。时序对齐和惯量张量修改不能根治持续静态偏差。
机械／模型零位、电流估算力矩增益、静摩擦与方向迟滞、线缆影响、质量／重心
偏差仍需分离；只有历史绝对残差摘要不能识别这些因素。

### SDK 启动与模型检查的边界

审核 SDK 的 Python 绑定固定使用 MIT 模式。原生构造会使能电机并启动输出；
mode 0 每轮使用当前采样姿态、零目标速度、非零 P/D 和所配重力前馈，
并不捕获固定保持姿态。Python 在构造返回并检查反馈后才写入当前姿态种子。
这一先后关系需要单独审查，不能因 Leader 普通阻尼为零就认为 Follower 尚无输出。
公开接口没有构造前预置保持目标、延迟使能再显式激活的入口。
MIT 命令中的力矩字段只是前馈，不包含电机内部 P/D；回报力矩则来自独立解码。
实际编码器还会将 Kp/Kd 分别限幅到 `0…500`／`0…5`，因此核对耦合启动时应使用
报文中的实际增益，不能直接用 YAML 中超过编码范围的值。两种力矩字段瞬时不相等
不能直接证明力矩比例错误。
见 [SDK 启动审查](sdk-startup-review.md)。

`commissioning_defaults.py` 从 SDK 的 `pos_vel_mode` 加减速参数派生
`max_acceleration`。例如 J4 的工程初值为 `max(2×22, 8×(60/4095)/0.01)=44 rad/s²`。
实际原生初始化仅在 POS_VEL 模式写入这组 ACC/DEC；MIT 启动不受它们直接约束。
因此该值是模型检查的工程范围，不是已核实的机械额定加速度。逐帧驱动速度差分
越界也不等于已独立测出机械加速度，仍须结合位置变化、量化区间及同源接收时序分析。

工程 `monitor` 保留逐帧导数检查，失败会中止会话；工程 `follow` 不运行该模型检查
或动力学观察器；`experiment` 使用工程 follow 的接收路径，再由观察器检查模型范围，
模型失效时普通阻尼守零。通信、故障、温度、实测位置／速度／跳变和夹爪检查另行存在。
这些模式差异不能作为切换模式、提高门槛或宣称异常已解决的依据。启动瞬态没有形成
稳定、无支撑的空载样本前，不能用于固定死区整定；修正启动问题也不能代替静态残差辨识。

### 本次最小修复

`fixed_threshold_status` 过去仅存在本机配置，没有进入输出判定。本次让缺省或
`not_measured` 状态继续观察模型、有符号残差和阈值，但阻尼请求及负载确认保持零，
输出接口再次守零。`measured` 必须同时有一次性 `fixed_threshold_review.basis`
说明，并通过既有本机配置及源码绑定。该声明不能代替真实测量；本机参数不能因为
此修复而自动标记已整定。旧启动参考保持兼容，不恢复为固定模式的前提。

0.6.35 可用 `partially_measured` 如实声明已完成整定的部分轴：review 恰好包含
非空 `basis` 和 `axes`，后者为 1–6 个不重复整数索引（0–5 对应 J1–J6，6 为夹爪）。
未列出的轴功率和负载确认保持零；所列轴仍受功率上限、模型有效性、预热和原有
运行条件限制。`measured` 仍表示七轴全部具备资格；`fixed_threshold_ready_axes`
报告逐轴资格，`fixed_threshold_ready` 只有全七轴具备资格时为 true。资格声明不
等于实测数据、非零输出或手感验收，不改变整臂计算，也未实现表中尚缺的 B601
功率低通或饱和速度余量。不能把单轴整定扩写为整臂验证完成。

参考 `feedback.zh.md`／`feedback.md` 的字段约束。任何源码、模型、策略变化均正常
重新生成绑定，不手改哈希。未整定的离线比较仍比较有效模型和预热后的残差；实际
控制器预测功率为零，不能为了得到非零合成曲线伪造已整定状态。
绑定只证明文件一致。模型、坐标、力矩比例、观察器或策略变化时，应先恢复
`not_measured` 并复核原整定是否仍适用，不能只重绑后沿用旧的已整定声明。

### 显式启动与按钮事件

仅固定模式可将 `experimental_damping.native_button_startup_required` 显式绑定为
`false`；省略仍为 `true`。`native_button_required` 保持 `true`，原生板并未被禁用。
新选项不等待 ping 或初次原生组，但始终被动监听，也不伪造 `verified` 或 `locked`。
真实锁定或半组使新跟随目标和六轴软件写入暂停；原有半组期限继续有效，完整真实
释放组才恢复。尚未观测到任何组时，用户明确启动允许软件接管；command 24 的
零功率 `0x10` 本身就是释放模式，因此可能解除启动前未观测到的锁定。
收到锁定后必须禁止软件写六轴，而不是发送零功率覆盖按钮。此选项只改变首次
按钮等待，不把未整定状态变成已整定，也不绕过其他运行保护。

### 下一阶段：一次性实机辨识和固定整定

1. 使用已有零普通阻尼的跟随／监视路径，保留原生锁住／释放、通信、故障、温度、
   真实限位和起步保护。运行数据只在内存；不自动扫描，不保存 CSV、日志、快照
   或参数历史。诊断中的静止窗口是本次辨识步骤，不是以后每次启动的条件。
   0.6.26 网页发布序号不是 CAN 帧序号；部分最新测量字段可能覆盖尚未更新的
   模型字段。静态窗口要按发布序号去重、拒收失鲜状态，并核对
   `实测−模型≈残差` 和 SDK→URDF 坐标一致性。通过也不证明各轴共同采样时刻；
   不对网页位置重新差分或据此验收动态峰值。动态定量验证需同源 CAN 时序。
2. 在多个可达且安全的姿态，以相反方向缓慢接近同一姿态，静止后比较有符号
   实测力矩、G(q)、RNEA−G(q)、原始／滤后残差及 q/v/a。同姿态方向差提供迟滞
   线索；随姿态变化的共同项提示比例、零位或模型问题，但不单凭相关性断言根因。
3. 若怀疑力矩增益／符号，用方向和施加位置可控的外载对照确认。多姿态回归只能
   提供候选解释；不同时从同一组残差拟合质量、零位、摩擦和力矩增益并宣称唯一解。
   不需要新的厂家质量资料，也不把阻尼残差当作准确称重或末端测力。
4. 静态问题解释到足够程度后，按预期速度范围低速双向往返、再检查加减速阶段，
   分开确定各轴固定死区、速度／加速度余量、满功率标尺、确认时间和响应速率。
   留出独立姿态与运动片段检查空载不误触发、已知接触仍可分离；若无法分离，应
   回查模型／摩擦／传感估算，不继续扩大死区。
5. 仅保存审查后的本机当前参数及正常绑定。逐轴从低功率检查加载、卸载及延迟，
   再比较需要单独实施的功率低通和速度余量饱和。卡顿另外定位；循环达到约 100 Hz
   不是跟随或三维显示流畅的证据。

## English

The review precedes a narrow fix for unmeasured fixed thresholds producing damping.
Keep 0.6.26 as the physical comparison. Development edits are neither deployment nor
hardware tuning/acceptance. Calibration, mapping, directions, limits, following writes
and the 3D presentation remain outside this change. A separately bound option requested
by the user removes the initial button wait while retaining passive native-event handling.

### Verified references and differences

The local B601 repository matches `c4ce25e`, version 0.6.2. The Star-Arm shallow
clone lacks the `604d60b` commit object; the saved tree for that commit matches the
Git blob hashes of `dynamic.py`, `dynamics.py`, `gravity.py`, `tuning.py` and
`pyproject.toml` in both available snapshots, version 0.7.2. Their model, arm/gripper
observers and tuning constants match.

The reference computes coupled whole-arm dynamics, subtracts it per axis, filters
signed residuals, takes their absolute values, applies fixed deadzones and motion
allowances, confirms load independently, maps power, low-pass filters power and
limits rise/fall rates. Fresh-data initialization is not a stationary baseline.
The gripper uses its own motor torque; its modeled rigid-body mass still contributes
to arm dynamics. Lumos already has the same coupled model and residual structure.
Its velocity source/acceleration estimator differs, its speed allowance is linear
rather than saturated, and it lacks the reference's separate power filter. Gripper
signal compensation is separate, while some freshness/model-failure lifecycle is
still shared. These are separate follow-up issues, not explanations of static bias.
Do not copy reference-specific near-zero masking or automatic HOLD exceptions.

### Model and unit evidence

An independent NumPy FK/Jacobian mass-matrix, potential-gradient and Christoffel
Lagrangian calculation checked the actual bound URDF over 40 offline states. Maximum
gravity/full-dynamics differences were approximately `2.67e-10`/`2.99e-10 Nm`, with
positive-definite sampled mass matrices. This validates computation for supplied
parameters, not their physical accuracy. Coordinate/inertia transformations and
whole-chain upstream accumulation are consistent; no isolated-joint or evenly
distributed-load model is used.

CAN torque is decoded once from the 12-bit field with bound motor ranges and joint
signs. SDK→URDF coordinates have no repeated degree/radian conversion. Inspection of
the actual SDK binary shows decoded, signed T copied to its torque cache and returned
by the getter, without subtracting dynamics or multiplying torque constant/gearing
again. Driver torque estimation gain and friction remain physical uncertainties.
The upright gravity and confirmed complete TypeLJ assembly are retained with no extra
payload. Do not infer missing gripper mass or apply the SDK's command-side gravity
feedforward multiplier to the feedback model.

At genuine rest the model is G(q). Alignment or inertia-tensor changes cannot cure
persistent static bias. Mechanical/model zero mismatch, estimated-torque gain,
friction/hysteresis, cables and mass/COM error remain possible contributors; absolute
residual summaries alone cannot identify their causes.

### SDK startup and model-check boundaries

The reviewed Python binding fixes the native controller to MIT mode. Construction
enables motors and starts output; mode 0 repeatedly uses the current sampled pose,
zero desired velocity, nonzero P/D and configured gravity feedforward, rather than
capturing a fixed hold pose. Python seeds the current pose only after construction
returns and feedback checks pass. Zero ordinary Leader damping therefore does not
mean the Follower is unpowered. The public interface has no pre-construction hold
target or deferred-enable/explicit-activate entry point. MIT command torque is
feedforward only, excluding the motor's internal P/D; feedback torque is decoded
independently. The encoder also clamps Kp/Kd to `0…500`/`0…5`, so coupled-startup
analysis must use gains decoded from commands rather than out-of-range YAML values.
An instantaneous command/feedback torque difference alone does not prove a scale
error. See the
[SDK startup review](sdk-startup-review.md).

`commissioning_defaults.py` derives `max_acceleration` from the SDK's `pos_vel_mode`
ACC/DEC values. For example, the J4 engineering initial value is
`max(2×22, 8×(60/4095)/0.01)=44 rad/s²`. Native initialization writes those settings
only in POS_VEL mode; they do not directly constrain MIT startup. This is an
engineering model-check range, not a verified mechanical acceleration rating.
An excessive frame-to-frame driver-velocity derivative is not an independent
measurement of mechanical acceleration; position changes, quantization intervals
and common-source receive timing still require analysis.

Engineering `monitor` retains the frame-level derivative check and stops the session
on failure. Engineering `follow` runs neither that model check nor the dynamics
observer. `experiment` uses the engineering follow receive path, then checks model
range in its observer and zeros ordinary damping on invalidity. Communication,
fault, thermal, measured position/velocity/jump and gripper checks exist separately.
These differences do not establish a fix by switching modes or raising a threshold.
Startup transients cannot tune fixed deadzones before stable unsupported unloaded
samples exist; fixing startup does not replace static-residual identification.

### Narrow fix and staged identification

Previously `fixed_threshold_status` was not read by the output path. Missing or
`not_measured` now retains model/residual/threshold observation while forcing damping
power and load confirmation to zero, including at the output boundary. `measured`
also requires a one-time `fixed_threshold_review.basis` statement, bound with current
configuration and source. It does not prove measurement or authorize marking current
parameters measured. Startup-reference compatibility remains; fixed mode does not
collect a startup baseline. Normal rebinding is required after changes; hashes are
never manually bypassed. Offline comparisons retain valid warmed model observations
and report zero gated power without inventing measured status.

Version 0.6.35 permits a truthful subset declaration with `partially_measured`.
The review contains exactly a nonempty `basis` and `axes`: 1–6 unique integer indices,
0–5 for J1–J6 and 6 for the gripper. Unlisted axes keep power and load confirmation
at zero; listed axes remain subject to caps, model validity, warmup and existing
runtime conditions. `measured` still means all seven axes are qualified.
`fixed_threshold_ready_axes` reports individual eligibility; `fixed_threshold_ready`
is true only for all seven. This declaration is neither measured data, nonzero output
nor hardware-feel acceptance. It changes no whole-arm calculation and does not add
the missing B601 power low-pass filter or saturated speed allowance. Single-axis
tuning must not be reported as whole-arm validation.

Binding proves file identity only. Model, coordinate, torque-scale, observer or policy
changes require restoring `not_measured` and reviewing applicability of prior tuning;
rebinding alone does not renew its physical validity.

Only fixed mode can explicitly bind `experimental_damping.native_button_startup_required`
to `false`; omission remains `true`. `native_button_required` remains `true` and native
RX parsing stays active. The new option skips the initial ping/event wait without
fabricating `verified` or `locked` state. A real lock or partial group pauses new
following targets and six-axis software writes; the original partial-group deadline
still applies and a complete real release is needed to resume. Before any group is
observed, explicit user startup authorizes software takeover. Command 24 zero power
uses release mode `0x10`, so the first software command can release an unobserved
pre-start lock. Once a lock is observed, arm writes must be withheld instead of sending
zero-power release commands. This option changes initial waiting only; it neither
marks thresholds measured nor bypasses other runtime guards.

Use the existing following/monitor path with zero ordinary damping and all native,
communication, fault, thermal, actual-limit and startup protections. Keep diagnostics
in memory, without CSV, logs, snapshots or parameter history. In the 0.6.26 API,
publication sequence is not CAN sequence; latest measurements can coexist with older
model fields. Deduplicate publications, reject stale state, and check measured minus
model against residual and SDK→URDF position agreement. Even these checks do not
prove common acquisition time. Do not differentiate web positions or accept dynamic
peaks from web polling; quantitative dynamics requires common-source CAN timing.
The operator approaches
several safe poses slowly from opposite directions; compare signed measured torque,
G(q), RNEA−G(q), raw/filtered residual and q/v/a after settling. These are one-time
identification windows, not future startup requirements. Direction differences hint
at hysteresis; pose-dependent common terms suggest model/zero/gain effects without
uniquely identifying them. Controlled-direction external-load comparisons can help
check scale/sign. Do not jointly fit every unknown to one residual dataset or claim
accurate weight/end-effector force. No new manufacturer mass data is required.

After resolving static discrepancies sufficiently, use slow bidirectional movement
and then acceleration/deceleration to tune each axis's deadzone, motion allowances,
full-output scale, confirmation and response. Validate on independent poses/motions
and controlled contacts. If unloaded and loaded residuals cannot be separated, return
to the physical/model uncertainty instead of increasing deadzones. Save only reviewed
current local settings and normal bindings. Progress axis by axis from low output;
evaluate power filtering and saturated speed margins separately. Investigate stutter
separately: an approximately 100 Hz software loop does not prove smooth following or
visualization. Software tests and nonzero power requests are not physical acceptance.

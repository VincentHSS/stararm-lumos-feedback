# Offline dynamic-observer comparison

## 中文

### 0.6.33 可选时序修正

实验契约 `commissioning.experimental_damping` 可显式选择以下字段；这是现有
完整配置中的片段，不替代其他授权、型号、范围、校准和策略字段：

```json
{
  "threshold_mode": "fixed",
  "local_reference_enabled": false,
  "dynamics_observer": "aligned_rnea"
}
```

省略 `dynamics_observer` 或设为 `filtered_acceleration` 保留原实现。
`aligned_rnea` 仅支持固定阈值，不能与启动参考或局部参考组合。更换该字段或
源码后须通过正常检查重新生成绑定；网页不能切换算法。独立部署应保留原校准，
使用新版本自己的配置与正常生成的绑定；准备文件不表示已启动或验证硬件。

新观察器读取同一只收 CAN 监视器中每轴至多 256 条已接收历史，将六轴位置、
速度和力矩线性插值到同一个历史时刻 `t`。加速度为
`[v(t+h) − v(t−h)] / (2h)`，其中 `h = 1 / session.fps`。
`t+h` 不晚于本轮通过原始保护的最慢轴回包，不外推，不使用后来才收到的帧。
窗口两端及插值所用真实帧必须仍满足原始时效、位置、速度、温度和连续性条件；
`2h` 必须小于六轴最短时效限值。对齐加速度仍受原模型上限约束。
最新真实反馈的加速度低通检查保留，但该延迟信号不再用于六轴模型计算。

整臂 RNEA、残差绝对值映射、逐轴固定死区及运动余量、确认和升降速率继续使用，
不学习或减去负载。残差滤波与确认使用共同观测时刻的实际间隔，功率变化还受
当前真实反馈间隔限制，不能通过历史追赶获得大步输出。夹爪继续使用自身当前
电机力矩，不进入六轴模型。失鲜、重复观测、历史缺口、按钮锁住或门控未准入时
清除实验输出与确认，重新建立历史窗口和预热；跟随仍使用当前真实反馈。
原模型计算异常与当前硬件故障保持原停止路径。

时间对齐使用 SocketCAN 内核接收时间，时效仍使用原始单调时间戳，不用插值
刷新帧龄。两次读取时钟的转换抖动容差为 1 ms；明显时钟跳变会暂停阻尼。
这不证明厂家内部位置、速度和力矩估计本来就是同步的，也不修复机械摩擦、
电机力矩标定或 URDF 参数误差。观察窗口增加约 `h` 加最慢回包年龄的延迟。

遥测 `aligned_dynamics` 保存共同模型输入、来源序号、时间及延迟。页面六轴
实测力矩、模型和残差采用该共同时间；`current_measured_nm` 保留当前原始力矩，
`q_sdk`、`q_urdf` 和三维姿态保持当前反馈。中英文页面显示所选策略和观测延迟。

有相位差的 CAN 源和协议量化可通过以下命令离线对照；只输出终端摘要，不连接
硬件。两条控制器使用独立内存配置和功率设置，本机配置不被改写：

```bash
PYTHONPATH=src python -B tools/compare_aligned_observers.py \
  --profile /actual/path/commissioning.local.json --quantized
```

**本版尚未进行真实 CAN 对齐验证或真机阻尼验收。** 固定阈值仍需实测确定；
已存在的持续静态偏差不能用这项时序修正解释。

### 原始时序问题复现

`tools/compare_dynamic_observers.py` 用物理一致的合成轨迹比较当前实验阻尼
观察器与一个诊断候选。它只读取模型和配置，输出终端摘要；不连接硬件、
不导入原生控制器、不改功率设置，也不保存遥测文件。

在安装项目依赖的 Python 3.12 环境中，从源码根目录运行：

```bash
PYTHONPATH=src python -B tools/compare_dynamic_observers.py \
  --profile /actual/path/commissioning.local.json \
  --axes 3 --frequency 0.5 --amplitude-deg 20 --duration 8 --quantized
```

配置须通过 `Profile(..., purpose="experiment")` 离线检查，并显式使用
`threshold_mode="fixed"`，观察器须为默认的 `filtered_acceleration`；对齐策略
使用前面的新对比工具。工具不会替用户修改策略或生成绑定。采样频率
来自配置关联 session 的 `fps`。默认绕 URDF 各轴行程中点运动，
`--center-deg` 可指定六轴模型坐标中心，`--axes` 是从 1 开始的关节编号。
这些都是合成输入，不会发送给机械臂。

轨迹的姿态、速度和真实加速度来自同一解析函数；合成电机力矩由同一个
整臂模型计算，并可通过 `--load-nm` 加上六轴恒定外部力矩。
`--quantized` 按配置中的协议范围模拟 16 位位置、12 位速度和力矩的
理想最近码量化。`--gap-at` 与 `--gap-duration` 可模拟采样中断。

当前生产路径先对差分加速度低通，再计算模型力矩，最后滤波剩余力矩。
当前力矩与延迟的模型加速度可能不同步；因此即使合成模型完全正确且无外力，
一个关节加减速也可能在其他关节产生耦合残差。诊断候选将未低通的速度差分
用于整臂模型，再使用现有剩余力矩滤波。它用于量化这项时序误差，
没有接入真实控制输出。

结果分别列出两条路径的最大滤波残差，以及生产路径在独立内存功率上限下的
预测 mW。预测值不是已发送命令，也不是实测阻力。候选没有功率输出路径。
`hardware_output` 始终为 `false`；本机网页及七轴上限不受影响。

此对比只使用同步合成帧。候选拒绝不同轴时间戳不一致的数据，并在长间隔后
清空状态，避免跨缺帧差分。真实 CAN 的异步到达、速度估计延迟、摩擦、
电机力矩标定和 URDF 物理参数误差均不在此验证范围内。量化模拟也不是厂家
固件噪声模型。差分仍有离散误差；候选不能仅凭合成结果用于真机。
运动时序问题不能解释完全静止数秒后仍持续存在的力矩偏差，也不能证明
实际固定阈值或空载手感已合格。

## English

### Optional timing correction in 0.6.33

The existing `commissioning.experimental_damping` contract may explicitly select
the JSON fragment above. It does not replace the complete authorization, hardware,
range, calibration or policy fields. Omitting `dynamics_observer`, or selecting
`filtered_acceleration`, preserves the existing implementation. `aligned_rnea`
requires fixed thresholds and cannot use startup or local references. Changes to
this field or source require normal checking and rebinding; the web page cannot
switch algorithms. A separate deployment preserves calibration and uses its own
version-specific profile and normally generated binding. Preparing those files
does not start or validate hardware.

The observer reads at most 256 accepted samples per axis from the existing passive
CAN monitor. Six-axis position, velocity and torque are interpolated at a shared
historical time `t`; acceleration is `[v(t+h) − v(t−h)] / (2h)` with
`h = 1 / session.fps`. The end `t+h` cannot exceed the oldest axis in the protected
current snapshot. No extrapolation or later received samples are used. Every
stencil/interpolation source retains the original age, position, velocity,
temperature and continuity bounds. `2h` must be less than the shortest arm age
limit, and aligned acceleration retains the model limit. The latest raw feedback's
low-pass acceleration guard remains, but its delayed signal no longer enters the
six-axis model.

Whole-arm RNEA, absolute residual mapping, independent fixed deadzones and motion
allowances, confirmation and slew limits remain. No load is learned or subtracted.
Residual filtering and confirmation use elapsed shared observation time; physical
power steps are also bounded by the current real-feedback interval, preventing
history catch-up from granting larger steps. The gripper uses its own current
motor torque and stays outside the arm model. Stale/repeated observations, history
gaps, native locking or missing admission clear experimental output and
confirmation, then require a new window and warmup. Following still uses current
real feedback. Model evaluation exceptions and current hardware faults retain
their existing stop paths.

Alignment uses SocketCAN kernel receive time, while freshness uses original
monotonic sample stamps. Interpolation never refreshes sample age. Separate-clock
conversion jitter has a 1 ms tolerance; a significant discontinuity pauses
damping. This does not establish synchronization inside the motor firmware or
correct friction, motor torque calibration or physical URDF errors. Observation
delay is approximately `h` plus the oldest current feedback age.

Telemetry `aligned_dynamics` records model inputs, source sequences, time and
delay. Displayed arm measured/model/residual torque shares that time;
`current_measured_nm` retains latest raw torque, while `q_sdk`, `q_urdf` and the 3D
pose remain current. Both interface languages show observer selection and delay.

Use `tools/compare_aligned_observers.py` with the command above to compare staggered
synthetic CAN sources with optional protocol quantization. It prints only a
console summary, uses independent in-memory profiles/caps and never connects
hardware or modifies the local configuration.

**Real CAN alignment and physical damping have not been validated for this
revision.** Fixed thresholds still require measured tuning. This correction does
not explain persistent fully stationary discrepancies.

### Reproducing the original timing issue

`tools/compare_dynamic_observers.py` compares the current experimental damping
observer with a diagnostic candidate using physically consistent synthetic motion.
It reads the model and configuration and prints a console summary. It neither
connects hardware nor imports a native controller, changes caps or saves telemetry.

Run the command above from the source root with project dependencies installed in
Python 3.12. The profile must pass offline `Profile(..., purpose="experiment")`
validation and explicitly select `threshold_mode="fixed"`. The tool does not
change the policy or generate a binding. This original comparison requires the
default `filtered_acceleration` observer; use the new tool above for aligned
profiles. Sampling uses the associated session's
`fps`. Motion defaults to the middle of each URDF joint range; `--center-deg`
specifies six model-coordinate centers and `--axes` uses one-based joint numbers.
All trajectory arguments are synthetic inputs and are never sent to a robot.

Position, velocity and true acceleration come from the same analytic trajectory.
Synthetic motor torque is computed with the same whole-arm model; `--load-nm`
adds a constant six-axis external joint torque. `--quantized` applies ideal
nearest-code rounding at the configured protocol ranges: 16-bit position and
12-bit velocity and torque. `--gap-at` and `--gap-duration` simulate missing samples.

The production path low-pass filters differentiated acceleration before computing
model torque, then filters the residual. Current torque and delayed model
acceleration can become misaligned. Even with a perfect synthetic model and no
external load, acceleration of one joint can produce coupled residuals on other
joints. The diagnostic candidate uses unfiltered velocity differences in the
whole-arm model, followed by the existing residual filter. It measures this timing
effect without entering the hardware output path.

Results report peak filtered residuals for both paths and predicted production
mW using separate in-memory caps. Predicted values are neither sent commands nor
measured resistance. The candidate has no power output path. `hardware_output`
is always `false`; the dashboard and its seven live caps are unaffected.

Only synchronous synthetic frames are supported. The candidate rejects unequal
per-axis timestamps and clears state after long gaps instead of differentiating
across missing feedback. Asynchronous CAN arrivals, velocity-estimation latency,
friction, motor torque calibration and physical URDF errors remain unvalidated.
Ideal quantization is not a firmware noise model. Finite differences retain
discretization error, and synthetic improvement alone does not qualify the
candidate for hardware use. Motion timing cannot explain torque discrepancies
that persist after several seconds fully at rest, nor does this comparison
validate physical fixed thresholds or unloaded feel.

# StarArm → Lumos 力反馈 V1

**当前版本：0.6.39。这里是力反馈 V1，使用 8767 端口；固定阻尼与夹爪单向锁止是另一个独立项目，使用 8768。**

| 项目 | 地址 | 用途 |
|---|---|---|
| 本仓库：Lumos 力反馈 V1 | <http://127.0.0.1:8767/> | 遥操作、整臂模型与剩余力矩监测、逐轴实验阻尼 |
| [Lumos 固定阻尼与夹爪单向锁止](https://github.com/VincentHSS/stararm-lumos-unloaded-damping) | <http://127.0.0.1:8768/> | 与负载无关的固定阻尼，以及夹物后的夹爪闭合方向锁止 |

两者有独立代码、配置和启动入口。不同网页端口不表示可以同时控制同一机械臂；切换项目时先正常停止当前硬件会话。不要混用配置、绑定或设置文件。

## 当前功能与验证边界

本项目沿用 [StarArm102 → Lumos 遥操作](https://github.com/VincentHSS/stararm102-lumos-lerobot) 的通信、配对映射、限位和输入滤波，面向电机式 StarArm 102 主臂、Lumos 六轴从臂及 TypeLJ 夹爪。

J1–J6 使用整臂模型计算预计空载力矩，再将实测力矩与模型的差值用于逐轴阻尼策略；夹爪独立处理自身电机力矩。当前本机 V1 是 **J2/J3 粗固定阈值阻尼试用**，这两轴尚未完成实机整定。其他轴的已有局部试用结果也不等于六轴动态残差路径、完整工作空间或精确测力已验收。

这里的“固定”是**固定阈值**：请求功率仍取决于残差、确认状态和功率上限，并非另一项目的恒定阻尼。空载模型误差可能产生阻尼，小接触或反向载荷可能被掩盖。剩余力矩含摩擦和模型误差，不能直接换算为准确末端力或重量；mW 是 Leader 请求值，不是实测机械阻力。

0.6.39 网页支持六轴方向 ±1、夹爪目标速度 1–80 mm/s、跟随与滤波参数，以及实测扭矩标注和热色。方向、速度和策略编辑要求会话停止并正常重新绑定；这些编辑功能不代表物理效果通过。当前实验路径关闭软件及自动 HOLD，不能当作夹爪单向锁止版本使用。

## 启动入口

原电脑已经安装 **“Lumos 力反馈 V1”** 图标。也可在原电脑执行：

```bash
"$HOME/.local/bin/stararm-lumos-feedback-open"
```

这个本机入口启动或复用 0.6.39 的 8767 网页，并打开浏览器；不会自动启动硬件。它指向原有安装目录，不会因克隆本仓库而改用新副本。

新电脑或源码副本先按 [环境安装](docs/INSTALL_V1.md) 准备独立环境、匹配的私有 SDK、校准和正常绑定，再在仓库根目录执行：

```bash
export PYTHON_BIN="$PWD/.runtime-env/bin/python"
export FEEDBACK_PORT=8767
bash scripts/run_feedback.sh serve --settings configs/current.caps.local.json \
  --button-settings configs/current.button-board.local.json
```

手动打开 <http://127.0.0.1:8767/>。**源码脚本默认是 8766，以上显式设置为 V1 的 8767。** `serve` 仅启动本地网页；在网页选择“启动基础跟随”“跟随并监测”或“启动实验阻尼”才进入相应硬件会话。退出前先在网页停止并完成清理，再关闭服务终端。SDK 初始化可能使能并移动从臂，停止可能撤去保持力矩。

## 教程

- [安装 V1 环境与私有依赖](docs/INSTALL_V1.md)：Ubuntu 22.04、Python 3.12、本地 LeRobot wheel、SDK 与配置检查。
- [V1 启动、停止和参数设置](docs/USAGE_V1.md)：模式区别、功率上限、试用资格、方向与夹爪速度。
- [硬件启动与保护](docs/hardware.zh.md)、[SDK 启动审查](docs/sdk-startup-review.md)、[力反馈技术说明](docs/feedback.zh.md)。这些保留历史细节；当前安装和端口以本页及 V1 教程为准。
- [软件验证与实机边界](VALIDATION.md)、[第三方来源](docs/THIRD_PARTY.md)。

公开仓库包含源码、网页、模型、测试和说明，不发布私有 SDK、配对校准、本机 profile/binding、网页设置或完整运行环境。没有自己的匹配材料时，不能把示例 JSON 当作已核验设备配置。旧 `install_ubuntu.sh` / `install_lerobot_ubuntu.sh` 不是当前 V1 的安装入口；它们的环境及上游依赖流程不能代替本机已审查的 SDK 和本地 wheel。

## 技术说明与版本脉络

六轴使用实时姿态、速度与估计加速度计算整臂空载力矩；残差经过逐轴滤波、死区、负载确认、功率映射及升降速率限制。TypeLJ 不复用六轴动力学补偿。`fixed` 策略不采启动基线；兼容的 `startup_reference` 策略可使用一次空载参考及显式局部参考。策略由本机审核配置决定，不能把某种策略的软件测试视为另一种策略的实机结论。

| 版本 | 保留的主要改动 |
|---|---|
| 0.6.39 | 实测扭矩标注与热色；六轴方向和夹爪目标速度编辑 |
| 0.6.38 | 网页跟随速度、单步、滤波和调度参数；停止后保存并正常绑定 |
| 0.6.37 | 单独标识操作者明确授权的未整定逐轴试用 |
| 0.6.36 | 会话内诊断六轴目标保持；普通阻尼守零，夹爪沿原路径控制 |
| 0.6.35–0.6.34 | 固定阈值逐轴资格、未整定轴守零及显式按钮启动条件 |
| 0.6.33 | 可选 `aligned_rnea` 历史时刻对齐观察器，缺窗口时归零并预热 |
| 0.6.32 | 固定阈值策略，保留整臂模型与逐轴输出限制 |
| 0.6.31–0.6.30 | 显式重采空载基线与局部空载参考通道，仅适用对应策略 |
| 0.6.29–0.6.28 | 初始化期间继续接收原生按钮事件；六轴/夹爪分组基线准入 |
| 0.6.27 | 可选 TypeLJ 跟随增益及端点过渡 |

观察器比较和辨识背景见 [observer-comparison](docs/observer-comparison.md) 与 [B601 审查](docs/b601-review.md)。它们是技术参考，不表示可以照搬其他机械臂的参数或已复现其效果。

| 目录 | 用途 |
|---|---|
| `src/lerobot_robot_lumos_stararm102/` | 通信、配对映射和 LeRobot 适配器 |
| `src/stararm_lumos_feedback/` | 动力学、残差策略、调度、保护与网页 |
| `tests/` | 不连接设备的软件回归检查 |
| `tools/` | 模型检查、SDK 兼容审查和源码导出 |

This is Lumos Feedback V1 (0.6.39, port 8767), separate from the constant-damping/gripper-lock project on port 8768. Current J2/J3 coarse fixed-threshold trials do not establish complete tuning, full-arm dynamic feedback acceptance, or calibrated force measurement. See the V1 guides above for the current installation and launch paths.

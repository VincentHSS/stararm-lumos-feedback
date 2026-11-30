# 力反馈 V1：环境安装

本指南对应 **stararm-lumos-feedback 0.6.39，8767 端口**。[固定阻尼与夹爪单向锁止](https://github.com/VincentHSS/stararm-lumos-unloaded-damping) 是另一个使用 8768 的项目，不能共用其硬件 profile、绑定或设置格式。

原电脑已有可用 V1 环境时无需重装，直接使用 [运行教程](USAGE_V1.md) 中的本机图标入口。下面用于新电脑或新的源码副本，不修改原安装。

## 1. 平台与私有材料

推荐 Ubuntu 22.04 LTS、Linux x86-64、**CPython 3.12**。原生 SDK 要求 glibc ≥ 2.35、支持 `GLIBCXX_3.4.30` 的 libstdc++、yaml-cpp 0.7、Orocos KDL 1.5 和 tinyxml2 9。Windows、macOS、ARM、其他 Python ABI 及 Ubuntu 24.04 未通过此包的兼容验证。

运行 V1 不需要 ROS、CUDA、NVIDIA 显卡或 Node/npm。使用 CPU 版 torch 2.11.0 / torchvision 0.26.0 即可；Node 不是网页运行依赖。

公开仓库不包含以下本机材料，须从自己有权使用的完整 V1 部署准备：

- 对应这对设备的配对校准、SDK 坐标限位和 session 配置。
- 对应 V1 的 hardware/commissioning profile，以及它引用的模型、SDK 配置和审核依据。
- 已核对的 Lumos SDK：CPython 3.12 扩展、core、范围修正库及 manifest、wrapper、URDF/YAML/CSV 资源和审核材料。
- 匹配的 `lerobot-0.6.2-py3-none-any.whl`、来源记录、原有补丁和完整许可证。

LeRobot 的 `0.6.2` 来自已有本地源码版本，不能用 `pip install lerobot==0.6.2` 从 PyPI 重建，也不能静默替换为另一个公开版本。原 SDK 有本机补丁与范围修正，不能用任意上游下载包代替。缺少材料时先补齐；示例配置和模板不是已校准设备。

**不要直接执行旧 `scripts/install_ubuntu.sh` 或 `scripts/install_lerobot_ubuntu.sh`。** 历史环境和上游依赖安装路径不等于本 V1 已审查的 Python 3.12 / SDK 组合；本指南使用独立环境及本地 wheel。

## 2. 系统库与源码目录

在新电脑安装系统库：

```bash
sudo apt update
sudo apt install -y git ca-certificates curl bzip2 python3 \
  iproute2 can-utils libyaml-cpp0.7 liborocos-kdl1.5 libtinyxml2-9 \
  libstdc++6 libgl1 libglib2.0-0

git clone https://github.com/VincentHSS/stararm-lumos-feedback.git
cd stararm-lumos-feedback
```

若找不到 KDL/tinyxml2 包，先启用 Ubuntu 22.04 的 `universe` 源。不要手工替换 glibc 或把不同版本 `.so` 强建软链接。

将获准使用的 LeRobot wheel 及来源/许可材料放入忽略上传的 `.dependencies/python-wheels/`。例如：

```bash
mkdir -p .dependencies/python-wheels
cp -- "/path/to/已有完整项目/vendor/python-wheels/lerobot-0.6.2-py3-none-any.whl" \
  .dependencies/python-wheels/
```

示例路径仅表示本地来源；请替换为实际位置，并用来源记录中的 SHA256 核对文件。不要把 wheel、私有 SDK 或校准加入 Git。

## 3. 创建 Python 3.12 环境

已有 Conda/Miniforge 时，在项目根目录执行：

```bash
conda create --prefix "$PWD/.runtime-env" python=3.12 pip -y
```

没有 Conda 时可使用 [Miniforge 官方安装器](https://github.com/conda-forge/miniforge/releases)，先核对下载的 SHA256；安装到本项目 `.miniforge` 后执行其 `bin/conda create --prefix "$PWD/.runtime-env" python=3.12 pip -y`。不要向系统 Python 或原共享环境安装本项目。

在同一终端安装已核对的依赖：

```bash
export PYTHON_BIN="$PWD/.runtime-env/bin/python"
"$PYTHON_BIN" --version
"$PYTHON_BIN" -m pip install --upgrade pip
"$PYTHON_BIN" -m pip install torch==2.11.0 torchvision==0.26.0 \
  --index-url https://download.pytorch.org/whl/cpu
"$PYTHON_BIN" -m pip install \
  .dependencies/python-wheels/lerobot-0.6.2-py3-none-any.whl \
  python-can==4.6.1 pyserial==3.5 PyYAML==6.0.3 numpy==2.2.6 \
  fashionstar-uart-sdk==1.3.12
"$PYTHON_BIN" -m pip check
PYTHONPATH="$PWD/src" "$PYTHON_BIN" -B -m stararm_lumos_feedback.cli --version
```

预期版本为 `lumos-feedback 0.6.39`。wheel 的基础传递依赖仍需联网解析；这不是完整离线安装包或全量环境锁。本指南直接从源码运行 V1，不需要额外执行 `pip install -e .` 拉取训练/录制 extras。若另做 LeRobot 录制或训练，应单独准备对应环境与依赖。

每次新开终端都要重新指定 `PYTHON_BIN`。Conda 环境建好后不要直接移动目录；换位置时重新创建环境。

## 4. 准备 V1 私有配置和 SDK

保留已有有效校准的独立副本，核对设备、映射、零位、范围、夹爪方向、CAN 单位和模型质量覆盖。将私有 session、profile、绑定和当前设置放在 `configs/` 的 `.local.json` / `.binding.json` 文件中；SDK 可放在忽略上传的 `.dependencies/startouch_sdk/`。

SDK 最终实体目录需保持 `startouch_sdk` 名称及完整资源结构。配置中的相对路径按其配置文件位置解析，**与固定阻尼仓库的根目录相对路径约定不同**。搬迁后须核对实际 native 加载路径与 RUNPATH、配置资源和编解码修正；不能只修改哈希、创建目录别名或复制另一个项目的绑定来通过检查。详见 [SDK 审查](sdk-startup-review.md)。

当前源码默认使用 `configs/commissioning.local.json` 和 `configs/commissioning.binding.json`。这些文件不在公开仓库；新的完整 hardware 记录须按 [硬件指南](hardware.zh.md) 与 [反馈配置](feedback.zh.md) 审阅后准备。已有最终 commissioning profile 时，不要再次用 `prepare` 覆盖它；该命令生成的是工程观察配置，不会自动保留或证明实机整定资格。

完整材料与路径已核对后，先进行不连接硬件的配置检查：

```bash
PYTHONPATH="$PWD/src" "$PYTHON_BIN" -B -m stararm_lumos_feedback.cli check \
  --profile configs/commissioning.local.json --purpose inspect
```

该检查不打开串口/CAN，不构造 SDK；通过只表示配置、文件及模型检查通过。首次为当前源码生成正常绑定：

```bash
PYTHONPATH="$PWD/src" "$PYTHON_BIN" -B -m stararm_lumos_feedback.cli bind \
  --profile configs/commissioning.local.json \
  --binding configs/commissioning.binding.json --purpose inspect
```

已有绑定时命令会拒绝覆盖。只有停止全部会话、审阅本次路径/源码/配置变更后，才可用相同命令加 `--replace` 正常更新绑定；它不修改配对校准。生成绑定不表示已授权实验输出或通过实机验收。

需要核对原生 SDK 的离线加载与编解码时，可在匹配材料准备好后执行：

```bash
PYTHONPATH="$PWD/src" "$PYTHON_BIN" -B - <<'PY'
from stararm_lumos_feedback.config import Profile, verify_sdk_imports
profile = Profile('configs/commissioning.local.json', purpose='inspect')
verify_sdk_imports(profile)
print('SDK 路径、文件与编解码检查通过；未构造机械臂、未连接设备。')
PY
```

报错时解决缺库、路径或版本问题，不绕过范围修正和实际加载路径校验。J2/J3 的未整定试用资格只能来自如实审阅的本机声明，不能为了出力将状态改为“已整定”。

## 5. 串口与 CAN

现有设备使用 `/dev/ttyUSB0` 和经典 CAN `can0`、1 Mbps。先只读检查：

```bash
ls -l /dev/ttyUSB0
ip -details -statistics link show can0
```

无串口权限时执行 `sudo usermod -aG dialout "$(id -un)"`，之后注销并重新登录；不要用 `sudo` 启动网页。

当前适配器为 XCAN-USB 的 PCAN/PEAK 兼容设备，不能仅凭 `peak_usb` 驱动认定为原厂 PEAK。其他适配器需核对自身驱动和接口，不能直接套用配置。

只有确认接口正确、全部控制会话已正常停止后，才配置 CAN；运行期间不要将接口关闭：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

已经正确配置时无需重复修改。重启后可能需要重新配置；接口 UP 不等于已收到七轴有效反馈。

## 6. 仅启动网页

在项目根目录执行：

```bash
export PYTHON_BIN="$PWD/.runtime-env/bin/python"
export FEEDBACK_PORT=8767
bash scripts/run_feedback.sh serve --settings configs/current.caps.local.json \
  --button-settings configs/current.button-board.local.json
```

手动打开 <http://127.0.0.1:8767/>。脚本默认端口是 8766，因此保留上面的显式设置。需要其他已审阅的 profile/binding 时，可分别通过 `FEEDBACK_PROFILE` 与 `FEEDBACK_BINDING` 指定；不要指向固定阻尼项目的配置。

`serve` 会核对本机配置和绑定，然后等待网页选择；它不会打开硬件或启动跟随。源码脚本不会自动打开浏览器，也不负责复用已占用的端口。8767 已有 V1 时优先使用现有服务；切换副本前正常停止旧会话和旧网页。

下一步见 [运行教程](USAGE_V1.md)。环境与软件检查基于已核对的开发机器及本地材料；尚未在另一台空白电脑完整执行本教程的联网安装，也没有因此完成实机动作、力反馈整定或测力验收。

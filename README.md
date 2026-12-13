# Unitree G1 29 自由度步行与全身动作跟踪

G1 从仰卧起身，切换步行策略，在行走中承受水平推力、执行全身动作，再继续前进。下图用两个视角同步展示一次完整的 MuJoCo 仿真。

![G1 双手平放仰卧，起身后切换策略，以 SAC 行走、受推、执行 wx145 并恢复行走](simulate/demos/g1-unitree-getup-handoff.gif)

**从仰卧到恢复行走**　AMP Guard 100200 负责起身。站稳后，机器人在零速下切换策略，再由 SAC 30000 接收 0.60 m/s 的前进指令。橙色箭头标记一次 10 N·s 的水平冲量。切入 wx145 时速度指令归零，动作结束后回到 SAC，收到新指令才继续前进。

[首次运行](#首次运行) · [官方与自研控制交接](#官方与自研控制交接) · [按键](#按键) · [选择策略](#选择策略) · [实机部署](#实机部署) · [接入新策略](#接入新策略)

本工程用 C++17 实现手柄控制、步行和全身动作跟踪，默认步行策略为 UniLab G1AmpGuardFlat 的 AMP Guard 100200。可以先在 Linux 上运行 MuJoCo 仿真，再用同一份配置在 Jetson Orin NX 上做推理自检。GIF 中的 `CMD` 为前向速度指令，右下角为仿真时间。

控制器参考了宇树 mjlab 的状态机组织方式。仿真和真机共用状态机、策略选择和手柄绑定，仿真还可以用键盘模拟遥控器。[Unitree RL mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) · [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)

## 首次运行

推荐从 **x86_64 Linux、MuJoCo、ONNX Runtime CPU、AMP Guard** 开始。已在 Ubuntu 22.04.5、GCC 11.4 上跑通。默认模型和校验数据随包提供，无需训练、GPU 或机器人。

仓库包含 C++ 源码、部署配置、ONNX 权重、启动校验数据和仿真资源。训练 checkpoint、离线依赖安装包和测试源码留在本地。先安装 Bash、Make、CMake 3.16 及以上版本、C++17 编译器和 zlib，再解压 [MuJoCo 3.3.6](https://github.com/google-deepmind/mujoco/releases/tag/3.3.6) 和 [ONNX Runtime 1.22.0](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0) 的 Linux x86_64 C/C++ 发行包。

将下面两个路径替换为对应的解压目录，每个目录下应有 `include/` 和 `lib/`。后续命令都在仓库根目录运行。

```bash
git clone https://github.com/DeepBlue-Labs/g1-deployment.git
cd g1-deployment
export MUJOCO_ROOT=/path/to/mujoco-3.3.6
export ORT_ROOT=/path/to/onnxruntime-linux-x64-1.22.0
./sim.sh --unitree --cycle
```

首次运行会在 `build/` 中编译。这个无窗口示例无需 DDS 或 SDK2。日志中应先出现 `ONNX Runtime CPU parity 12 cases`，随后依次验证仰卧起身、SAC 和自研步行交接，以及从两种步行状态进入 `MotionTrack` 并返回。末尾的 `Local MuJoCo` 行给出时长、骨盆位移和高度。

打开交互窗口还需要 OpenGL 和 GLFW 开发库。安装 GLFW 3.4 后可运行 `./sim.sh --unitree`，非系统安装路径可用 `GLFW_ROOT` 指定。操作见[无 SDK 仿真](#无-sdk-仿真)。

普通 `./sim.sh` 和真机入口需要 [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)。通过 `UNITREE_SDK2_SOURCE` 指定 SDK2 源码目录，或通过 `UNITREE_SDK2_PREFIX` 指定安装前缀。配置好后，`./sim.sh --headless 8 0.5 0 0` 可通过回环网卡 `lo` 运行 DDS 仿真。四个参数依次为时长（秒）、前向和侧向速度（m/s）、偏航角速度（rad/s）。

### 验证动作切换

![G1 在 MuJoCo 中从 SAC 步行切换到 wx145 全身动作，再恢复步行的三个同步视角](simulate/demos/g1-sac-wx145-multiview.gif)

**SAC 与 wx145 三视角回放**　这段独立仿真在第 4 秒从 SAC 步行切入 wx145，第 6 秒回到 SAC。录制脚本随后重新给速，手动操作时需要重新按键或推动摇杆。

要观察步行、动作跟踪、恢复步行和中途停止的完整过程，可直接运行单进程 MuJoCo 测试。`smoke` 目标省去 DDS 和窗口，适合无桌面的开发机。

```bash
./scripts/build.sh smoke
./build/smoke/bin/g1_sim --motion-cycle "$PWD"
```

要测试三视角回放中的 SAC 模型，可在上述 `--motion-cycle` 命令末尾添加 `--policy sac_2026-12-04_08-29-10_model30000`。标准循环使用 0.30 m/s 的前进指令，三视角回放使用 0.60 m/s。

默认配置下，一次成功运行会打印以下关键事件。第一次动作结束后，脚本重新给出前进指令。第二次播放时，测试主动发出停止指令，检查控制器能否进入阻尼状态。

```text
Locomotion -> MotionTracking at 4 s
MotionDemo -> Locomotion after 100 frames
Locomotion -> MotionTracking at 10 s
MotionDemo -> Passive on stop at 10.4 s
```

| 策略或平台 | 本工程的验证情况 |
|---|---|
| AMP Guard（默认） | 通过 12 组 CPU 数值校验。前向指令 0.3 m/s 时，低速微调版在 12 秒单进程仿真中前进 4.02 m，8 秒 DDS 回环仿真中前进 2.77 m |
| SAC、带相位 SAC | 均通过 CPU 数值校验和 12 秒 MuJoCo 前进测试 |
| wx145、chuquan、baiquan、双肩手势 | AMP Guard 下通过动作循环测试。wx145 有独立的模型、参考轨迹和跟踪输出校验 |
| 天工 v9 | 通过数值校验。20 秒前进测试在 18.72 秒、动作循环测试在 8.74 秒出现非预期控制状态，可先用 AMP Guard 验证环境 |
| Jetson Orin NX 与 G1 实机 | 提供 TensorRT 构建、自检、DDS 探测和控制入口。本版本尚缺板端与实机验证记录 |

**跟踪限制**　速度参数是指令值。在相同的 12 秒 MuJoCo 测试中，前向指令为 0.3 m/s 时，原版 `100000` 前进 0.97 m，低速微调版 `100200` 前进 4.02 m。新版单独给 0.5 m/s 侧移指令时横向只移动了 1.26 m，持续给 1.0 m/s 前向指令时仍明显偏航。

### 天工 v9 步行

![天工 v9 在 0.50 m/s 前进指令下的 8 秒 MuJoCo 双视角回放](simulate/demos/g1-tienkung-v9-cmd-050.gif)

天工 v9 在 0.50 m/s 前进指令下完成了这段 8 秒的步行。两幅画面对应同一次仿真，骨盆前向位移为 3.63 m，横向偏移为 1.17 m。

## 官方与自研控制交接

两端都用 `--unitree` 启用交接流程。省略这个参数时，原来的启动方式和按键保持不变。

### 无 SDK 仿真

```bash
./sim.sh --unitree                   # 交互窗口
./sim.sh --unitree --cycle           # 自动验证起立、行走、双向交接和主动作
./sim.sh --unitree --headless 8 0.3 0 0
```

[开头的全流程演示](#unitree-g1-29-自由度步行与全身动作跟踪) 使用脚本给速和固定方向的推力。按画面右下角的仿真时间，第 6.22 秒施加推力，第 8.18 秒从 SAC 直接进入 wx145，第 10.18 秒回到 SAC，第 10.88 秒重新给出前进指令。默认 `--cycle` 以 0.30 m/s 验证两种步行策略的动作切换，不施加推力。

窗口打开时，G1 仰卧在地面上，双臂平放在身体两侧，掌心朝下。按 `1` 后，AMP Guard 100200 在零速度指令下起身，双臂可以撑地，站稳后恢复架拳姿态。看到 `Standing - press 2` 再按 `2` 进入 SAC 步行。起立至少需要 2 秒仿真时间，程序还会检查骨盆高度和姿态。按 `Space` 可回到仰卧起点。

这条路径在同一个进程里运行 MuJoCo 和 ONNX Runtime，关闭 DDS，不调用 SDK2。它模拟官方状态切换流程，起身和行走均使用本地策略，动作与真机固件可能不同。[仿真配置](robots/g1/config/unitree/default.yaml) 中，`recovery_policy` 选择起身模型，`simulation_policy` 选择 SAC 行走模型。[宇树 MuJoCo 的支持范围](https://github.com/unitreerobotics/unitree_mujoco)

| 操作 | 仿真键盘 | 手柄 |
|---|---|---|
| 从仰卧起身，进入 `UnitreeStand` | `1` | `L2 + ↑` |
| 站稳后，摇杆回中，进入 `UnitreeVelocity` | `2` | `R2 + A` |
| 清零速度指令 | `0` | 摇杆回中 |
| 随机水平推力（仅仿真） | `P` | — |
| 切到 `Locomotion`，默认 AMP Guard 100200 | `3` | `R2 + →` |
| SAC 或自研步行下播放动作，自动清零速度指令 | `M` / `N` | `R2 + X` / `R2 + Y` |
| 交还 `UnitreeVelocity` | `4` | `R2 + ←` |
| 停止，仿真同时复位 | `Space` | `L2 + B` |

**行走中按 `3` 或 `4` 可直接切换。** 试着点按几次 `W`，再依次按 `3 → 4 → 3`。左下角的三轴指令会保留，各策略按自己的范围限幅。两个控制器沿用同一份物理状态，切换首帧保持上一帧的关节目标和增益，随后用 80 ms 过渡。

**两种步行状态都能直接播放 Motion。** 按 `2` 或 `4` 进入 SAC 后，直接按 `M` 或 `N` 即可播放，结束后回到 SAC。从 `3` 进入的自研步行触发动作时，结束后回到自研步行。切入动作时，前进、侧移和偏航指令立即归零。播放期间不接受 `3` 或 `4` 切换。结束后重新点按调速键或让摇杆回中后再推，才会产生新的行走指令。清零的是指令，机器人仍可能因为惯性或动作轨迹产生位移。

`--policy` 替换按 `3` 选中的步行模型，`--motion` 按槽位覆盖动作。`./sim.sh --unitree --cycle --motion chuquan` 会自动测试起身和带速往返切换，再分别从自研步行和 SAC 播放主动作，检查是否回到各自的步行状态。`--unitree --headless` 交给自研策略后执行指定速度，不播放动作。

### 真机交接入口

**尚未在 NX 或 G1 实机验证。** 真机需要对应固件支持 [SDK2 的 G1 LocoClient](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/g1/loco/g1_loco_client.hpp) 和用户控制切换。首次测试应有吊装支撑，确认没有其他程序控制机器人。保留官方运动服务，使用已配对的手柄，确保姿态符合当前启动检查。此入口不处理倒地恢复。下方的传统低层调试模式操作仅用于不带 `--unitree` 的入口。

```bash
./nx.sh --unitree           # 仅离线推理检查，不连接机器人
./nx.sh --unitree eth0      # 替换为机器人实际网卡
```

**真机交接仍需先清零速度并等待至少 0.5 秒。** 真机需要先切到自研步行才能播放本地动作，动作播放期间不能交接。

真机通过 `StandUp()` 请求起立，若官方服务已在行走模式则先请求停止移动。进入官方行走后通过 `SetVelocity()` 发送短时速度指令。交接使用 `rt/user_lowcmd`，先以实测姿态准备保持指令，调用 `SwitchToUserCtrl()` 并检查官方 FSM ID 为 `1000` 后才运行自研策略。交回时请求 `SwitchToInternalCtrl(WALKRUN)`，并检查官方行走状态。当前代码识别的行走 ID 为 500、501、801、802。不同固件能否接受交接请求要在设备上验证。

停止或出现异常时，已接管的程序会尝试交回官方阻尼模式。若日志提示归还失败，不能假定机器人已回到官方控制。参考 [宇树用户控制示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/high_level/g1_userctrl_dds_example.cpp) 和 [官方应用模板](https://github.com/unitreerobotics/unitree-app-templates/tree/main/g1_mimic_demo)。

## 按键

运行 `./sim.sh` 打开交互窗口，点击窗口获取焦点。先按 `1`，等至少 2 秒，再按 `2`。进入步行后可以多次点按 `W` 增加前进指令，按 `M` 播放一次 wx145。窗口需要可用的桌面和 OpenGL 环境。

| 操作 | MuJoCo 键盘 | G1 遥控器或兼容手柄 |
|---|---|---|
| 从阻尼进入站立 `FixStand` | `1` | `L2 + ↑` |
| 从站立进入步行 `Velocity` | `2` | `R2 + A`，摇杆居中 |
| 前后、左右移动 | `W / S`、`A / D` | 左摇杆 |
| 转向 | `Q / E` | 右摇杆横向 |
| 清零键盘速度，保持步行状态 | `0` | 摇杆回中 |
| 随机水平推力（仅仿真） | `P` | — |
| 播放主动作 wx145 | `M` | `R2 + X` |
| 播放双肩手势 | `N` | `R2 + Y` |
| 回到阻尼 `Passive`，仿真同时复位 | `Space` | `L2 + B` |
| 关闭仿真窗口 | `Esc` | — |

**抗推测试**　在 `./sim.sh`、`./sim.sh --unitree` 或 `./sim.sh --motion-viewer` 的交互窗口中，行走或播放动作时点按 `P`。每次在世界坐标系的水平面上随机选取一个方向，向骨盆质心施加一次 10 N·s 的冲量。外力仅持续一个物理步，橙色箭头显示方向，持续 0.45 秒仿真时间。长按不会连发，原速度指令保持不变。可在 [simulation.h](include/simulate/simulation.h) 修改 `push_impulse` 后重新启动仿真。

![SAC 行走中骨盆受到一次水平推力，橙色箭头标记施力方向](simulate/demos/g1-sac-push.gif)

这次回放在仿真第 6.22 秒施加一次水平冲量。录制时固定了推力方向，SAC 的前进指令始终为 0.60 m/s。交互窗口中每次按 `P` 都会重新随机选取方向。

**键盘按档调速**　进入步行后，每点按一次 `W / S`、`A / D` 或 `Q / E`，对应轴的指令增加或减少一档。长按只计一次，**松开后保持当前指令**。三个轴独立叠加。按 `0` 清零全部键盘速度，仍保持步行状态。切入动作时也会清空所有速度档位，动作结束后不会自动恢复原速。按 `Space` 回到阻尼并复位，窗口失焦也会清零键盘速度。窗口左下角显示当前指令。键盘指令非零时优先于仿真手柄，切回手柄前先按 `0`。

键盘设置跟随 `loco.policy` 或 `--policy` 选中的算法。编辑对应的 [AMP Guard](robots/g1/config/amp_guard/default.yaml)、[SAC](robots/g1/config/sac/default.yaml)、[带相位 SAC](robots/g1/config/sac/phase.yaml) 或 [天工 v9](robots/g1/config/tienkung/v9.yaml) 配置，重启仿真即可生效。同一算法配置下的策略共享这些设置。

```yaml
keyboard:
  forward: 1.0      # W，前进速度上限，m/s
  backward: 0.5     # S，后退速度幅值，m/s
  lateral: 0.5      # A / D，侧移速度幅值，m/s
  yaw: 0.25         # Q / E，转向角速度幅值，rad/s
  forward_step: 0.05 # W / S 每档 m/s
  lateral_step: 0.03 # A / D 每档 m/s
  yaw_step: 0.05     # Q / E 每档 rad/s
```

以 AMP Guard 为例，连续点按三次 `W`，前向指令从 0 增至 0.15 m/s。再按一次 `S` 降至 0.10 m/s。继续按 `S` 会经过零，随后开始后退。达到上限后再按同方向键不会积累额外档位。

四个速度幅值均填非负数，三个步长均须大于零。不同策略的仿真指令上限如下。超限时启动日志会标明具体字段、配置值和允许的上限。

| 步行策略 | 前进 (m/s) | 后退 (m/s) | 侧移 (m/s) | 转向 (rad/s) |
|---|---:|---:|---:|---:|
| AMP Guard | 1.0 | 0.5 | 0.5 | 1.0 |
| SAC、带相位 SAC | 1.0 | 0.5 | 0.2 | 0.3 |
| 天工 v9 | 0.5 | 0.1 | 0.1 | 0.25 |

AMP Guard 按上述配置从零点按 17 次 `A`，侧移指令达到 0.50 m/s，再按一次 `D` 回到 0.48 m/s。窗口显示的是限幅前的输入指令。例如，切到 SAC 后，窗口仍显示 0.50 m/s，SAC 接收的侧移指令为 0.20 m/s。实际位移取决于策略的跟踪表现。仿真手柄和真机遥控器仍按前进 1.0、后退 0.5、侧移 0.2 m/s、转向 0.3 rad/s 映射，并受所选策略限幅。

动作从步行状态触发。按住动作键只播放一次，再次触发前先松开。仿真手柄需能被 GLFW 识别，`LT / RT` 对应 `L2 / R2`。鼠标左键拖动旋转视角，滚轮缩放。

只看动作时可用 `./sim.sh --motion-viewer` 打开单进程预览。按 `L` 自动完成站立和进入步行，再用配置中的动作键播放。普通 DDS 窗口使用上表的 `1`、`2` 分步操作。

## 选择策略

日常切换只需编辑 [deploy.yaml](robots/g1/config/deploy.yaml)。`loco.policy` 选择一个步行策略。`motion` 下的每个名字代表一个动作槽位，分别绑定策略、手柄和键盘。

```yaml
loco:
  policy: amp_guard/amp_guard_2026-12-13_03-02-47_low_speed_trial_model100200
motion:
  primary:
    policy: motion_tracking/motion_wx145_stable_v2_20000
    gamepad: R2+X
    keyboard: M
  secondary:
    policy: gesture/gesture_example
    gamepad: R2+Y
    keyboard: N
```

临时试用其他策略时，`./sim.sh` 和 `./nx.sh` 接受相同的覆盖参数。覆盖仅对本次启动生效。

| 参数 | 作用 |
|---|---|
| `--config FILE` | 从指定的总 YAML 读取步行策略和所有动作槽位 |
| `--policy ID` | 替换步行策略，并加载新策略包引用的算法配置 |
| `--motion ID` | 替换 `primary` 槽位的策略，`wx145` 是默认跟踪包的简写 |
| `--motion SLOT=ID` | 替换已定义槽位的策略，保留按键。可重复传入不同槽位 |

例如，第一条命令切回原来的 SAC。第二条交换两个动作，此时 `M` 触发双肩手势，`N` 触发 wx145。

```bash
./sim.sh --policy sac/sac_2026-12-04_08-29-10_model30000
./sim.sh --config robots/g1/config/deploy.yaml \
  --motion primary=gesture/gesture_example --motion secondary=wx145
```

- **添加动作**　在 `motion` 下增加一个槽位，填写 `policy`、`gamepad`、`keyboard`。仅运行步行时可设为 `motion: {}`。
- **选择按键**　可用组合为 `R2+X`、`R2+Y`、`R2+B`、`L2+X`、`L2+Y`、`L2+A`。键盘使用单个大写字母，`W A S D Q E L` 为保留键，仿真还保留 `P` 用于推力测试。重复绑定、重复覆盖同一槽位或覆盖未知槽位都会导致启动失败。
- **指定路径**　推荐写 `算法/包名`，相对于 [robots/g1/policy](robots/g1/policy) 查找。总 YAML 中以 `./`、`../` 开头的路径相对于该 YAML。命令行显式相对路径从当前工作目录解析。
- **兼容旧配置**　设置了 `G1_GESTURE_CONFIG` 时，默认只加载主槽位的单个手势。显式传入 `--config` 或 `--motion` 可恢复按 YAML 分配槽位。

### 步行模型与动作资源

每个策略包通过 `policy.yaml` 选择 [算法配置](robots/g1/config)。例如，带相位 SAC 引用 [sac/phase.yaml](robots/g1/config/sac/phase.yaml)，天工 v9 引用 [tienkung/v9.yaml](robots/g1/config/tienkung/v9.yaml)。步行模型旁的同名 `.parity.tsv` 提供启动校验样本。传入 `.pt` 时程序查找同名 `.onnx` 进行推理。

| 步行策略 | 可传给 `--policy` 的包名 |
|---|---|
| [AMP Guard 低速微调（默认）](robots/g1/config/amp_guard/default.yaml) | `amp_guard_2026-12-13_03-02-47_low_speed_trial_model100200` |
| AMP Guard 原版 | `amp_guard_2026-12-13_03-02-47_model100000` |
| SAC，重训上肢默认姿态 | `sac_2026-12-04_08-29-10_model30000` |
| 带相位 SAC | `sac-phase_2026-11-24_00-10-42_model30000` |
| 无相位 SAC | `sac_2026-11-24_16-23-36_model30000` |
| SAC 消融 2 / 3 | `sac_2026-11-18_15-46-06_model10000` / `sac_2026-11-18_19-10-33_model30000` |
| 天工 v9 steady torso | `tienkung_v9_2026-12-04_14-50-59_model12000` |

[wx145 策略包](robots/g1/policy/motion_tracking/motion_wx145_stable_v2_20000) 包含 `policy_motion.onnx`、`contract.json` 和 `reference.npz`。两端的全身跟踪均使用 ONNX Runtime CPU。`--motion chuquan`、`--motion baiquan` 和外部原始动作目录可在 MuJoCo 中预览。NX 的全身跟踪入口要求动作包位于 `robots/g1/policy/` 下且带有 `policy.yaml`。

## 实机部署

目标平台是配备 Jetson Orin NX（aarch64）的 G1 EDU，要求 `mode_machine=5` 且 29 个关节可用。板端步行推理使用 TensorRT FP32，需安装 JetPack 对应的 CUDA、TensorRT 和 ONNX 解析器开发库。在 NX 上克隆仓库并进入根目录，配置 SDK2，设置 `ORT_ROOT` 指向 aarch64 版 ONNX Runtime。

**先做离线自检。** 在 NX 上省略网卡参数时，脚本只构建并检查策略。启动日志会列出步行模型和每个动作槽位的实际文件、帧数与绑定。

```bash
./nx.sh
ip -br addr
```

以下是**不带 `--unitree` 的直接低层控制**。希望保留官方运动服务时请使用[真机交接入口](#真机交接入口)。

**接入机器人前保持吊装支撑。** 等机器人进入零力矩模式后，用已配对的遥控器按 `L2 + R2` 进入调试模式。确认连接机器人 DDS 内网的网卡名，将下方的 `eth0` 换成该网卡。带网卡运行会先探测机器人，再启动低层控制，并通过 MotionSwitcher 请求释放原运动服务的控制权。[宇树调试与启动说明](https://github.com/unitreerobotics/unitree_rl_mjlab/blob/main/README_zh.md)

```bash
./nx.sh eth0
```

进入 `Passive` 后，按下并松开 `L2 + ↑`，等待至少 2 秒，摇杆居中后按 `R2 + A`。按 `L2 + B` 回到阻尼，`Ctrl+C` 退出。状态或推理结果过期、姿态异常时控制器会尝试进入阻尼。机器人模式编号发生变化时停止发包。

<details>
<summary>单独探测 DDS、复用 TensorRT 引擎</summary>

以下命令用固定目录 `build/nx` 构建。`--probe` 只订阅状态，检查模式编号、CRC、所选策略需要的 IMU 和遥控器。执行前将 `eth0` 替换为实际网卡。

```bash
./scripts/build.sh nx
./build/nx/bin/g1_ctrl --check "$PWD"
./build/nx/bin/g1_ctrl --probe eth0 "$PWD"
```

如需复用引擎，在目标 NX 上用 `trtexec` 生成同名 `.engine`，与模型和校验样本放在一起。引擎依赖生成它的 GPU、TensorRT 和 CUDA 环境。

```bash
POLICY=amp_guard_2026-12-13_03-02-47_low_speed_trial_model100200
MODEL="robots/g1/policy/amp_guard/$POLICY/$POLICY"
/usr/src/tensorrt/bin/trtexec --onnx="$MODEL.onnx" --saveEngine="$MODEL.engine" --noTF32
./nx.sh --policy "$MODEL.engine"
```

原部署目标涵盖 JetPack 5.1.x / TensorRT 8.5 和 JetPack 6.2 / TensorRT 10.3。板端兼容性需在目标系统确认。[JetPack 5.1.2](https://developer.nvidia.com/embedded/jetpack-sdk-512) · [JetPack 6.2](https://developer.nvidia.com/embedded/jetpack-sdk-62) · [TensorRT 8.5 ONNX 算子表](https://github.com/onnx/onnx-tensorrt/blob/8.5-GA/docs/operators.md)

</details>

## 接入新策略

| 想修改的内容 | 从这里开始 |
|---|---|
| 步行模型、动作与按键 | [总配置](robots/g1/config/deploy.yaml) · [参数解析和策略查找](src/g1/deploy.cpp) |
| 官方与自研控制交接 | [共用流程](src/FSM/UnitreeFlow.cpp) · [无 SDK 仿真](src/simulate/unitree_loco_sim.cpp) · [真机适配](src/g1/unitree_loco.cpp) |
| 状态切换、站立插值 | [CtrlFSM.cpp](src/FSM/CtrlFSM.cpp) · [State_FixStand.cpp](src/FSM/State_FixStand.cpp) |
| 步行观测、相位、动作处理 | [State_RLBase.cpp](src/FSM/State_RLBase.cpp) · [AMP Guard](src/algorithms/amp_guard.cpp) · [SAC](src/algorithms/sac.cpp) · [天工 v9](src/algorithms/tienkung.cpp) |
| 轨迹、双肩手势和恢复步行 | [State_Mimic.cpp](src/FSM/State_Mimic.cpp) · [跟踪算法](src/algorithms/motion_track.cpp) · [手势加载](src/algorithms/gesture.cpp) |
| 模型执行和参考样本校验 | [推理后端](src/inference) · [parity.cpp](src/inference/parity.cpp) |
| DDS、手柄和仿真输入 | [DDS 控制循环](src/g1/dds.cpp) · [遥控器解码](include/g1/dds.h) · [仿真窗口](src/simulate/viewer.cpp) |

### 导入 UniLab AMP Guard 模型

[默认策略包](robots/g1/policy/amp_guard/amp_guard_2026-12-13_03-02-47_low_speed_trial_model100200) 来自 `G1AmpGuardFlat/2026-12-13_03-02-47_mjwarp/low_speed/trial` 的 `model_100200.pt`。ONNX 包含 PPO actor 的观测归一化，使用确定性输出。仿真和真机每 20 ms 推理一次，输入为 FP32 `obs[1,384]`，输出为 `action[1,29]`。

每帧 96 维，按时间从旧到新拼接 4 帧。常规启动或从全身跟踪返回时，清零上一帧动作，用当前观测填满 4 帧。仿真中从 SAC 切到 AMP Guard 时，先把上一帧关节目标换算为 AMP Guard 的动作，再初始化观测历史。

| 单帧下标 | 内容 |
|---|---|
| 0–5 | 骨盆 IMU 角速度和骨盆坐标系下的重力方向 |
| 6–8 | 前向、侧向和偏航角速度指令 |
| 9–37 | DDS 顺序的关节角减去 `stand` 姿态角 |
| 38–66 | 关节速度 |
| 67–95 | 上一帧的原始 actor 输出 |

[关节表](robots/g1/config/amp_guard/joints.tsv) 分开记录观测零位 `obs_home` 和动作基准角 `home`。双臂以架拳姿态为动作基准，各关节目标为 `home + scale × action`，控制器再执行过渡插值和关节限位。仿真每 5 ms 计算一次电机转速限制和摩擦。[仰卧起身](src/simulate/stand_up.cpp) 仅在 `./sim.sh --unitree` 的起立阶段启用。常规步行仍保留姿态检查，真机未启用本地倒地恢复。

接入新权重时，按现有策略包的目录结构放置同名 `.onnx` 和 `.parity.tsv`，并在 `policy.yaml` 里引用算法配置。校验数据需用新权重重新生成。

### 导入 UniLab SAC 模型

原步行基线来自 UniLab 的 `g1_sac_upright_nophase_arms` 训练批次 `2026-12-04_08-29-10_mujoco`，对应 `model_30000.pt`。带相位模型来自 `g1_sac_upright` 的 `2026-11-24_00-10-42_mujoco` 批次。两者都使用 FP32 输入 `obs[1,98]` 和输出 `action[1,29]`。

| 观测下标 | 训练时的含义 |
|---|---|
| 0–5 | 躯干角速度乘 0.25，随后是世界坐标系中的躯干负 Z 轴 |
| 6–34 | DDS 顺序的关节角减去默认角 |
| 35–63 | 关节速度乘 0.05 |
| 64–92 | 上一帧的原始动作 |
| 93–95 | 前向、侧向、偏航速度指令 |
| 96–97 | 无相位模型填零。带相位模型从 0 和 π 起步，以 1.5 Hz 推进 |

原 SAC 基线使用专属上肢姿态。模型旁的同名 `.joints.tsv` 和 [场景目录](simulate/models) 下的同名 `.xml` 必须成对提供。其余模型从算法 YAML 读取关节表和场景。天工 v9 使用骨盆 IMU、10 帧观测历史和 12 维模型输出，需使用自己的配置及校验样本。

新模型必须匹配目标算法的关节顺序、默认角、观测和动作定义。运行 `./scripts/build.sh smoke` 后，用 `./build/smoke/bin/g1_sim --check "$PWD" --policy <策略包名>` 检查模型和校验样本，再进行闭环仿真。

### 添加动作

**wx145 侧视预览**　截取[三视角回放](#验证动作切换)中第 3.5–6.5 秒。中间 2 秒为全身跟踪，前后各保留 0.5 秒，便于观察切入和收势。

![G1 在 MuJoCo 中执行 wx145 动作并收回手臂](simulate/demos/wx145-mujoco-preview.gif)

- **全身跟踪**　按 [跟踪配置](robots/g1/config/motion_tracking/default.yaml) 组织模型和 50 Hz 参考轨迹。当前实现读取 `robust_proprio` 格式，模型输入为 `obs[1,1012]` 和 `time_step[1,1]`，输出为 `actions[1,29]`。关节顺序需和步行配置一致。
- **双肩手势**　复制 [gesture_example](robots/g1/policy/gesture/gesture_example) 后修改 `gesture.conf`。`reference` 指向左右肩俯仰偏移的两列 TSV，单位 rad，每 20 ms 一帧，共 31 至 1500 帧，首尾归零。偏移上限为 ±0.25 rad，变化率上限为 0.4 rad/s。手势期间步行策略以零速度指令维持平衡。
- **可选手势修正**　`onnx` 模型接收左右参考偏移、左右实测偏移和播放进度，输出两肩的修正量，限幅 ±0.04 rad。文件路径相对于 `gesture.conf`。`remote_button` 仅供旧环境变量入口使用。

## 构建与调试

`sim.sh` 和 `nx.sh` 自动选择带标识的构建目录。需要直接调用二进制时，用 `./scripts/build.sh smoke`、`sim` 或 `nx` 分别生成 `build/smoke`、`build/sim` 或 `build/nx`。设置了 `G1_BUILD_DIR` 时产物位于指定目录。

<details>
<summary>分进程调试</summary>

先执行 `./scripts/build.sh sim`。在两个终端中分别进入仓库根目录，先启动桥接程序，再启动控制器。若覆盖策略，两端要传相同的配置参数。

```bash
# 终端 1
./build/sim/bin/g1_sim_dds "$PWD" --viewer
# 终端 2
./build/sim/bin/g1_ctrl --sim "$PWD" lo
```

</details>

## 来源与许可

- G1 低层通信参考 [SDK2 G1 低层示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp)。控制器使用 20 ms 策略周期和 2 ms DDS 命令发送周期。
- 天工 v9 使用 `G1_v9_steady_torso_Sim2Sim` 的控制器及其导出的 ONNX actor。[训练记录](robots/g1/policy/tienkung/tienkung_v9_2026-12-04_14-50-59_model12000/provenance.json) · [天工策略包许可](robots/g1/policy/tienkung/tienkung_v9_2026-12-04_14-50-59_model12000/LICENSE)
- wx145 的模型与参考轨迹可用随包摘要核对。[来源记录](robots/g1/policy/motion_tracking/motion_wx145_stable_v2_20000/provenance.json) · [原始文件摘要](robots/g1/policy/motion_tracking/motion_wx145_stable_v2_20000/originals.sha256)
- YAML 和 NPZ 读取使用随包的 [libyaml 0.2.5](deps/libyaml/License) 和 [cnpy](deps/cnpy/LICENSE)。其他第三方组件的许可与声明见各自发行包。

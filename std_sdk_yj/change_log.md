# Change Log [+]=新增功能 [!]=Bug 修复 [*]=变更/更新/优化/重构
## v.1.3.0
[*]初始化版本
[+]新增 `AmpControl_NiRenWalk_Mode`（`0x11`）State/PolicyRunner，加载 `amp/nirenxingzou_fuzai/policy_15500.onnx`。
[*]GunShootWalk 改为 `0x1100B`，RL Stand 至跪姿起立顺延到 `0x1100C`～`0x11011`，双肘命令改为 `0x11012`/`0x11013`。
[*]SuspendedStand 的 21 DOF 初始默认姿态改为双肘 +1.2 rad；ZeroPos 保持 -0.2 rad。
[*]NiRenWalk/GunShootWalk、GunShootWalk/Walk2Run 双向切换及 ChairUp/Walk2Run 切换自动经过 RLControl_Stand_Mode，复用原 1 秒手臂平滑后自动进入目标状态。
[*]按 STD 动作表统一 RobotMotionState、StateName、State/PolicyRunner 类及对应 `.cpp/.hpp/.h` 文件名。
[*]AmpControl_GunShootWalk_Mode 改为通过 AmpControlGunShootWalkModePolicyRunner 加载 amp/std_amp_2.onnx。
[*]移除 ChiqiangWalk 状态和手柄显示；动作地址恢复为 RLControl_Stand_Mode、AmpControl_Walk2Run_Mode、坐下、起立、蹲下、站起、手臂抬起、手臂放下。
[*]RLControl_Stand_Mode 按来源选择双肘目标：RL/MimicControl_Kneel_StandUp_Mode +1.2 rad，AmpControl_Walk2Run_Mode/MimicControl_ChairUp_Mode -0.4 rad。
[*]进入坐下、起立、蹲下和蹲起站立 mimic 时统一只混合 8 个手臂关节，腰腿直接使用策略输出。
[*]MimicControl_Kneel_Mode 跪姿与 MimicControl_Kneel_StandUp_Mode 跪姿起立切换为 `1125_mimic` 的 `shoot_down.onnx`、`shoot_up.onnx` 及对应 `*_groundfix_kneel.npz`；原 `dunxia.onnx`、`model_19999.onnx`、`qili.onnx` 和旧 YAML 保留用于回退。
[+]新增 `MimicControl_Fight_Mode`（`0x11014`）状态、完整 PolicyRunner 和 1180 帧拳击策略，当前模型为 `policy/mimic/fight/model_5999.onnx`。
[*]拳击观测切换为 `command + projected_gravity + base_ang_vel + joint_pos + joint_vel + actions` 的 111 维布局。
[+]DDS、键盘、Android 手柄和 HTML 预览新增拳击按钮；拳击可从普通 RL、持枪行走、RL 站立、跑步或 mjrun 进入，并可退回上述行走/站立状态。
[+]新增五个上肢动作状态 `0x11015/0x11016/0x11017/0x11019/0x1101A`，复用 Stand 控制腰腿，并移植 PRO 的双臂讲解、右边请、左边请、敬礼和碰拳手臂规划。
[*]上肢状态重命名为 `RLControl_StandRightPlease_Mode` 和 `RLControl_StandLeftPlease_Mode`，并同步状态机、控制器、DDS、键盘及机器人反馈文案。
[+]上肢动作严格限定从 RL模式 `0x11` 进入，正常只允许在完成收臂后回到 `0x11`；新增 Android“上肢动作”折叠菜单和 HTML 预览。
[!]mjrun 的 DDS 指令和状态反馈改为 `0x11018`。策略预热在启动时完成，首帧关节指令下发后确认状态。全身过渡完成后，摇杆回中才接收移动指令。
[+]AmpControl_GunShootWalk_Mode 切换为 1118/nirenwalk.onnx。
[+]新增 ChiqiangWalk（0x1100C），复用 std_amp_2.onnx。
[*]活动跑步状态统一命名为 AmpControl_Walk2Run_Mode（0x1100C）；RL 站立、椅子动作、跪姿动作和肘部命令地址保持对应关系。
[*]移除旧 Run1-Run4 状态类、测试及对应枚举定义。
[*]AmpControl_GunShootWalk_Mode 默认加载 amp/nirenwalk_18000.onnx。
[*]AmpControl_GunShootWalk_Mode 默认模型恢复为 amp/1118/nirenwalk.onnx。
[*]AmpControl_GunShootWalk_Mode 按 1117 交接版恢复默认模型 amp/1117/nirenwalk.onnx。
[*]AmpControl_GunShootWalk_Mode 默认模型切换为 amp/1118/nirenwalk.onnx。

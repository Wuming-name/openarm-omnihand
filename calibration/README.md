# 固定 D435C + OpenArm V1 右臂手眼标定

在项目根目录运行。以 openarm_right_link0 为 B，link7 为 G，RGB 光学系为 C，棋盘为 A。列向量，米、弧度。求解 B_T_G · G_T_A = B_T_C · C_T_A，输出相机光心位姿，不把深度镜头当作 RGB 光心。不运行 PPO 和灵巧手，不依赖 ROS。原有机械臂项目保留不变。

## 1. Ubuntu 安装与自检

建议 Ubuntu 22.04/24.04 x86-64、Python 3.10–3.12，使用独立环境。在桌面会话打开终端。

~~~bash
sudo apt update
sudo apt install -y python3-venv git libgl1 libglib2.0-0 libxcb-cursor0 iproute2
python3 -m venv .venv-cal
source .venv-cal/bin/activate
python -m pip install -U pip
python -m pip install -r calibration/requirements.txt
python -m unittest calibration.test_calibration -v
python -m calibration demo --out runs/demo01
python -m calibration.gui
~~~

demo 不连接相机、CAN 或电机。程序从原模型生成七轴模型，移除灵巧手，保留腕部碰撞分解，模拟有噪声的角点，30 组求解、10 组独立验证。重复运行需换新目录。result.json 中 synthetic=true 不能用于真机。GUI 是中文操作入口，OpenCV 视频窗口使用英文快捷键。无桌面时可执行 demo、solve 和规划，图形预览与采集需要显示器。

## 2. 建立本机配置，不要提交到 Git

~~~bash
mkdir -p runs
cp calibration/config.json runs/site.json
cp real_robot/config/hardware.json runs/hardware.json
python -m calibration camera --config runs/site.json
~~~

相机独占 USB 3 接口，确保已配好 RealSense 的 udev 权限。关闭其他预览程序。Q 退出，终端显示序列号和实际参数。每次启动重新取 RGB、深度内参、畸变、深度比例、C_T_D、曝光、增益和白平衡。分辨率默认 1280×720 与 848×480，30 Hz。默认保留设备曝光设置。可在 color_options 填入 {"enable_auto_exposure":0,"exposure":312,"gain":2,"enable_auto_white_balance":0,"white_balance":5690} 试拍，核对回读，避免白格饱和。非零且不兼容 OpenCV 的 RGB 畸变会拒绝运行。掉线需重启并重新读取。

在 runs/site.json 填 serial（字符串）。棋盘是 7×5、DICT_5X5_100、0–16、标记和格长比 22/30。用直尺测黑白棋盘外沿的总宽和总高，单位 mm，不含 A4 白边。只有 96.5 mm 校验线时，两轴 202.65、144.75 都只是推算。将 board_mm 换成实测值，确认无扭曲后设 dimensions_verified 为 true。横纵方向分别换算坐标。打印件如明显变形或错层松动，请先更换。

## 3. 先用只读方式采集

只读会发送电机参数和状态查询，不发送使能或位置命令。原项目 can0 为右臂，CAN FD 1M/5M，can1 是手。不修改系统 CAN 配置。确认电机 ID、符号、零位与原项目一致。请勿与其他总线控制器并行。只读模式不能托住机械臂，必须可靠支撑、固定各姿态。

~~~bash
ip -details link show can0
python -m calibration probe --hardware runs/hardware.json
python -m calibration manual --config runs/site.json --hardware runs/hardware.json --out runs/manual01
python -m calibration solve --out runs/manual01
~~~

让板稳定可见。视频窗口 F 存求解姿态，V 存独立验证，Q 退出。建议先取 6–8 个粗姿态，正式 30+10 组。绕两根以上非平行轴转动并变化位置和距离。最少18/24角点，PnP RMS ≤1 px。连续静止0.6秒后丢弃5帧、采15帧，用公共角点中值和反馈角中值。速度阈值 0.018 rad/s，关节峰峰差 ≤0.003 rad，角点标准差 ≤1 px。按主机时钟配对（≤50 ms），非硬件同步，仅用于静态。保留一对代表性 BGR/原始 Z16 PNG 及全部角点和反馈记录。没有自动移动需求时到此即可。

## 4. 规划和预演

自动路径只适用于已拆 OmniHand、刚性安装板的右臂。以 probe 实测静止关节角填 start_q_rad。仿真预演可先不启用 live_reviewed。以下配置必须由实物测量，空值无可靠默认值。

| 字段 | 约定 |
|---|---|
| mount_center_in_link7_m | 包围整板和连接件的长方体中心，用 link7 表示 |
| mount_xyz_deg | 包围盒局部轴到 link7 的外旋 xyz 欧拉角，度 |
| mount_half_size_m | 半长宽厚，须包含突出件和余量 |
| link7_total_mass_kg / link7_com_m | 替代原模型合并手掌的 link7 总质量和局部合成质心，不能只填纸板质量 |
| obstacles_world_xyz_halfsize | 每个桌面、支架、相机使用 [x,y,z,hx,hy,hz]，世界系米，后三项为半长 |
| live_reviewed | 仅在核实真实负载、模型、支撑、限位、轨迹、急停后允许为 true |

模型假设世界重力沿 -Z，使用静态重力补偿，保留原 link7 转动惯量，不提供精确负载动力学。非实际安装方向、末端保留灵巧手、实物与模型有冲突时禁止执行。

~~~bash
python -m calibration coarse --config runs/site.json --plan runs/coarse.json
python -m calibration preview --plan runs/coarse.json
~~~

粗规划从板面正对相机的已知安全起点做小幅多轴旋转。预演窗口播放整条轨迹。每个关节步长不超过 0.01 rad 采样筛查限位、模型接触和静态力矩，不能保证未建模的线束、相邻连杆或实际障碍物安全。修改任何配置后重新规划、预演。规划失败应重新选择起点，不能关闭防护。

## 5. 实机调试（实验功能，未做硬件验收）

原仓库 real_robot/settings.py 的全部现场校验仍生效。逐项核实 runs/hardware.json 的 calibration 记录和每台驱动器 TIMEOUT 原始读数与实测时间，不得为通过检查虚填。在 calibration 对象中新增 panel_load_and_mount_verified，确认已拆手、安装刚性、质量和质心实测且验证重力补偿后才可以填 true。仅标定程序验证这个专用字段，原 PPO 部署仍独立检查 hand_pose_and_tcp_match_training。程序不自动使能、不改电机参数、不清故障。必须从七轴已使能且静止、有独立防坠支撑的状态开始，不与 bridge_node、其他控制器或其他运动任务并行。

**停止发送 MIT 命令、异常退出或通信超时时，电机可能失去支撑。全程需硬件急停、防坠装置、清空运动区域和现场监护。Windows 离线测试不能替代真机验证。** 先在受控条件验证单步、反馈方向、重力补偿及停止行为。控制子进程目标 500 Hz，非硬实时，追踪误差超过0.04 rad、速度超过0.3 rad/s、状态过期、主机超时或过载会中断控制。软件暂停不能替代急停。

~~~bash
python -m calibration execute --config runs/site.json --hardware runs/hardware.json --plan runs/coarse.json --out runs/coarse --execute
python -m calibration solve --out runs/coarse
~~~

终端输入 ARM 后开始保持，切回视频窗口。N 单步，A 连续，P 在当前段结束后暂停，空格请求停止并锁定当前姿态，完成或中止后先确认机械支撑再按 X 结束发送。若出现异常提示，支撑后按提示在终端输入 END。不可用关闭窗口代替停止。每次都用新目录，停在最后一个姿态，不自动回零。若角点不足，请停止并重新规划，不能在通电时手推机械臂。

精规划前重新读当前 q，按现场支撑的起点更新 runs/site.json，保持同一相机、板及安装关系。精规划围绕当前可见姿态选择可达点，优化 IK、视场、距离和倾斜，最多尝试480个候选。只检查终点可见性。

~~~bash
python -m calibration fine --config runs/site.json --source runs/coarse --plan runs/fine.json
python -m calibration preview --plan runs/fine.json
python -m calibration execute --config runs/site.json --hardware runs/hardware.json --plan runs/fine.json --out runs/fine --execute
python -m calibration solve --out runs/fine
~~~

## 6. 结果解读

session.json 记录设备和模型，逐姿态 sample.json 记录原始角点、时间戳、关节角速度力矩及 FK、PnP。solve 按 q 重新做 FK，眼在手外使用逆 FK 和 C_T_A，比较 SVD 与可用 OpenCV 五种算法，再对 X、Y 联合稳健最小二乘优化。验证样本从未用于拟合。validation.csv 提供逐姿态平移、转角、像素、深度平面绝对偏差中值。深度项使用原始深度点转换，含背景和遮挡风险，仅辅助参考。projection.png 绿圈为实测、红点为预测。

result.json 的 B_T_C 将 RGB 光学坐标变到右臂基座，C_T_B 为逆，G_T_A 为安装外参。W_T_C 为世界系光学位姿，W_T_mujoco_camera 已翻转 Y/Z。输入深度坐标点先应用 C_T_D。四元数顺序 xyzw。测试集缺失或不足10组、残差明显异常时不得直接用来抓取。先检查验证均值、P95 和最大值，初步目标为平均 <5 mm 和 <1°，最后使用独立物理基准点核对实际工作空间。相机或基座移动后重新标定。

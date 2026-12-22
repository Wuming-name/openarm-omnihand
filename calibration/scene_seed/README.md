# OpenArm D435 离线场景初值
在项目根目录激活 .venv-cal 后运行以下命令，去掉 --viewer 可仅生成报告。

    python -m calibration.scene_seed --viewer

依赖已有 wrist_review.py（含 preview 函数，a362d1c）和两组 runs/teach_*。不连接 CAN。Q 退出。
默认用第二组记录中的黑白区域尺寸。可在命令后追加 --mm 宽毫米 高毫米，利用原角点重新计算两组 PnP。
结果文件在第二组目录 scene_seed_宽x高.json，同一尺寸重跑会更新此报告。原 reference.json 不变。
B_T_C_seed 是 RGB 光学系到 link0 的变换，平移单位米。difference 为两组估计差异，单位毫米、度，不能单独作为精度证明。
模型假设夹口中心在 STL (0,-70,70) mm，夹口中面对应 link7 局部 z=43.75 mm；板宽朝 -Y，板高朝 +Z，板背朝 -X，棋盘居中。未知贴纸偏移、夹具旋转与实际装配公差。按原始 7×5 ChArUco，字典 DICT_5X5_100。
白板为真实 STL，棋格只示意，蓝色为相机与视野边界，投影筛选用真实相机内参。地面为相对 J1 约 1 m 的参考，原模型立柱未按实机修改。
轨迹从参考点往返。标签只显示变化最大的关节，实际为多轴。600 个候选最多保留 30 个，每条采样25处，黑白区域边缘默认至少留20像素。无真实障碍物、板体碰撞、线束、遮挡、质量质心、电机超时及进入起点验证。仅供仿真，禁止直接导入实机控制。

可以使用 --second 指定主示教目录，--first 指定交叉验证目录。需要目录下的 reference.json。runs/ 中的现场数据保留在本机。

## Offline collision and load review

Run after scene_seed with the 210 x 150 mm pattern. No CAN or motor commands.

    python -m calibration.scene_seed.audit
    python -m calibration.scene_seed.audit --start-deg -5.30031 3.92332 -16.70963 19.41989 9.89027 -14.78622 -3.66104

The example uses an old probe, not live feedback. See offline_audit.json beside the report.
Each excursion starts at the reference. Approach checks only the joint-space line from
the supplied angles. Samples are discrete (max joint spacing 0.005 rad).
The panel and clamp use boxes. Column, floor and mount are estimates. Existing model
base collisions remain enabled. The 184 g payload uses a point COM 5 mm behind
the paper for static gravity only. Original link7 inertia is unverified. This check
does not validate dynamics, wiring, visibility, tracking or authorize motion.

The offline audit clips the stock base mesh at 80, 230 and 590 mm and
builds four convex collision volumes. --original-base retains the old single
hull for comparison and writes offline_audit_original.json. The a4_column_min_mm
field refers only to the A4 box versus the 60 mm column box, at sampled poses.
It is neither a measured gap nor the minimum over all collision pairs.

## Read-only Ubuntu snapshot

    python -m calibration.scene_seed.preflight --height-mm 1000

Requires the existing Ubuntu read_only_probe Reader patch and disabled motors on can1.
Closes the read-only bus before starting the offline audit. Saves 30 feedback samples
and raw TIMEOUT registers under runs. No TIMEOUT unit conversion is assumed.
Height is J1 axis to underside of metal plate. The offline guards extend the column,
shift foot and brace, and use a support plane at the underside. The visual mesh,
world FK and live controller remain unchanged. Use --height-mm 1000 with audit
as well when checking a saved start manually. Original 698 mm remains the default.
The 210 x 150 report uses the teaching record, independent of runs/site.json.

## Offline load model

The stock MJCF wrist includes 15 g adapter, 159.4 g palm and 40 g fixed
middle finger link. Scene seed restores the URDF bare link7 inertia (101.48 g)
and removes the adapter. The audit adds static gravity for the entire 184 g
mount once using its assumed center, 5 mm behind the paper. gravity_peak_Nm
includes the whole arm, extra_peak_Nm only the mount. This is not a dynamic
simulation or a live controller update. No calibration flags are changed.

## Static hold review (offline only)

    python -m calibration.scene_seed.hold_review runs/snapshot_20261222_215631_548301.json

Use the snapshot from preflight with the matching runs/hardware.json, second
teaching record, 1000 mm stand and 210 x 150 pattern. No CAN access. The tool
evaluates each sample independently with NativeMITServo at the median target,
counts frames above the 0.02 rad/s startup speed check and estimates gravity.
This does not test 500 Hz deadlines, sustained loads, closed-loop stability,
physical support, the motor watchdog or the live model. No live flags change.

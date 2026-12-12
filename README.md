# bench_viz_ws 使用说明

本地 PySide6 + rclpy 上位机：支架静止场景下查看锥桶原始检测、建图结果、中线路径，并用实测真值做误差比对。GUI 不发布任何话题，只调用现成服务 `cone_mapper/clear_map`。

## 1. 环境

监测电脑需装 ROS 2 Humble、PySide6，并能发现主链话题：主链与 GUI 同机运行，或两机同局域网且 `ROS_DOMAIN_ID` 一致（DDS 自动发现，GUI 代码不区分）。本工作空间使用系统 Python `/usr/bin/python3`（3.10）；不要用无法加载 rclpy C 扩展的 Python 3.13。

依赖仅 rclpy、driverless_msgs、std_srvs、PySide6、Python 标准库。

## 2. 构建

```bash
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH          # 若默认 python3 是 3.13，加这一行
cd ~/lmr/bench_viz_ws
colcon build --packages-select driverless_msgs bench_viz
source install/setup.bash
```

## 3. 一键启动（推荐）

在能看到 `nvidia-smi` 和 `/dev/bus/usb` 的终端里：

```bash
~/lmr/bench_viz_ws/start_bench.sh
```

一条命令会同时拉起：**ZED Mini（camera_model=zedm / camera_name=zed2i）→ YOLO 检测 → cone_mapper → cone_id_mapper → urinay 规划 → bench_viz GUI**。Ctrl+C 会一起结束。可覆盖参数：

```bash
~/lmr/bench_viz_ws/start_bench.sh camera_model:=zedm camera_name:=zed2i fov_deg:=110.0
```

台架小尺度锥桶默认已覆盖主仓库里偏大的规划门限：`cone_dedupe_radius=0.25`、`cone_assoc_dist=0.50`、`urinay_min_track_width=0.40`、`urinay_max_track_width=2.00`。这些值只通过本工作空间的 launch 传给主仓库节点，不改主仓库配置；若锥距不同可直接覆盖：

```bash
~/lmr/bench_viz_ws/start_bench.sh \
  cone_dedupe_radius:=0.20 urinay_min_track_width:=0.30 urinay_verbose:=true
```

如果状态栏仍显示 `无路径（new_path=False, 点数=0）`，先运行 `tools/sim_chain_probe.py 5` 看 `/urinay/cone_map` 的锥桶数是否被 dedupe 合并；完整说明见 `SIM_BREAKPOINT_REPORT.md` 第 7 节。

注意：修改 launch 后必须**完全退出并重启**一键链路，不能只重启 GUI；urinay 节点名必须保持 `urinay`，否则 `urinay.yaml` 不会生效，规划话题会退回 `/AS/P/tracklimits/partial` 而 GUI 仍然看不到数据。

只开 GUI（例如主链已在别处运行时）：

```bash
source /opt/ros/humble/setup.bash
source ~/lmr/qutms_ws/install/setup.bash
source ~/lmr/bench_viz_ws/install/setup.bash
ros2 launch bench_viz bench_viz.launch.py
# 或
ros2 run bench_viz bench_viz_gui --ros-args \
  -p detection_topic:=/slam/cone_detection \
  -p map_topic:=/mapping/cone_map \
  -p path_topic:=/AS/P/pathlimits/partial \
  -p clear_service:=/cone_mapper/clear_map
```

主链未启动时 GUI 仍正常打开，显示“等待话题”，话题出现后自动渲染。

GUI 底部有“ZED / YOLO 实际画面”停靠面板：默认显示 YOLO 标注后的识别画面 `/yolo/annotated_image`，下拉框可切到 ZED 原图 `/zed2i/zed_node/rgb/color/rect/image`。一键启动会自动给 YOLO 加 `publish_annotated:=true`。图像只在本地显示，不写回主链、不进入 JSONL 记录；未使用 OpenCV，仅用 PySide6 `QImage` 解码显示。

默认话题/服务取自主仓库当前代码（见 `DELIVERY.md` 的 §0 核查）。相机安装实测值已更新为 **高 0.85 m、俯角 10°（cam_pitch=-0.174533 rad）**，作为一键 launch 默认值传给 `yolo_detector_node` 用于 3D 投影；单独启动 GUI 时 `cam_z/cam_pitch` 只用于显示。`fov_deg=110` 仍仅影响 GUI 扇形显示，不写回主链。

## 4. 真值与采集

1. 在“真值”页逐个填 x/y/类别，或勾选“在图上点击添加”后单击 BEV 图录入卷尺实测点。
2. 真值集可命名并保存/加载为 JSON，与测试场景绑定。
3. 点工具栏“采集 10 s”，静置 10 s 后自动生成：逐点 Δx/Δy/位置误差/距离误差/σ、按 0–2/2–4/4–6/6 m+ 分组统计、漏检/误检、颜色错误、原始检测层误差，以及中线存在率、车前 3 m/5 m 横向抖动与平均横向位置；图上也画出误差矢量。报告可导出 Markdown 或 JSON。
4. “报告”页的“表面—中心修正”默认 0.10 m（深度打到锥桶前表面、真值量中心，约半个桶底宽）。这是可填参数，也可通过 ROS 参数 `surface_correction_m` 设置；现场锥桶宽度不同请实测后修改。报告同时给原始值与修正后值，判读用修正后值。

## 5. 清空、记录与回放

- “清空并重新建图”会二次确认，然后调用 `cone_mapper/clear_map`（服务不可用时置灰）。成功后清空本地抖动窗口、进行中的采集、上一份报告误差矢量和路径显示；**真值集保留**。锥桶按主链 tentative→established 节奏重新出现，属预期行为。
- “开始记录”保存 JSONL（话题名 + 本地时间戳 + 内容）；“打开回放”在进程内按原节拍重放，报告流程与实时一致。
- 滚轮缩放；拖拽平移（或 Shift+左键/右键拖拽）；点击实心锥桶查看详情。话题超过 2 s 无新消息会标红“无数据 Ns”。

## 6. 仿真链路排查工具

`tools/sim_chain_probe.py` 只订阅不发布，逐环统计原始检测、建图、`/urinay/cone_map` 编 ID 输出、`/AS/P/pathlimits/partial`、`/planning/midline_path` 和 `/ground_truth/global_map` 的 Hz、消息数、锥桶/点数与颜色；`tools/sim_gui_capture.py` 可在 `QT_QPA_PLATFORM=offscreen` 下抓取真实话题接入后的 GUI 与状态栏，输出 PNG 和文本状态。两者都需先 source ROS 与两个工作空间，且必须与仿真在同一 `ROS_DOMAIN_ID`、同一网络命名空间运行。

完整排查结论见 `SIM_BREAKPOINT_REPORT.md`。

## 7. 维护提醒

`src/driverless_msgs` 是从主仓库整包原样拷贝的只读副本，未改任何 `.msg`。主仓库若改动消息定义，需重新整包拷贝并在本工作空间重编 `driverless_msgs`，否则 DDS 类型不匹配会让话题静默订不上。

自检命令：

```bash
PYTHONPATH=src/bench_viz python3 -m unittest discover -s src/bench_viz/tests -v
QT_QPA_PLATFORM=offscreen python3 src/bench_viz/tests/smoke_runtime.py   # 需先 source install/setup.bash
```

# 距离放大 19% 排查 + 帧率显示修复报告

- 生成时间：2026-12-13
- 任务来源：`ZCode执行提示词-距离放大19%排查与帧率显示修复.md`
- 红线遵守：主仓库（`qutms_ws`，基线 `a95a3c9`）**零改动**；YOLO 模型（权重/类别/置信度 0.25）**零改动**；所有参数均从代码/配置/话题读出并标注出处，未猜测。
- 当前会话限制：WorkBuddy 会话无 `/dev/nvidia*`、无 `/dev/bus/usb`，`nvidia-smi` 无法通信；因此**第二部分（接真实相机的两项实测）本轮无法执行**，报告里给出可执行步骤与判读标准，待用户在普通终端配合完成。

---

## 0. 台架实测数据复核（前向 x 与横向 y 分开）

坐标定义（用户 2026-12-13 确认）：第一个数是前向距离（深度决定），第二个数是左右偏移（蓝正/红负，fx 决定）。

| 锥桶 | x真 | x测 | **x 测/真** | y真 | y测 | **y 测/真(abs)** | 距真 | 距测 | 距测/真 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 蓝1 | 1.485 | 1.760 | 1.185 | 0.580 | 0.680 | 1.172 | 1.594 | 1.887 | 1.184 |
| 蓝2 | 2.620 | 3.119 | 1.190 | 0.525 | 0.694 | 1.322 | 2.672 | 3.195 | 1.196 |
| 蓝3 | 3.635 | 4.333 | 1.192 | 0.465 | 0.654 | 1.406 | 3.665 | 4.382 | 1.196 |
| 红1 | 1.615 | 1.946 | 1.205 | -0.740 | -0.688 | 0.930 | 1.776 | 2.064 | 1.162 |
| 红2 | 2.610 | 3.089 | 1.184 | -0.665 | -0.699 | 1.051 | 2.693 | 3.167 | 1.176 |
| 红3 | 3.675 | 4.701 | **1.279** | -0.700 | -0.815 | 1.164 | 3.741 | 4.771 | **1.275** |

统计量：

- 前向 x 比：全 6 个 mean 1.2059 / std 0.0367；**去掉红3 后 mean 1.1912 / std 0.0084**（几乎恒定，与距离无关）。
- 横向 y 比：全 6 个 mean 1.1743 / **std 0.1736**（离散，0.93~1.41，且与距离无明显单调关系）。
- 红3 前向放大 1.279（比其余高 8%），同时它的合成距离比也最高，符合提示词"叠加了采样采到背景/更远表面"的判断。

**关键推断**：前向是"整体比例放大"；横向是"比例 + 大离散"。两者病因不同。能同时解释"前向恒定 1.19、横向离散"的机制，必须作用在前向根变量 `z` 上且带比例性，同时横向 `y = (u−cx)·z/fx` 因 `z` 被放大而同比放大，但还叠加 `u` 的采样误差导致离散。

---

## 1. 深度值来源 / 相机配置 / 采样坐标 / 内参链核对表

每个数字都带来源（文件:行号 或 话题名）。install 副本与 src 版逐字一致（已 diff 确认），行号以 src 为准。

### 1.1 深度值来源

| 项 | 值 / 结论 | 来源 |
|---|---|---|
| 前向 x 的标量根 | 深度采样值 `z`：`x_opt=(cx_px−cx0)·z/fx` 只管横向，`z_opt=z`，`x_cam=z_opt` 才成为前向 | `node_yolo_detector.py:498-509,534` |
| 深度图话题 | `/zed2i/zed_node/depth/depth_registered` | declare `:135`；yaml:64；`zed_real_pipeline.launch.py:155`；订阅 `:245` |
| 深度编码/单位 | `32FC1`，米；无 mm→m、无 `/1000` | `node_yolo_detector.py:284-285`；`common_stereo.yaml:96`（openni_depth_mode:false） |
| 采样算法 | 框底上方 25% 处 `cy=y2−0.25h`，11×11 窗口取 finite>0，取最小值 `zmin` 再取 ≤`zmin+0.5` 簇的中位数 | `node_yolo_detector.py:440-466` |
| 框高反推兜底 | `z = fy·cone_real_height / bbox_h`，仅采样失败时触发 | `node_yolo_detector.py:467,474-475` |
| `depth_size_fallback` | declare 默认 **False**；yaml `false`；所有 launch **未覆盖** | `node_yolo_detector.py:120,155`；`yolo_detector.yaml:43` |
| 锥高 `cone_real_height` | **0.305 m**，仅来自代码默认值（yaml 未列出，与 `:113` 注释"single source: config"不符）；旁证 `system_smoke/config/real.yaml:33 expect: 0.305` | `node_yolo_detector.py:113,154` |
| 区分两种来源的日志 | **无**。唯一统计在 `:355-362`，兜底分支 `:467-475` 无任何计数 | `node_yolo_detector.py:355-362,467-475` |

**代码已证实**：默认关闭兜底，正常路径 z 来自深度图采样，且没有乘性放大因子。
**需接相机证实**：运行时 `depth_size_fallback` 是否被人手 `ros2 param set` 打开（本报告最强的待核实项，见 §5）。

### 1.2 相机配置（ZED Mini 串台核对）

| 项 | 值 / 结论 | 来源 |
|---|---|---|
| 一键链实际 launch | `yolo_cone_detection/launch/zed_real_pipeline.launch.py` → 包含 `zed_wrapper/launch/zed_camera.launch.py`，仅传 `camera_model`/`camera_name`/`publish_tf:=false`/`publish_map_tf:=false` | `zed_real_pipeline.launch.py:47-49,67-76` |
| 全仓默认值 | `camera_model=zed2i`、`camera_name=zed2i`（含 skidpad.launch.py、car/bench/sim.yaml）。仓库内**没有任何 `camera_model:=zedm` 的实际传入** | `zed_real_pipeline.launch.py:149-152`；`skidpad.launch.py:86-87`；`profiles/*.yaml` |
| config 选择 | `config/<camera_model>.yaml`，**只由 camera_model 决定，与 camera_name 无关**；zedm/zed2i 共用 `common_stereo.yaml` | `zed_camera.launch.py:267-271,419-425` |
| 抓图分辨率 | zedm=`HD1080`；zed2i=`HD720`（名义 1920×1080 vs 1280×720，比例约 1.5） | `zedm.yaml:9`；`zed2i.yaml:10`；解析 `zed_camera_component_main.cpp:1279-1325` |
| 深度档位 | `NEURAL_LIGHT`；`depth_precision: FP16`；`openni_depth_mode: false`（米） | `common_stereo.yaml:92-96` |
| 发布分辨率 | `pub_resolution: NATIVE`，NATIVE 分支 `mCustomDownscaleFactor=1.0`，发布像素=grab 像素，**无下采样** | `common_stereo.yaml:31-32`；`zed_camera_component_main.cpp:1331-1359,3439-3452` |
| 外部标定文件 | `optional_opencv_calibration_file: ''`（空）；工作区无 ZED 标定文件 | `common_stereo.yaml:37` |
| baseline | 由 SDK 从硬件读取，YAML 不写死；URDF 里 zedm=0.063 / zed2i=0.12 只影响 TF 不影响深度 | `zed_camera_component_main.cpp:6257-6258`；`zed_macro.urdf.xacro:40,60` |
| 标定来源 | fx/fy/cx/cy 来自 SDK `getCameraInformation(mMatResol).calibration_parameters`（当前接入相机的出厂标定，rectified），`camera_model` 不匹配只打 warning、不替换标定 | `video_depth.cpp:816-820,834-837`；`main.cpp:3284,3293-3299` |

**代码/配置已证实**：不存在"zed2i 的 YAML 标定被 Mini 误用"的代码路径——标定始终来自 SDK 当前相机。命名残留（话题前缀 `/zed2i`、camera_name=zed2i）**只改话题名与 TF 帧名，不进入深度数值**。"HD1080/HD720 串台导致深度 ×1.19"在代码中**找不到**乘性链路。
**需接相机证实**：实际接入的是不是 ZED Mini、SDK 报告的 `camera_model`、`camera_info` 的 K 值、实际 grab/publish 像素尺寸。

### 1.3 采样坐标映射

| 项 | 值 / 结论 | 来源 |
|---|---|---|
| YOLO imgsz | 416 | `yolo_detector.yaml:14`（节点默认 640 被覆盖，`:98,202-212`） |
| 框→RGB 原图 | letterbox `r=min(416/H,416/W)`，反算 `1/gain=max(H/416,W/416)`，最后 clip 到 RGB 宽高 | `yolo_inference.py:126,172`；`TCone-YOLO/utils/augmentations.py:118-126`；`general.py:809-822,844-849` |
| RGB→深度图 | **无缩放**，RGB 框坐标直接当深度图下标，只 `np.clip` 到 `depth.shape` | `node_yolo_detector.py:413,440-444,455` |
| 隐含假设 | 代码假设 RGB 与深度分辨率相同（wrapper 设计上同一 `mMatResol`，sim 由同一 sensor 发布） | `main.cpp:3446-3448`；`video_depth.cpp:876-879,1552-1564,1704-1711` |
| 附带 bug | `touches_edge`（`:489`）用 RGB 的 y2 与深度 img_h 比较，分辨率不一致时会误判切边 | `node_yolo_detector.py:489` |

**代码已证实**：映射链 `YOLO→(1/gain)→RGB→×1→深度像素`。若 RGB 与深度分辨率不同且未缩放，采样点会偏移，可能采到锥后地面导致 z 偏大。红3 的额外 8% 与此形态一致，但它无法解释 5 个锥的恒定 1.19（见 §5 判读）。

### 1.4 内参链（管横向，不解释前向 19%）

| 项 | 值 / 结论 | 来源 |
|---|---|---|
| fx/fy/cx/cy 来源 | 从 `camera_info.k` 读取，**不是写死、不读 P/ROI、不读深度 camera_info** | `node_yolo_detector.py:409-411` |
| camera_info 话题 | 真实链 `/zed2i/zed_node/rgb/color/rect/image/camera_info` | `zed_real_pipeline.launch.py:156-157`；订阅 `:246` |
| K 的内容 | SDK 出厂标定按发布分辨率求值；wrapper 填 `k[0]=fx,k[2]=cx,k[4]=fy,k[5]=cy`，width/height=`mMatResol` | `video_depth.cpp:816-820,834-837,876-879` |
| 横向 y 公式 | `x_opt=(cx_px−cx0)·z/fx` → `y_cam=−x_opt` → TF；fx 错只缩放横向 | `node_yolo_detector.py:499,508,512-514` |
| 前向 x 公式 | `x_cam=z`，之后只有刚体变换 `_apply_transform`（含 cam_pitch），**无 scale、无 cos、无表面修正** | `node_yolo_detector.py:501,507,583-604` |

**结论（代码已证实）**：fx 不可能把前向 x 放大 19%。报告不把 fx 写成主因。

### 1.5 台架相机参数未传入检测节点（配置差异，需知悉）

台架一键链 `bench_all.launch.py:72-73` 的 `cam_z=0.85`、`cam_pitch=-0.174533`（-10°）**只传给 GUI 显示/反投影**；检测节点实际用的是主仓库 `zed_real_pipeline.launch.py:179` 的 `cam_pitch=-0.21 rad`（-12°）、架高 0.9 m（`:174`）。两者不一致。但按 §6 灵敏度，2° 俯角差对 5 m 水平距离仅约 3 cm，**不足以解释 19%**，因此它不是主因，只是需要对齐的配置项。

---

## 2. 19% 放大最可能的出处与证据强度

按证据强度排序（详见 §5 的判别实测）：

| 排序 | 候选机制 | 能否解释"前向恒定 1.19、与距离无关" | 证据强度 | 出处 / 待核实 |
|---|---|---|---|---|
| 1 | **框高反推兜底** `z=fy·0.305/bbox_h` 被运行时打开 + 框住的有效物高偏矮 | **部分**：`z/x_true = 0.305/H_框`。**锥高实测 28 cm → 参数只放大 8.9%**；要凑 1.191 需框住的有效物高 ≈0.256 m（框比锥体矮约 2.4 cm，如框底被阴影/地面切割）。单独锥高差已**不足以**解释全部 19% | 中低（机制成立、量级不足，需组合框偏矮或另有来源） | 代码 `node_yolo_detector.py:474`；锥高 `:113`；**已测**锥高 28 cm；**待实测** `ros2 param get /yolo_detector_node depth_size_fallback` |
| 2 | **深度图本身被 SDK 放大**（ZED Mini + NEURAL_LIGHT 档的系统偏差） | 能（若原始深度就 ×1.19）。锥高 28 cm 实测削弱了机制 1 的解释力后，本机制权重上升 | 中（代码无证据，纯 SDK 侧，但排除了机制 1 单独成立） | `common_stereo.yaml:92`；**待实测** 原始深度对卷尺 2/3/4 m |
| 3 | **采样点采到锥后地面**（RGB↔深度坐标/窗口问题） | **不能解释恒定 1.19**（随距离/像素行变化），但**能解释红3额外 8%** | 中低（对红3有解释力） | `node_yolo_detector.py:440-466`；**待实测** 采样点像素与深度分布 |
| 4 | zed2i 标定/分辨率串台 | 不能（标定来自 SDK，代码无乘性链路；1.5/1.9 都不等于 1.19） | 已基本排除（代码层） | `main.cpp:3284`；`common_stereo.yaml:37` |
| 5 | fx / 表面—中心修正 | 不能（fx 只管横向；修正量方向与放大相反，且 0.1 m 是加法） | 已排除 | `node_yolo_detector.py:499,507`；`core.py:79-85` |

**当前结论**：静态代码/配置无法定案——代码里没有写死的 1.19，也没有 zed2i 标定串台路径。最可操作的两项实测（§4）能把范围缩到唯一答案。**若实测 `depth_size_fallback=true` 且锥高实测约 0.25~0.26 m，机制 1 即坐实**；若 fallback=false 且原始深度就 ×1.19，则是机制 2（SDK 侧）。

---

## 3. 帧率显示修复

### 3.1 问题

`core.py` 的 `TopicStats.fps` 旧算法：`span = min(window_sec, max(0.2, last-first))`，`fps = len(events)/span`。低帧率时窗口内只有 1 个事件，`span` 被 0.2 s 下限撑住 → `1/0.2 = 5.0 Hz`，把 0.17 Hz 虚报成 5 Hz。

### 3.2 修复（文件 `bench_viz_ws/src/bench_viz/bench_viz/core.py`）

- 新增 `FPS_SAMPLE_EVENTS=8`、`TopicStats.max_events`，事件队列用 `deque(maxlen=8)` 限制。
- `prune()` 保留至少 2 个事件（0.2 Hz 在 3 s 窗口内只有 1 个，否则会被误判为 0 或触发虚高）。
- 新增 `fps_at(now)`：`n<2 → 0.0`；否则 `rate=(n−1)/(last−first)`；若距最后一帧已过去 `age`，取 `min(rate, n/(span+age))` 让停流衰减。
- `fps` property 调用 `fps_at(time.monotonic())`，与 GUI 的 `stats.push(now=time.monotonic())` 同一时钟基准。

### 3.3 测试结果（17 项单测全过，含 3 档）

| 场景 | 期望 | 实测 |
|---|---|---|
| 0.2 Hz（5 s/帧） | 0.2，不虚高 | 0.200000 |
| 1 Hz | 1.0 | 1.000000 |
| 10 Hz | 10.0 | 10.000000 |
| 单事件 | 0.0 | 0.0（0 s 与 3 s 后均为 0） |
| 10 Hz 停流 5 s | 显著下降 | < 2.0 |
| 事件上限 | 8 | 8 |

新增用例：`test_fps_0_2hz_is_not_false_high` / `test_fps_1hz` / `test_fps_10hz` / `test_fps_single_event_is_zero` / `test_fps_decays_when_stream_stalls` / `test_fps_max_events_cap`。
离屏 ROS 烟雾测试：检测 10.5 Hz、建图 10.0、规划 10.0、两路图像 10.0，显示值与仿真注入的 10 Hz 一致。

---

## 4. 报告打标完成说明

### 4.1 改动

`core.py` 的 `build_report()` 新增 `settings` 参数；`report_to_markdown()` / `report_to_text()` 输出"采集设置打标"和"分轴测/真比"。缺省键写 `未记录`（常量 `NOT_RECORDED`），**不推测**。

`main_window.py` 的"报告"页新增可手填设置区：深度档位、取数方法、YOLO imgsz、锥高参数、框高反推兜底；`cam_z`/`cam_pitch` 从启动参数带入（只读显示）；表面—中心修正沿用原有 spin。采集时把这些值传给 `build_report(settings=...)`。留空字段 = 未记录。

### 4.2 打标字段与来源

| 字段 | 来源 | 缺省 |
|---|---|---|
| depth_mode / sampling_method / imgsz / cone_real_height / depth_size_fallback | 用户手填（建议接相机时按 §5 实测填写） | 未记录 |
| cam_z / cam_pitch | 启动参数 `bench_viz.launch.py:28-29`（0.85 m / -0.174533 rad） | 实传值 |
| surface_correction_m | 报告页 spin（默认 0.10 m） | 0.100 |

### 4.3 分轴比值

每行 pair 新增 `x_ratio`、`y_ratio`（及原始/修正版），报告表新增 `x测/真`、`y测/真` 两列，summary 新增 `mean_x_ratio`/`mean_y_ratio` 等。单测 `test_report_settings_stamp_and_axis_ratios` 验证：手填生效、缺省=未记录、x/y 比分别为 1.2、Markdown/文本均含打标段。烟雾测试确认 `mean_x_ratio`/`mean_y_ratio` 出现在运行时 summary。

---

## 5. 接相机两项实测（待用户配合，本会话无法执行）

### 5.1 实测 A：检测帧率 + 链路状态（判断台架没轨迹是否与仿真同因）

在**普通终端**运行（设备可见），一键启动后另开终端：

```bash
source /opt/ros/humble/setup.bash
source ~/lmr/qutms_ws/install/setup.bash
source ~/lmr/bench_viz_ws/install/setup.bash
# 1) 实时查看各话题 Hz（用修好的显示，或看 GUI 状态栏）
ros2 topic hz /slam/cone_detection
ros2 topic hz /mapping/cone_map
ros2 topic hz /AS/P/pathlimits/partial
# 2) 运行时确认兜底是否打开（关键）
ros2 param get /yolo_detector_node depth_size_fallback
ros2 param get /yolo_detector_node cone_real_height
# 3) 量台架锥桶实际高度（卷尺），记入报告
```

判读：
- 检测 Hz **< 2** → 与仿真同因（检测帧率不满足 cone_mapper 的 2 s 超时 + 1 s 内 4 次观测），建图层无实心锥、GUI 规划状态"无数据/0 点"。
- 检测 Hz **≥ 4** 仍无轨迹 → 断点另有原因，按 SIM_BREAKPOINT_REPORT.md 的逐环表查 `/urinay/cone_map` 锥桶数与 `/AS/P/pathlimits/partial`。
- `depth_size_fallback=true` → 直接坐实机制 1，配合量到的锥高核对 `0.305/H_real ≈ 1.19`。

### 5.2 实测 B：原始深度对卷尺（2 / 3 / 4 m 三点）

锥桶分别放 2 m、3 m、4 m，每项记录：

| 记录项 | 获取方式 |
|---|---|
| RGB 宽高 | `ros2 topic echo /zed2i/zed_node/rgb/color/rect/image --field width,height --once` |
| 深度宽高 | `ros2 topic echo /zed2i/zed_node/depth/depth_registered --field width,height --once` |
| camera_info 宽高 + fx/fy/cx/cy | `ros2 topic echo /zed2i/zed_node/rgb/color/rect/image/camera_info --field width,height,k --once` |
| 锥桶处原始深度值 | ZED SDK 示例/ZED Explorer 读 `depth_registered` 对应像素；或开 `publish_annotated:=true` 从 `/yolo/annotated_image` 找框底采样点后读深度 |
| 检测节点报出的 x | `/slam/cone_detection` 里该锥 `location.x` |

判读：
- **原始深度也 ≈ 真值 ×1.19** → 机制 2（SDK/相机侧），修复在 ZED 配置或 SDK 标定（提案见 §6，需批准）。
- **原始深度准、检测报出 ×1.19** → 机制 1 或 3；若同时 `depth_size_fallback=true` 则是兜底锥高问题，否则是采样坐标/窗口采到锥后地面。

### 5.3 本会话已完成的链路自检（替代参考，非相机实测）

上一轮已在独立 ROS 域用合成锥桶端到端验证：urinay 从 `/urinay/cone_map` 读到 16 锥、输出 `/AS/P/pathlimits/partial` 13 点（x=1.0~4.5），证明规划后端与台架尺度阈值正常，19% 放大发生在**更上游的检测环节**（这与 §1 结论一致）。证据：`evidence/backend_selfcheck.txt`。

---

## 6. 修复方案提案（涉及主仓库，等批准后才执行；本轮零改动）

| # | 文件（主仓库） | 改法 | 默认行为是否变化 | 触发条件 |
|---|---|---|---|---|
| P1 | `yolo_cone_detection/yolo_cone_detection/node_yolo_detector.py:467-475` 附近 | 加一行节流日志（如每 100 条打印一次 z 来源 `depth` / `size_fallback`、锥 ID、bbox_h、锥高参数） | 否（仅日志） | 确认兜底是否真的被调用；本次排障核心 |
| P2 | 同上 `:440-466` | 采样坐标乘 `depth_w/rgb_w`、`depth_h/rgb_h` 缩放；`win=5` 按同一比例缩放 | 否（RGB=深度时比例为 1，行为不变） | 仅当实测 RGB≠深度分辨率且确认采到地面 |
| P3 | 同上 `:113` + `config/yolo_detector.yaml` | 把 `cone_real_height` 显式写进 yaml（消除"代码默认 vs yaml 注释"不一致），并把台架实测锥高作为参数传入 | 是（若改默认值）；建议只补 yaml 同值 0.305、不改默认 | 实测锥高 ≠ 0.305 且确认走兜底 |
| P4 | `yolo_cone_detection/launch/zed_real_pipeline.launch.py:174-179` | 把台架实测 cam_z=0.85、cam_pitch=-10° 作为 launch 参数传入（对齐 bench GUI） | 是（几何投影值变化）；仅在台架专用 launch 覆盖 | 需要前向距离精度时 |
| P5 | ZED wrapper `common_stereo.yaml:92` 深度档 | 若机制 2 坐实，试 `NEURAL` / `ULTRA` 档对比深度精度 | 是（深度质量/帧率变化） | 原始深度实测确有比例偏差 |

**以上均未在本次执行。** 台架工具仓库内已完成的改动见 §7。

---

## 7. 本轮实际改动清单（仅台架工具仓库 `bench_viz_ws`）

- `src/bench_viz/bench_viz/core.py`：帧率算法重写（`FPS_SAMPLE_EVENTS`、`max_events`、`fps_at`、停流衰减）；`build_report` 增加 `settings` 采集打标（缺省"未记录"）与 x/y 分轴比；`report_to_markdown`/`report_to_text` 输出设置表、分轴比段与逐点 x比/y比列。
- `src/bench_viz/bench_viz/main_window.py`：报告页新增手填设置区，采集时传入 `settings`。
- `src/bench_viz/tests/test_core.py`：新增 6 项帧率测试 + 1 项打标/分轴比测试，共 17 项全过。
- 已 `colcon build --packages-select bench_viz` 成功；离屏 ROS 烟雾测试通过。

---

## 8. 未确认项清单

1. **运行时 `depth_size_fallback` 的真实值**（决定机制 1 是否参与）——需接相机 `ros2 param get`。
2. ~~台架锥桶实际高度~~ **已测：28 cm**（用户 2026-12-13 提供）。推论：参数 0.305 只比实际大 8.9%，纯锥高差凑不出 19%；若兜底开启，还需 YOLO 框比锥体矮约 2.4 cm（框住的有效物高 ≈0.256 m）才凑得满 1.191。
3. **原始深度是否本身 ×1.19**（机制 2）——需 2/3/4 m 原始深度对卷尺。
4. **RGB / 深度 / camera_info 实际宽高是否一致**——决定采样坐标是否错位（机制 3）。
5. **ZED Mini 实际 camera_model / SDK 报告型号 / K 值**——仓库默认是 zed2i，需接相机确认现场覆盖。
6. **台架检测实际 Hz**——决定没轨迹是否与仿真同因（<2 Hz 同因；≥10 Hz 另有原因）。
7. **红3 额外 8%**——采样采到背景 vs 卷尺读数误差，需重测该点确认。

---

## 9. 验收对照

- [x] 19% 放大定位到具体代码行：`node_yolo_detector.py:474`（兜底公式）、`:113`（锥高 0.305）、`:440-466`（采样）；并明确还差 §5 两项实测才能定案。
- [x] 帧率显示 0.2 Hz 不再虚高，测试覆盖 0.2/1/10 Hz 三档。
- [x] 报告带设置打标（缺省"未记录"，不编造）。
- [ ] 台架检测 Hz 实测值 + 与仿真同因结论——待用户接相机（§5.1）。
- [ ] 原始深度对卷尺 2/3/4 m 三点——待用户接相机（§5.2）。
- [x] 主仓库零改动、YOLO 模型零改动（本轮仅改 `bench_viz_ws`）。

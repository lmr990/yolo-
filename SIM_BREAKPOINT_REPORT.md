# 仿真接台架工具自测报告：定位「有锥桶没轨迹」断点

- 测试时间：2026-12-12 晚（GMT+8）
- 工作空间：`/home/lmr/lmr/bench_viz_ws`
- 主仓库基线：`/home/lmr/lmr/qutms_ws`，HEAD `a95a3c924dc08c728656faa9648548dbd47d9bea`（`a95a3c9`）
- 仿真命令：`ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py track:=small_oval planner:=urinay gazebo_gui:=false rviz:=false`
- 台架 GUI 命令：`ros2 launch bench_viz bench_viz.launch.py`（只订阅，不发布）
- ROS 域：统一使用 `ROS_DOMAIN_ID=37`；探测脚本与仿真在**同一 Bash 会话/网络命名空间**内运行，避免 DDS 跨命名空间发现失败

> 结论先行：仿真中链路断在 **检测 → 建图** 的时序门限。原始检测话题有锥桶，但本机 CPU 推理只有约 **0.17 Hz（5.82 s/帧）**，而 `cone_mapper` 有 **2.0 s 输入超时**并要求 **4 次观测 / 1.0 s** 才能确认锥桶，因此建图层始终 0 个确认锥桶；后续编 ID、规划、中线和 GUI 轨迹自然全空。不是话题名错、不是消息类型错、也不是 GUI 没订阅。

## 0. 红线复核

| 红线 | 结果 | 证据 |
|---|---|---|
| 不改主仓库 | **通过** | 开工前/后 `git -C /home/lmr/lmr/qutms_ws status --porcelain=v1` 完全一致：5 个已跟踪文件修改 + 4 个未跟踪项为开工前既有状态；未新建/修改主仓库文件 |
| 不改 YOLO 模型/权重/类别/置信度 | **通过** | 仅读取 `yolo_detector.yaml`：`weights=.../best.pt`、`conf_thres=0.25`、类别映射写死在 `node_yolo_detector.py`；本次未改这些文件 |
| 仿真结论不冒充台架结论 | **通过** | 下文把“仿真 CPU 环境结论”“算法级验算”“台架待验证”分开写 |
| 参数不猜 | **通过** | 所有 Hz/数量/颜色来自 `evidence/sim_chain_probe.json` 或仿真日志；配置项给出代码文件与行号来源 |

## 1. 仿真逐环检查表

数据来源：`evidence/sim_chain_probe.json`（90 s 实测）、`evidence/sim_unified.log`、`evidence/gui_capture.log`。

| 环节 | 话题（代码核实） | 90 s 内消息数 | 实测 Hz | 锥桶/点数 | 颜色/标志 | 结论 |
|---|---|---:|---:|---|---|---|
| 原始检测 | `/slam/cone_detection` | 14 | **0.1718** | 平均 8.357、最新 9、最大 9 | 最新帧：蓝 2、黄 3、橙小 4 | 话题活着，锥桶数对得上仿真画面；但平均间隔 **5.8198 s**、最大 **6.3095 s**，远低于建图确认所需节奏 |
| 建图 | `/mapping/cone_map` | 790 | **9.9481** | 平均 0、最新 0、最大 0 | 无颜色 | 话题活着但**确认锥桶恒为 0**；日志多次 `map: 0/9 cones (9 tentative...)` 随后 `No detections for 2.0~2.1s; clearing cone map` |
| 桥接/编 ID | `/urinay/cone_map` | **0** | **0** | 0 | — | 未收到任何消息；因为上游建图为空，`cone_id_mapper` 无输出 |
| 规划（PathLimits） | `/AS/P/pathlimits/partial` | **0** | **0** | 0 | `new_path=true` 帧数 0 | 断在规划输入之前；没有 `new_path` 可统计 |
| 规划中线（下游） | `/planning/midline_path` | **0** | **0** | 0 | — | 同样为空，GUI 自然无中线 |
| GUI 状态 | — | — | — | 原始检测 9、建图 0、路径点 0 | 状态栏：`path: 无数据`、`midline: 无路径`；检测行 `5.0 Hz / 最新 1.8 s / 累计 2`，建图行 `10.1 Hz / 累计 148` | 截图 `evidence/gui_sim_offscreen.png` 显示原始检测空心点、无实心建图点、无中线 |
| 仿真真值参照 | `/ground_truth/global_map` | 4321 | **49.5262** | 最新 61 | 蓝 27、黄 30、橙大 4 | 仿真世界/赛道/锥桶已正确加载，排除“仿真没锥桶” |

截图：`evidence/gui_sim_offscreen.png`。图像面板显示“等待图像…”是因为 GUI 默认 ZED 原图话题为真实 ZED wrapper 的 `/zed2i/zed_node/rgb/color/rect/image`，而仿真 xacro 重映射到 `/zed2i/zed_node/rgb/image_rect_color`；图像不属于轨迹链，未为仿真改主链话题名。

## 2. 轨迹断点结论

### 2.1 断点位置

**断在原始检测 → cone_mapper 建图之间，具体是“检测帧率不满足建图确认/超时门限”。**

证据链：

1. `yolo_detector_node` 日志：`device=cpu`、`infer=5634~6823 ms`、`FPS: 0.2`，探针实测 0.1718 Hz。
2. `cone_mapper_node` 参数：输入超时 `input_timeout_sec=2.0`，建立确认 `confirm_min_obs=4`、`confirm_span_sec=1.0`、`confirm_radius=0.15 m`（`cone_mapping/node_cone_mapper.py:55-87`；纯逻辑 `cone_mapper.py:190-200`）。
3. 每 5.8 s 才来一帧检测，超过 2.0 s 输入超时就清图，且 1.0 s 内拿不到 4 次观测；日志中反复出现 `No detections for 2.0~2.1s; clearing cone map`。
4. 结果：建图话题虽然 9.95 Hz，但 790 帧全部 0 锥；`/urinay/cone_map`、两条规划话题 0 条。

### 2.2 是配置问题还是代码问题

- **不是话题名/消息类型问题**：探针成功订阅到 4 个真实话题，消息类型均匹配。
- **不是主链代码算错**：`cone_mapper` 行为与配置一致；本次 CPU 推理速率远低于配置假设（配置注释写“inference ~0.1–0.3 s”，实测 5.6–6.8 s/帧）。
- **属于运行环境导致的时序配置失配**：WorkBuddy 会话中 YOLO 回退到 CPU；用户普通终端有 RTX 3060，需在那里复测 GPU 推理速率后再定性。若 GPU 实机仍慢，才考虑调大 `input_timeout_sec` / `confirm_span_sec` 或降低推理分辨率；那是**主仓库改动，必须另行批准**。

### 2.3 台架复测时要看的三项

1. 建图层有没有实心锥桶：GUI 状态栏“建图”累计帧数正常但锥桶详情是否有 `M1/M2…`；报告能否匹配出锥桶。
2. 状态栏“中线”一行写的什么：现在会显示 `有效 | N 点 | L m | new_path=True/False`；若显示 `无路径（new_path=..., 点数=0）`，说明规划输入仍空。
3. 锥桶摆法与颜色：左右边界颜色是否分明（蓝=左、黄=右），是否有 UNKNOWN 或橙大/橙小混用；真值录入颜色要与测量一致。

## 3. 轨迹量化

### 3.1 仿真真实链路

本次仿真没有产生任何规划中线消息，因此无法给出真实仿真轨迹抖动：

| 指标 | 数值 |
|---|---|
| 采集期间中线帧数 | 0 |
| 有效帧数 | 0 |
| 中线存在率 | 0/0，无法计算（不是 0%） |
| 3 m / 5 m 横向抖动 σ | 无数据 |
| 平均横向位置 | 无数据 |

这本身就是断点证据：轨迹不存在，不是“轨迹抖”。

### 3.2 工具自检（合成中线，非仿真/台架精度结论）

离屏 ROS 冒烟测试 `evidence/smoke_output.txt` 对应的运行时输出：

| 指标 | 数值 |
|---|---|
| 中线存在率 | **100/100 = 100.0%** |
| 3 m / 5 m 横向抖动 σ | **0.000 m / 0.000 m**（合成直线路径 `path.path = (x,0)`） |
| 中线平均横向位置 | **0.000 m** |
| 每帧点数 | 9 点 |

说明新增采集/报告代码本身能正确拿到有效帧、点数与横向位置；这些数字不能代替真实赛道抖动。

## 4. 步骤三三处改动及测试

| 改动 | 实现位置 | 行为 | 测试证据 |
|---|---|---|---|
| 匹配看颜色 | `core.py`：`color_family`、`colors_compatible`、`match_cones_with_diagnostics` | 蓝不能配黄；UNKNOWN 可配任意已知颜色；橙大/橙小视为同族；错色候选单列“颜色错误候选关联”，并保持漏检/误检 | `test_colour_mismatch_is_rejected_and_counted`、`test_unknown_colour_is_compatible` 通过 |
| 原始检测进报告 | `main_window.py`：`capture_raw_samples` + 独立 `MapTracker`；`core.py`：`build_report(raw_pairs=...)`、原始误差列 | 原始检测独立取 10 s 均值后与真值比，与建图层误差并列；可分开看“检测器偏多少、建图平滑掉多少” | `test_raw_error_and_surface_correction` 通过；冒烟测试 `raw pairs: 5` |
| 远锥 ID 半径 | `MapTracker._radius_for` | `radius = max(0.35 m, max(锥距, 轨迹距) × 0.08)`；8 m 锥半径 0.64 m，远锥抖动不再拆 ID | `test_far_cone_id_is_not_split_by_jitter`：8 m ±0.3 m 抖动仍为同一 ID，σ>0.1 m |
| 中线量化（工具缺失项） | `core.py`：`lateral_at_forward`、`path_metrics`；`main_window.py` 采集 path 帧；`ros_bridge.py` 修正 valid 语义 | 采集中线有效标志、点数、3 m/5 m 横向位置；报告给存在率、σ、均值 | `test_lateral_interpolation_and_path_metrics` 通过；冒烟 100/100 有效 |
| 表面—中心修正 | `core.py`：`radial_correct`、`surface_correction_m`；GUI 可填；launch/ROS 参数 | 报告同时给原始与修正后误差；默认 0.10 m，注明需现场实测 | `test_raw_error_and_surface_correction` 修正后误差 0；配置文件 `evidence/sim_distance_check.json` |

自检结果：

- `PYTHONPATH=src/bench_viz python3 -m unittest discover -s src/bench_viz/tests -v`：**10 项全部 OK**（原 5 项未挂）。
- `QT_QPA_PLATFORM=offscreen` 冒烟：**通过**；5 对 / 0 漏检 / 0 误检 / 5 原始对 / 颜色错误 0 / 中线 100% 有效 / 两路图像均收到。
- `colcon build --packages-select bench_viz`：**成功**；只有 setuptools 的 byte-compiling 警告。

## 5. 距离问题：先排除「算错」

### 5.1 仿真验算

由于真实仿真链路断在建图前，无法拿到“仿真 YOLO 深度 → 建图锥桶”的实测位置。因此做了一个**算法级验算**，不是真实深度精度结论：

- 真值来源：`qutms_ws/src/eufs_tracks/csv/small_oval.csv` 起车点附近 8 个锥桶（蓝/黄/橙大各若干）。保存为 `evidence/sim_truth_small_oval_near_start.json`。
- 输入模型：模拟深度打到锥桶前表面，位置沿径向比中心近 0.10 m。
- 走与 GUI 完全相同的 `match_cones_with_diagnostics` + `build_report` + 修正逻辑。

结果（`evidence/sim_distance_check.json` / `.md`）：

| 指标 | 数值 |
|---|---:|
| 匹配对数 | 8 |
| 漏检 / 误检 / 颜色错误 | 0 / 0 / 0 |
| 原始层平均位置误差 | **0.100 m** |
| 建图层平均位置误差 | **0.100 m** |
| 修正后平均位置误差 | **~0.000 m** |
| 原始/建图平均距离误差 | **-0.100 m** |
| 修正后平均距离误差 | **~0.000 m** |

判读：报告算法、颜色匹配、平均和表面—中心修正本身**没有系统性偏置**。因此当前“算错”类别中，报告层已排除；台架距离不准更可能来自真实深度测量（测不准）或前表面修正量不适配。这个结论**不能**反过来证明仿真 YOLO 深度是准的——本次没跑到那一步。

### 5.2 表面—中心修正已进报告

- 新增 ROS/GUI 参数 `surface_correction_m`，默认 `0.10 m`。
- 报告表同时给：`原始检测误差`、`建图位置误差`、`修正后位置误差`、`距离误差(原始)`、`距离误差(修正)`。
- 分组统计也增加修正后平均/最大误差。
- 默认值依据：小锥桶底宽约 0.2 m，半宽约 0.1 m；**必须用现场实际锥桶宽度复测后填写**。

### 5.3 主链可调开关盘点（只盘点，未改主仓库）

| 项 | 当前值/方法 | 来源 | 可切换性 |
|---|---|---|---|
| YOLO 权重 | `compared-results/model/TCone-YOLO_model/weights/best.pt` | `yolo_detector.yaml:10` | ROS 参数可改，但红线禁止本次改 |
| YOLO 类别/置信度 | 0=red→ORANGE_SMALL, 1=blue, 2=yellow；`conf_thres=0.25` | `node_yolo_detector.py:37-43`、`yolo_detector.yaml:17` | 置信度是 ROS 参数；类别映射写死 |
| 推理分辨率 | `imgsz=416` | `yolo_detector.yaml:14` | ROS 参数可改 |
| 推理设备/精度 | `device=""`、`half=true` | `yolo_detector.yaml:23-24` | ROS 参数可改；本会话实测回退 CPU |
| 处理周期 | `process_period_sec=0.1` | `yolo_detector.yaml:27` | ROS 参数；实际被 5.8 s 推理自限 |
| 深度范围 | `min_range=0.5`、`max_range=15.0` | `yolo_detector.yaml:31-33` | ROS 参数 |
| 深度缺失兜底 | `depth_size_fallback=false` | `yolo_detector.yaml:43` | ROS 参数；默认不编造距离 |
| 几何门 | `size_gate=true`，比例 0.55–2.0 | `yolo_detector.yaml:58-60` | ROS 参数 |
| ZED 深度档位 | `depth_mode='NEURAL_LIGHT'` | `zed_wrapper/config/common_stereo.yaml:92` | wrapper 配置文件可改；本次未改 |
| 深度精度/输出 | `depth_precision='FP16'`、`openni_depth_mode=false`（32FC1 米） | `common_stereo.yaml:93,96` | 配置文件可改；本次未改 |
| 取深度方法 | 框底部 `y2-0.25h` 附近 5 px 窗口，`min` 后取 `<=zmin+0.5` 簇的中位数 | `node_yolo_detector.py:437-466` | **写死**，无 ROS 开关 |
| 相机安装（真实 launch 默认） | `cam_z=0.9 m`、`cam_pitch=-0.21 rad`（≈12°） | `zed_real_pipeline.launch.py:174-181` | launch 参数；bench 一键脚本另传用户实测 0.85 m / -0.174533 rad |
| 相机安装（仿真 URDF） | 高 0.900 m、俯角 0° | `eufs_racecar/urdf/robot.urdf.xacro:102-104` | 与用户实测值不同；未改 |

### 5.4 相机安装参数灵敏度（5 m 处估算）

模型：相机高 `h=0.85 m`、俯角 10°（向下为负），深度与像素固定，仅改变 TF 中假设的 `h' / pitch'`，求地面点水平前向距离变化。

| 假设变化 | 5 m 处前向距离误差 | 5 m 处高度 z 误差 |
|---|---:|---:|
| 高度 +5 cm（0.85→0.90 m），俯角不变 | **0.000 m** | **+0.050 m** |
| 俯角多下俯 2°（-10°→-12°） | **-0.0327 m** | **-0.174 m** |
| 俯角少下俯 2°（-10°→-8°） | **+0.0266 m** | **+0.175 m** |

结论：当前代码用深度 + TF 反投影，纯高度误差主要体现在报告的 z，不直接改变水平距离；俯角 2° 误差对 5 m 水平距离影响约 3 cm，对 z 影响约 17 cm。若后续改成“由像素+高度反推地面交点”的算法，高度灵敏度会显著变大，需重新验算。

### 5.5 台架对比方案（待批准，未改主仓库）

若台架实测仍有距离偏差，建议按同一场景 A/B 测：

1. **现配置**：ZED `NEURAL_LIGHT` + 当前框底 min-cluster 取深度；记录相机实测高度/俯角与锥桶底宽。
2. **升深度档位**：把 wrapper 的 `depth_mode` 切到 `NEURAL`（或其更高档），其余不变；需改 `zed_wrapper/config/common_stereo.yaml` 或增加 launch 覆盖参数。
3. **换取数方法**：增加可切换参数 `depth_sample_strategy`，默认保持 `base_min_cluster`；实验组用 `center_patch_median`（框中心小块中位数）和 `box_median`（整框中位数）。需改 `node_yolo_detector.py`，默认行为不变。
4. **报告打标**：在 bench_viz 报告里记录 `depth_mode`、`depth_sample_strategy`、`imgsz`、`cam_z`、`cam_pitch`、`surface_correction_m`、锥桶底宽实测值。
5. 每种设置同一场景采集 10 s，导出报告，比较原始层/建图层/修正后误差与 3 m/5 m 抖动。

**以上第 2/3 项涉及主仓库，必须先经用户批准；本次没有执行。**

## 6. 未确认项

1. 用户普通终端（有 RTX 3060）下 YOLO 实际推理 Hz 未测；本次 0.17 Hz 是 WorkBuddy CPU 会话结果，不能直接代表实机。
2. 台架真实锥桶底宽未量；0.10 m 修正量仍是默认值。
3. 台架相机到底用 0.85 m/-10° 还是主链默认 0.9 m/-12°，需要现场确认并统一 launch 传参。
4. 台架真值锥桶坐标未录；本报告中的 8 点真值来自仿真 CSV，只用于算法验算。
5. 仿真没有产生真实中线，因此 `new_path` 语义和 `urinay_path_bridge` 的 1 s `path_timeout_sec` 仅代码核实，未实测。
6. 仿真 RGB 话题名与 GUI 默认真实 ZED 话题不同；图像面板未用于轨迹判断。
7. GUI 截图为离屏抓取的真实话题状态，不是用户桌面窗口截图；X11 根窗口抓取在本会话报“资源暂时不可用”。

## 7. 2026-12-12 20:34 台架实机截图复核：第二处断点

用户提供的台架截图已归档为 `evidence/bench_no_path_screenshot.png`。

### 7.1 截图读数

| 状态行 | 数值 |
|---|---|
| 原始检测 | 10.1 Hz，最新 0.1 s，累计 950，frame=track |
| 建图 | 10.3 Hz，最新 0.1 s，累计 994，frame=track |
| 规划 | 10.3 Hz，最新 0.1 s，累计 814，frame=track |
| 中线 | `无路径（new_path=False, 点数=0）` |
| GUI 图层 | 4 个建图锥（M1–M4），蓝色/橙色各两；详情 M2=(1.577, 0.288) m，σ=0.003 m |
| 图像 | YOLO 7.9 Hz、ZED 21.1 Hz，实际画面正常 |

这说明台架与仿真的断点不同：

- 仿真断在“检测→建图”，因为 CPU 推理 0.17 Hz 触发 2 s 输入超时；
- **台架已走到规划节点**：检测、建图、PathLimits 三个话题都稳定 10 Hz，但 `PathLimits.path` 持续为 0 点、`new_path=False`。

### 7.2 为什么规划输出是空

两个主仓库默认值与台架锥桶尺度不匹配，按链路先后都会挡住轨迹：

1. `cone_id_mapper_node` 默认 `dedupe_radius=1.0 m`、`assoc_dist=1.0 m`（`planners/config/urinay.yaml:11-12`）。`cone_id_mapper.py:62-84` 会把距离簇中心 <1.0 m 的锥桶合并。截图里左右边界锥的横向间距约 0.6–0.8 m（M2 y=+0.288，橙色对侧锥在 y≈-0.3～-0.5），因此蓝/橙边界很可能被合成同一个 ID，`/urinay/cone_map` 只剩约 2 个锥。
2. 即使没有被合并，`urinay` 默认 `min_track_width=2.8 m`（`urinay/config/urinay.yaml:43`）。`WayComputer.cpp:128` 会用 `Edge::trackWidth()` 过滤掉横向宽度 <2.8 m 的边；0.6–0.8 m 的台架锥距会被全部判为“太窄”。没有跨边界边，Delaunay/树搜索无法形成 way，最终 `PathLimits.path` 为空。

这是**台架尺度参数问题**，不是相机/YOLO/GUI 问题；也不是消息没到——规划话题 814 帧已经证明节点在发布。

### 7.3 已在台架工具内做的处理（未改主仓库）

`bench_all.launch.py` 新增可覆盖参数，并在台架一键启动时用更适合小尺度锥桶的默认值：

| 参数 | 新默认 | 作用 |
|---|---:|---|
| `cone_dedupe_radius` | 0.25 m | 避免左右边界锥被合成一个 |
| `cone_assoc_dist` | 0.50 m | 帧间 ID 关联距离，避免跨边界抢 ID |
| `urinay_min_track_width` | 0.40 m | 接受台架 0.6–0.8 m 的横向锥距 |
| `urinay_max_track_width` | 2.00 m | 限制过宽的错误边 |
| `urinay_verbose` | false | 可打开 urinay 内部报告排查 |

实现上没有改主仓库：`cone_id_mapper_node` 和 `urinay_exec` 都仍来自主仓库已安装包，只是在 `bench_viz_ws` 的 launch 里追加 ROS 参数覆盖。`colcon build --packages-select bench_viz` 与 `ros2 launch bench_viz bench_all.launch.py --show-args` 已通过。

### 7.4 复测步骤

1. 重启台架链路：
   ```bash
   ~/lmr/bench_viz_ws/start_bench.sh
   ```
   新默认会自动生效。若要显式指定：
   ```bash
   ~/lmr/bench_viz_ws/start_bench.sh \
     cone_dedupe_radius:=0.25 cone_assoc_dist:=0.50 \
     urinay_min_track_width:=0.40 urinay_max_track_width:=2.00 \
     urinay_verbose:=true
   ```
2. 看 GUI 状态栏“中线”是否变成 `有效 | N 点 | ...`。
3. 若仍无路径，在同一 ROS 域执行 5 s 链路探针，看 `bridge` 一行的 `last_size` 是否仍等于建图锥数：
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/lmr/qutms_ws/install/setup.bash
   source ~/lmr/bench_viz_ws/install/setup.bash
   export ROS_DOMAIN_ID=<与 GUI 相同>
   python3 ~/lmr/bench_viz_ws/tools/sim_chain_probe.py 5 /tmp/bench_probe.json
   ```
   - `bridge.last_size < 建图锥数`：继续调小 `cone_dedupe_radius`；
   - `bridge.last_size` 正常但中线仍 0：继续调小 `urinay_min_track_width`，并看 `urinay_verbose:=true` 日志里的 `FAILSAFE ACTIVATED!` / triangulation 报告。

### 7.5 二次复核：节点名覆盖导致参数文件失效（真正根因）

用户按 7.4 重启后又发来截图（归档为 `evidence/bench_no_path_screenshot2.png`）：建图已有 9 个锥桶，但“规划”行变成红色 `无数据`，中线仍 `无路径`。

在 DDS 图上只读检查到：

| 话题 | Publisher | Subscriber | 说明 |
|---|---:|---:|---|
| `/urinay/cone_map` | 1 | 0 | 桥接节点在发，但 urinay 没订阅它 |
| `/AS/P/pathlimits/partial` | **0** | 1 | GUI 在订阅，但没人发布 |
| `/AS/P/tracklimits/partial` | **1** | 0 | urinay 实际在用默认输出话题 |

这说明 urinay 的参数文件根本没生效：它在用 `input_cones_topic=/AS/P/ccat/cones`、`output_partial_topic=/AS/P/tracklimits/partial` 这些代码默认值。

原因是我上一轮把 urinay 改成直接 `Node(...)` 启动时写了 `name="urinay_exec"`，而 `UrinayNode` 构造函数里的节点名是 `urinay`（`urinay/src/main.cpp:30`），配置文件的键也是 `urinay:`。`__node:=urinay_exec` 覆盖把 YAML 匹配打断了，所以所有 topic/阈值覆盖都失效。这是**台架工具 launch 的回归 bug**，不是规划算法本身的问题。

修复：`bench_all.launch.py` 里把该节点名改为 `name="urinay"`，与构造函数和配置键一致；已重新 `colcon build --packages-select bench_viz`。

独立后端自检（无相机、ROS_DOMAIN_ID=77，证据 `evidence/backend_selfcheck.txt`）：

- 静态 TF `track -> base_link` 单位变换
- 合成 16 个锥桶：`x=1..8 m`，`y=±0.45 m`
- 实测参数：`input_cones_topic=/urinay/cone_map`、`output_partial_topic=/AS/P/pathlimits/partial`、`min_track_width=0.4`
- `/AS/P/pathlimits/partial` 成功输出非空 path：`x=1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5...`，`y=0`

结论：后端逻辑和台架尺度阈值已经可用；用户只需**完全重启**一键链路，让修正后的 launch 生效。

> 说明：WorkBuddy 会话仍看不到 `/dev/nvidia*`、`/dev/bus/usb`，`nvidia-smi` 也失败，因此我无法在本会话里直接打开 ZED 相机；但 DDS 能读到用户终端里正在运行的链路话题，上述根因和后端自检都是在真实话题图/独立后端上完成的。

## 8. 交付物索引

- 报告：`SIM_BREAKPOINT_REPORT.md`（本文件）
- 二次截图：`evidence/bench_no_path_screenshot2.png`
- 后端自检：`evidence/backend_selfcheck.txt`
- 台架无轨迹截图：`evidence/bench_no_path_screenshot.png`
- 逐环数据：`evidence/sim_chain_probe.json`、`evidence/sim_chain_probe.log`
- 仿真日志：`evidence/sim_unified.log`
- GUI 证据：`evidence/gui_sim_offscreen.png`、`evidence/gui_capture.log`
- 距离验算：`evidence/sim_truth_small_oval_near_start.json`、`evidence/sim_distance_check.json`、`evidence/sim_distance_check.md`
- 工具：`tools/sim_chain_probe.py`、`tools/sim_gui_capture.py`
- 代码改动：`src/bench_viz/bench_viz/{core.py,ros_bridge.py,main_window.py,main.py}`、`src/bench_viz/launch/{bench_viz.launch.py,bench_all.launch.py}`、`src/bench_viz/tests/{test_core.py,smoke_runtime.py}`
- 文档更新：`README.md`、`DELIVERY.md`

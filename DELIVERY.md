# 交付说明：支架台架可视化上位机

## 1. 交付内容

- 工作空间：`/home/lmr/lmr/bench_viz_ws`（主仓库 `/home/lmr/lmr/qutms_ws` 之外）。
- `src/driverless_msgs/`：从主仓库整包原样拷贝；`diff -qr` 与源包逐文件一致，13 个 `.msg` 未改。
- `src/bench_viz/`：唯一自有包；PySide6 GUI 节点 `bench_viz_gui`、launch、单元测试与离屏冒烟脚本。
- `start_bench.sh`：一键启动脚本；`bench_viz/launch/bench_all.launch.py`：聚合 launch（ZED Mini + YOLO + cone_mapper + cone_id_mapper + urinay + bench_viz GUI）。
- `README.md`：一页使用说明；本文件：锚点核查与验收记录。

主仓库基线与交付后 `git status --porcelain=v1` 完全一致（HEAD `a95a3c9`，已有 5 个 M 和 4 个未跟踪项为交付前状态），未在 fsaclmr/qutms_ws 中新建、修改或放置任何文件。

## 2. §0 锚点核查（与提示词差异已标注）

| 项 | 提示词值 | 代码核实结果 | 差异说明 |
|---|---|---|---|
| 建图输出 | `/mapping/cone_map`，`driverless_msgs/ConeDetectionStamped`，约 10 Hz | 一致。`cone_mapping/node_cone_mapper.py` 默认 `output_topic=/mapping/cone_map`、`publish_rate=10.0`，10 Hz，QoS BEST_EFFORT/KEEP_LAST(1) | 无 |
| 规划输出 | urinay partial，`output_partial_topic` 来自 urinay.yaml | 话题 `/AS/P/pathlimits/partial`，类型 `driverless_msgs/PathLimits`，中线字段 `path`；但 `output_partial_topic` 实际定义在 `src/urinay/config/urinay.yaml:8`，`src/planners/config/urinay.yaml` 当前只有 `partial_topic`（同值），并无该键 | **差异 1**：字段所在文件与提示词不符，以实际值为准；GUI 默认订阅该话题 |
| 检测原始输出 | 名称以代码为准 | `slam/cone_detection`（默认相对名，根命名空间下等价 `/slam/cone_detection`），`ConeDetectionStamped`；发布节点 `yolo_detector_node` | 无 |
| 清空服务 | `cone_mapper/clear_map`，`std_srvs/Trigger` | 一致。`cone_mapper_node` 创建相对服务名，根命名空间下为 `/cone_mapper/clear_map`；`cone_graph_slam` 无此服务 | 无 |
| 坐标系 | 应为 `base_link`，bench 原点=相机地面投影点 | 消息 header 实际是 `track`；`base_link` 在 `vehicle_bringup/config/profiles/bench.yaml` 中定义为相机正下方地面投影点（cam_x/cam_y/cam_yaw=0，仓库旧值 cam_z=0.90 m，cam_pitch=-0.21 rad）；用户实测更新为 cam_z=0.85 m、俯角 10°（cam_pitch=-0.174533 rad），已作为 bench_viz 一键 launch 默认值传给 `yolo_detector_node` | **差异 2**：锥桶消息 frame 是 `track` 而非 `base_link`。GUI 不做坐标变换，直接按消息坐标绘制；bench 原点仍按相机地面投影点理解 |
| 相机 FOV | 按当前相机参数 | 仿真参数 `camera_fov=1.91986 rad (110°)`；bench 侧由 ZED camera_info 提供，主链锚点中没有稳定 FOV 话题 | **差异 3**：GUI 用 launch 参数 `fov_deg=110` 画扇形，可在启动时改成现场实测 FOV；不新增相机订阅，不违反“只订阅三话题”约束 |

## 3. 实现说明与已知设计决定

- 单进程双线程：rclpy 线程只把消息转成内部 dict 入队；Qt 主线程 33 ms 定时器取队列、算统计、重绘与生成报告。GUI 不发布任何话题。
- `PathLimits` 无显式 validity 字段。原实现用 `new_path == True && path 非空` 判定有效，但 `new_path` 只表示 Way 是否变化，`urinay_path_bridge` 即使它为 False 也按 10 Hz 重发；现改为“非空 path 即有效”，状态栏同时显示点数、长度和 `new_path` 标志，报告另统计有效帧占比。
- `ConeDetectionStamped` 没有锥桶持久 ID，GUI 用颜色/距离最近邻在本地分配 `M1/M2…`。2026-12-12 起匹配半径随距离放大：`max(0.35 m, 距离 × 0.08)`，避免远锥抖动拆成两个 ID；点击“清空”会重置 ID 与小窗口，真值集保留。
- 抖动 σ = 近 10 s 窗口内 (x,y) 样本标准差合成 `hypot(stdx, stdy)`；σ 超阈值（默认 0.15 m）的点画红色警示圈。
- 匹配为 0.5 m 门限的最近邻（全局按距离贪心）；“距离误差”同时给出 Δr=测得距离−真值距离（按原点计）和位置误差 `hypot(Δx,Δy)`，便于看深度随距离变化。
- 类别颜色按仓库 `Cone.msg` 常量：蓝=0、未知=1（灰）、橙大=2/橙小=3、黄=4。提示词“未知橙”与仓库 UNKNOWN=1 的实际约定不同，采用仓库约定并在图例中显示中文名。
- 应用户后续要求，GUI 新增两路图像订阅（超出最初“三话题”约束）：`/yolo/annotated_image`（bgr8，YOLO 框+置信度）与 `/zed2i/zed_node/rgb/color/rect/image`（ZED 原图）。一根独立的图像队列只保留每路最新帧，避免大图堵塞消息队列；Qt 线程用 `QImage` 直接显示，不引入 OpenCV。图像不发布、不进 JSONL 记录。一键 launch 已设置 `publish_annotated:=true`。

## 4. 验证记录

| 验收项 | 状态 | 证据 |
|---|---|---|
| 新工作空间独立 `colcon build` 成功，主仓库 git status 不变 | **已验证** | `colcon build --packages-select driverless_msgs bench_viz` 两个包均 Finished；`install/bench_viz/bin/bench_viz_gui`、`install/bench_viz/lib/bench_viz/bench_viz_gui`、消息生成产物齐全；主仓库状态与基线一致 |
| 支架场景三图层齐全且位置关系正确 | 合成验证 / 现场待验证 | 离屏冒烟：原始 5、建图 5、中线 9 点、约 10.3 Hz；现场锥桶/中线相对位置需上支架确认 |
| 清空按钮立即全清并重新出现 | 合成验证 / 现场待验证 | 冒烟脚本调用服务成功并进入“已清空，重新建图中…”；新帧到达后按正常节奏重画。现场“挪桶后免等 120 s”需实机确认 |
| 5 个已知点误差与手算一致（抽查 <1 cm） | 算法验证 / 现场待验证 | 单元测试匹配 Δx/Δy 到 1e-9；合成 5 点真值误差 max=0.000000 m。现场卷尺抽查未执行 |
| 距离分组统计正确 | **已验证（本地）** | 合成 5 点分组计数 `[1,1,2,1]` 与 1/3/5/7 m 真值距离一致；挪桶后漏检需现场验证 |
| 静止 σ 厘米级、晃动变大 | 算法验证 / 现场待验证 | 单元测试稳定点 σ≈0，抖动点 σ>0.05 m；现场支架晃动未执行 |
| 停检测后消息年龄增长标红、界面不假死 | 代码实现 / 现场待验证 | 统计面板对每话题维护本地接收时刻，>2 s 显示“无数据 Ns”红色；未做停节点实测 |
| 记录→回放报告一致 | 代码实现 / 未端到端验证 | JSONL 记录与进程内定时重放走同一 `_handle_sample`/报告路径；文件选择对话框需人工操作，未自动化 |

自检命令与结果：

- `PYTHONPATH=src/bench_viz python3 -m unittest discover -s src/bench_viz/tests -v`：5 项 OK。
- `QT_QPA_PLATFORM=offscreen python3 src/bench_viz/tests/smoke_runtime.py`（source 工作空间后）：三话题约 10.3 Hz、`clear request: True`、报告 5 对 / 0 漏检 / 0 误检 / 分组 `[1,1,2,1]` / max err `0.0`。
- `QT_QPA_PLATFORM=offscreen timeout 6s ros2 launch bench_viz bench_viz.launch.py`：进程正常启动并打印 `bench_viz_gui ready`，由 timeout 结束（退出码 124，符合预期）。
- 一键启动：`bench_all.launch.py` 已完成重建与 `--show-args` 解析，ZED/感知/规划/GUI 全部参数可见；`start_bench.sh` 通过 `bash -n`。实机启动需在具备 GPU/USB 设备节点的普通终端执行。
- 图像显示：离屏冒烟测试额外发布两路合成 `sensor_msgs/Image(bgr8, 320x240)`，GUI 两路图像队列均收到最新帧，状态面板两路约 10.3–10.4 Hz，原报告流程仍为 5 对 / 0 漏检 / 0 误检。

## 5. 现场验收建议顺序

1. 启动主链，确认 `ros2 topic list` 能看到三个话题、`ros2 service list` 能看到 `/cone_mapper/clear_map`。
2. `ros2 launch bench_viz bench_viz.launch.py`，确认三图层与“路径有效”。
3. 真值页录入 5 个卷尺点 → 采集 10 s → 导出报告，抽查 2 点误差 <1 cm。
4. 挪动一个锥桶（≤1.5 m）等待约 10 s 看冲突退休；移出视野则用清空键重建，确认报告漏检。
5. 静止/晃动支架对比 σ；停检测节点确认对应行标红且窗口不假死。
6. 记录一段数据并回放，比较两次报告 JSON。

## 6. 2026-12-12 仿真断点排查增补

- 新增中线轨迹量化：采集期逐帧记录 `valid / new_path / 点数 / 车前 3 m、5 m 横向位置`，报告给出存在率、3 m/5 m 横向 σ 和平均横向位置。`tools/sim_chain_probe.py` 只订阅、不发布，用于逐环测 Hz/数量/颜色。
- 真值匹配按颜色族过滤：蓝不能配黄；`UNKNOWN` 可与任意已知颜色配对；橙大/橙小视为同族。同位置错色候选单列“颜色错误候选关联”，并计入漏检/误检。
- 报告新增原始检测层误差列：采集期原始检测独立取最近邻均值后与真值比，和建图层误差并列。表面—中心修正做成 GUI 可填参数 / ROS 参数 `surface_correction_m`，默认 0.10 m，报告同时给原始与修正后误差。
- 仿真结论（CPU 推理环境）：`/slam/cone_detection` 仅 0.17 Hz（平均间隔 5.82 s），`cone_mapper` 输入超时 2.0 s 反复清图，建图层虽然 9.95 Hz 但 790 帧全部 0 锥；`/urinay/cone_map`、`/AS/P/pathlimits/partial`、`/planning/midline_path` 全部 0 条。断点在“检测→建图”的时序门限，不是话题名/消息类型。详细报告见 `SIM_BREAKPOINT_REPORT.md`。
- 算法自检：10 项单元测试 + 离屏 ROS 冒烟全过；合成中线 100/100 帧有效，3 m/5 m σ=0，平均横向=0。仿真真值算法验算：8 锥、原始/建图误差 0.100 m、修正后 ~0 m。
- 主仓库和 YOLO 模型均未改动；主仓库 HEAD `a95a3c9`，工作树状态与开工前一致。
- 2026-12-12 20:34 台架截图显示第二处断点：检测/建图/规划三话题均约 10 Hz，但 `new_path=False, 点数=0`。原因是主仓库默认 `cone_id_mapper.dedupe_radius=1.0 m` 会合并台架上约 0.6–0.8 m 间距的左右边界锥，且 `urinay.min_track_width=2.8 m` 会过滤所有台架尺度跨边界边。
- 只在 `bench_all.launch.py` 内新增参数覆盖：`cone_dedupe_radius=0.25`、`cone_assoc_dist=0.50`、`urinay_min_track_width=0.40`、`urinay_max_track_width=2.00`、`urinay_verbose=false`。`urinay_exec` 改为直接读主仓库已安装配置并叠加覆盖，不改主仓库文件；`colcon build` 与 `--show-args` 已通过。
- 第二轮截图显示规划话题变成“无数据”。DDS 图显示 `/urinay/cone_map` 有发布者但 urinay 订阅数为 0，`/AS/P/pathlimits/partial` 无发布者，`/AS/P/tracklimits/partial` 有发布者，证明 YAML 参数未生效。根因是上一轮直接启动 urinay 时显式写了 `name="urinay_exec"`，覆盖了构造函数节点名 `urinay`，导致键为 `urinay:` 的配置不匹配。已改为 `name="urinay"` 并重建。
- 独立后端自检（无相机，合成 16 窄锥）：`input_cones_topic=/urinay/cone_map`、`output_partial_topic=/AS/P/pathlimits/partial`、`min_track_width=0.4` 均生效，`/AS/P/pathlimits/partial` 输出非空 path。证据见 `evidence/backend_selfcheck.txt`。

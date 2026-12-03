# arm2 / Astra S 眼在手上标定

默认配置对应本工程：相机固定在 `arm2_tool_link`，标定板固定在工作台；
**11 列 × 8 行内角点，单格边长 20 mm**（即 12 列 × 9 行黑白格）。
软件默认只读，显式使能手动控制并点击步进按钮后才发送运动指令。
每次停稳后采集；底盘和标定板始终不动。

## 构建和启动

在工作空间根目录运行，使用系统 Python 和 ROS 2 环境：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --packages-select arm_manual_interfaces agv_hardware handeye_calibration \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

依赖由 `package.xml` 声明，包括 OpenCV、NumPy、PyYAML、cv_bridge、
message_filters、tf2_ros 和 std_srvs；缺失时用项目正常的 rosdep 流程安装。

### arm2 + 相机 + PathPlanner 调试入口

组合启动 robot_state_publisher、arm2 硬件、Astra S 和 PathPlanner，不连接 AGV 底盘。
也会自动打开 RViz，固定坐标系为 `arm2_base`，显示机器人模型、TF、
`/path_planner/path_3d` 点云以及 `/path_planner/cartesian_path` PoseArray。
默认 `execute_paths:=false`：机械臂只读、未上电；PathPlanner 可以分割并发布路径，
但硬件会忽略路径。

使用 `batch_mode:=true execute_paths:=true` 时，按 Enter 后会按加入顺序检查包含转场的
整条路径。RViz 中查看 **Batch MoveL execution preview**，然后在批量确认窗口按 **X**，
才会一次发布到 `/path_planner/cartesian_path`。

确认没有另一个 `agv.launch.xml` 或 `ros2_control_node` 在运行，再 source 环境并启动：

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/arm_speed_install3/setup.bash
source install/setup.bash
ros2 launch handeye_calibration arm2_pathplanner_debug.launch.py
```

PathPlanner 默认等待 `/click_point`。可用测试发布器指定图像像素触发一次分割和规划：

```bash
ros2 run pathplanner test_click_publisher --ros-args -p x:=320 -p y:=240
```

只有明确要让 PathPlanner 驱动 arm2 时才启动执行模式：

```bash
ros2 launch handeye_calibration arm2_pathplanner_debug.launch.py execute_paths:=true
```

执行模式会在硬件激活时给机械臂上电；每次发布 `/path_planner/cartesian_path` 都会直接执行，
所以不要在执行模式下使用测试点击点，也不要与另一个控制器管理器并行启动。先在只读模式
检查分割目标、路径和 TF 坐标关系，再决定是否切换到执行模式。

先启动工程中真实机械臂状态反馈、robot_state_publisher 和相机，确认
`arm2_base -> arm2_tool_link` 来自真实关节位置，而非规划目标或模拟状态。
若相机已在运行，不要重复启动：

```bash
ros2 launch camera camera_with_tf.launch.py
```

另一个终端 source 相同环境后启动采集：

```bash
ros2 run handeye_calibration handeye_node --ros-args \
  -p board_columns:=11 -p board_rows:=8 -p square_size_m:=0.020
```

默认订阅 `/color/image_raw` 和 `/color/camera_info`，精确匹配时间戳。
默认基座 `arm2_base`，末端 `arm2_tool_link`，彩色光学坐标系
`camera_color_frame`。这些名称均可用同名 ROS 参数覆盖。

## 图形界面（推荐）

![标定界面预览，使用合成棋盘格与合成位姿，非实机结果](docs/gui_preview.png)

GUI 使用系统 PyQt5（`python3-pyqt5`），与 ROS 2 共用系统 Python。
构建并 source 工作空间后，启动：

```bash
ros2 run handeye_calibration handeye_gui
```

GUI 已内置同一套采集后端，无需另外运行 `handeye_node`。
相机驱动与真实机械臂状态反馈仍需启动。GUI 后端的节点名为
`handeye_calibration_gui`，私有服务位于 `/handeye_calibration_gui/`。

默认启用可靠传输（RELIABLE、KEEP_LAST 深度 1），匹配本仓库相机驱动的发布配置，
避免当前 DDS 环境中大尺寸图像使用 best-effort 时发生接收停滞。
若换用只发布 best-effort 的其他相机驱动，需取消「可靠传输」勾选，
或在命令行节点中设置 `-p reliable_transport:=false`；否则 QoS 不兼容，会收不到数据。

操作流程：

1. 左侧确认图像话题、坐标系与棋盘格尺寸，点击「新建实时会话」。
2. 上方状态显示图像、内参、机械臂 TF 是否就绪；中间预览角点检测。
   图像显示按约 30 FPS 刷新，只保留最新帧，旁边显示实际帧率与显示时图像的年龄。
   角点在独立线程中对最多 480 像素宽的图像检测，最高约 5 Hz；
   同时最多一个检测任务，不积压检测请求。缓存角点叠加最多保留 0.4 秒，
   快速移动时可能暂时滞后，仅作预览参考。
   采样仍用原始分辨率先做 SB 角点检测；对 11×8 这类一奇一偶的内角点布局，
   SB 失败时回退到经典检测，小角点必要时在两倍图上搜索，
   坐标映射回原始图像做亚像素优化，再检查 PnP 和重投影误差。
   这类布局可通过角点周围黑白格方向统一 180° 编号，避免混合两种算法后编号反转；
   角点太小或黑白对比不足时仍拒绝采样，原有重投影阈值不变。
   对内角点行列奇偶性相同的对称板，采样仍只使用 SB。
   预览角点未检出不会直接禁止采样，最终以采样检查结果为准。
3. 停稳机械臂，分别点击「采集训练样本」「采集独立验证样本」。
4. 点击样本表格的行查看已保存的角点图；「返回实时预览」恢复相机画面。
   使用「排除 / 恢复所选样本」管理坏样本，保留原始图像和记录。
5. 至少 15 组有效训练样本后，点击「计算手眼标定」，右侧查看训练和独立验证误差。
6. 点击「导出 TF YAML…」选择候选配置保存位置。GUI 不主动发布或应用外参。

实时预览直接读取最新图像，不依赖内参或机械臂连接。
正式采样仍要求图像、内参精确匹配时间戳，并查询该时刻的机械臂 TF。
同步器最多缓存最近 16 对图像和内参，选择其中最近且对应 TF 已到达的一对，
处理图像比机械臂 TF 先到的情况；图像仍须未过期且晚于本次机械臂停稳时刻，预览持续显示最新图像。
不使用最新 TF 替代图像时刻 TF；
这些条件缺失时，采样按钮禁用。
采样、排除或恢复样本后，界面会清除旧的计算结果，需重新求解后才能再次导出。
计算和 ROS 回调运行于后台线程，不阻塞窗口。

点击「停止采集」后可以新建会话，或「打开历史会话…」选择已有 `session.json`：
历史模式无需连接硬件，可查看样本、排除/恢复样本并离线复算。
历史模式中的样本排除操作会直接保存回所打开的 `session.json`；
求解会更新该目录下的候选结果。需要保留原版本时，先复制整个会话目录。
历史结果不会未经重新求解就显示成当前可导出的结果。

已停止或过期的图像会保留最后一帧供查看，是否在线应以上方状态为准。
视频停止后，帧率会降至 0，而不是保留最后一次的高帧率读数。

后端每 0.5 秒检查接收状态：当话题仍存在发布者、但超过 2 秒没有收到图像或内参回调时，
自动重建两路订阅和时间同步器，重试间隔至少 5 秒，保留已采集的标定样本。
界面也提供「重新订阅相机数据」按钮。这个恢复过程只重建 ROS 订阅，不重启相机驱动。
判断接收中断使用单调时钟；仍持续收到数据但时间戳异常时，会单独提示，
不会靠放宽时间限制允许过期样本进入标定。

可只读查询接收计数、最后接收间隔、图像时间戳年龄与重订阅次数：

```bash
ros2 service call /handeye_calibration_gui/status std_srvs/srv/Trigger '{}'
```

独立命令行后端的同名服务位于 `/handeye_calibration/status`。

## 界面手动控制 arm2（无需 MoveIt）

右侧顶部始终显示运动状态和停止按钮，中部页签为「机械臂控制 / 标定结果」，
底部固定显示训练采样、验证采样与计算按钮。

1. 启动已有实机驱动和 robot_state_publisher，再启动相机与本界面。
   本版本复用 `agv_hardware` 已有 SDK 连接，要求驱动使用默认的**非实时模式**。
   不需要启动 MoveIt；GUI 本身不建立第二条 SDK 连接。
   专用标定启动入口默认只读，操作者在界面勾选使能后才切换模式并上电。
   复用其他硬件启动入口时，上电行为仍由原启动配置决定。
2. 新建实时会话后，等待六个实际关节角度有效、连续停稳至少 0.5 秒。
   确认现场净空、线缆无干涉且急停可用后，勾选「使能 arm2 手动控制」，
   驱动按需切换非实时自动模式、上电并确认控制权，此操作不自动发送关节步进。
3. 选择单步角度（0.1～5°，默认 3°）和关节速度比例（1%～100%，默认 5%），
   点击某个关节的 `− / +`。每次只允许一个单步，其他关节保持本次 SDK 读取的实际位置。
   接口成功只表示 SDK 接受指令；界面会继续等待实际反馈到达目标并停稳。
   速度比例对应 SDK 的 `MoveAbsJCommand.jointSpeed`，实际速度还受原驱动在线调速比例
   和控制器限速影响，不表示测量得到的关节速度。
4. 停稳后采集训练或验证样本。运动中、反馈超过 0.5 秒未更新，或图像早于
   本次停稳时刻时，前后端都会拒绝采样。样本中会额外保存实际关节反馈和时间戳。
5. 「停止当前运动 / 释放手动控制」会请求 SDK 停止、清空运动队列并释放控制权。
   关闭窗口或停止会话时同样先释放控制，并等待实际停稳再退出。
   停止失败或反馈丢失时会保留未确认状态；软件停止不能替代实体急停。

右侧显示的末端 XYZ / RPY 来自配置的 `base_frame → tool_frame` TF，
位置显示为毫米、角度为度；采样文件仍统一使用米、弧度。
在右侧「机械臂控制」中切换「关节 / 笛卡尔」。笛卡尔页支持 X/Y/Z 平移与 Rx/Ry/Rz 旋转，
选择 SDK 基座坐标系或当前 SDK 工具(TCP)坐标系。旋转以当前 TCP 为中心，绕所选坐标轴进行，
使用旋转矩阵组合增量，不直接累加欧拉角。平移过程中保持当前姿态，旋转过程中保持 TCP 位置。

| 参数 | 默认值 | 范围 |
|---|---|---|
| 平移步长 | 5 mm | 0.1～5 mm |
| 旋转步长 | 0.5° | 0.1～2° |
| 平移速度 | 20 mm/s | 0.1～300 mm/s |
| 旋转速度 | 5°/s | 0.1～90°/s |

笛卡尔运动复用当前 SDK 连接，以 `MoveLCommand` 下发，并显式设置 `rotSpeed`，
专用标定入口在空闲状态、操作者使能时将 SDK 在线调速设为 100%，界面速度直接作为单条运动指令速度，
不再额外乘 20%。实际速度仍受控制器限速、加减速及短路径影响；5 mm 短步进不一定达到设定最高速度。
此更改不调整普通启动入口的 `speed_ratio=0.2` 默认配置。
切换新版时停止并释放旧控制会话，再重启驱动，由操作者重新使能；不会修改正在执行动作的在线调速。
一次只接受一个关节或笛卡尔步进。
界面的 SDK TCP 位姿来自 `/arm2_manual/tcp_pose`，表示当前 SDK 工具相对 SDK 工件参考系的实际位姿，
它与标定使用的 ROS `arm2_base -> arm2_tool_link` TF 分别显示。SDK 工具可能与 ROS 末端定义不同；
使用前须核对 SDK 当前工具/工件配置，默认工具也可能就是法兰。
基座方向由 SDK 基座与工件参考系的旋转关系换算，工具方向由当前 TCP 姿态换算。

驱动在短直线/旋转路径的五个点检查 SDK 逆解，拒绝工程关节限位外的解、
相对起点或相邻检查点变化超过 5° 的解，并再次确认工具配置和实际关节未发生变化。
这些检查不提供碰撞规划，也不保证检查点之间的连续路径无奇异点。
笛卡尔运动完成需实际 TCP 达到目标（位置误差小于 0.1 mm、姿态误差小于 0.0005 rad），
且实际关节连续停稳 0.5 秒。SDK 位姿过期不能发起笛卡尔步进；运动中反馈丢失或到位超过 30 秒会请求停止。
很慢的步进可能触发该超时，须减小步长。首次实机笛卡尔验证应由现场操作者使用小步长完成。
驱动端也校验单步、速度和工程 arm2 的 `[-3,3] rad` 关节限位，拒绝越界而不截断目标。
如果实际机械臂或 URDF 限位改变，需要同步调整驱动的手动限位。

手动控制期间，已有的关节话题、笛卡尔话题、路径话题和 WebSocket 机械臂命令会被拒绝，
防止它们与标定步进交叉下发；系统停止入口保留。
GUI 每 0.2 秒发送心跳，驱动检测到超过 1 秒没有心跳时会请求停止并撤销手动控制，
检查周期为 0.2 秒。这是软件保护机制，实际停机还取决于网络、SDK 和控制器响应。

接口由 `agv_hardware` 提供：

| 接口 | 类型 | 含义 |
|---|---|---|
| `/arm2_manual/enable` | `std_srvs/SetBool` | 申请 / 释放手动控制；释放时请求停止 |
| `/arm2_manual/jog` | `arm_manual_interfaces/JogJoint` | 关节编号 0～5、有符号弧度步长、关节速度比例 |
| `/arm2_manual/cartesian` | `arm_manual_interfaces/JogCartesian` | 轴 0～5、坐标系 0 基座/1 工具、增量 m/rad、速度 m/s 与 rad/s |
| `/arm2_manual/cartesian_preview` | `arm_manual_interfaces/JogCartesian` | 只读目标预检；检查逆解和限位，不复位队列、不发送运动，可在未上电时使用 |
| `/arm2_manual/controller_logs` | `std_srvs/Trigger` | 只读控制器最近十条日志 |
| `/arm2_manual/tcp_pose` | `geometry_msgs/PoseStamped` | SDK 实际 TCP，相对 SDK 工件参考系；frame_id=sdk_reference，仅成功读取时发布 |
| `/arm2_manual/stop` | `std_srvs/Trigger` | 停止与清空队列，保留手动控制权 |
| `/arm2_manual/heartbeat` | `std_msgs/Empty` | 手动控制端心跳 |
| `/arm2_manual/joint_states` | `sensor_msgs/JointState` | SDK 成功读取时发布的实际六轴位置 |
| `/arm2_manual/power_state` | `std_msgs/Int32` | SDK 电源状态：0 已上电、1 未上电、2 急停、3 安全门、-1 未知 |

GUI 的停止按钮使用 `enable=false`，同时停止并释放控制。
「机械臂手动服务前缀 / 实际关节反馈话题」可在左侧配置；这两个设置也支持
`arm_service_prefix`、`arm_feedback_topic` ROS 参数。

提供专用的无 MoveIt 硬件入口（默认连接并读取，不自动上电）：

```bash
ros2 launch handeye_calibration arm2_manual_hardware.launch.py
```

此入口只启动 robot_state_publisher、ros2_control 和关节状态广播器，
不启动 MoveIt、导航、底盘连接或相机；底盘初始化 DO 和重定位也被关闭。
`robot_ip` 默认复用已有 `agv_hardware/config.hpp`；`local_ip` 默认 `auto`（SDK 本机地址留空），
非实时连接由操作系统选择出站网卡。也可以通过启动参数明确覆盖两个地址。
专用入口向硬件传入 `manual_start_unpowered=true`，其他启动入口的既有激活行为不变。
专用入口还会关闭旧 WebSocket 服务/客户端和旧机械臂指令话题入口，避免外部任务在
操作者使能之前下发运动；只保留本界面的显式手动服务和反馈。
如果已有硬件和 TF 节点运行，请复用它们，不要再开一套。
在另外两个终端分别启动相机和 `ros2 run handeye_calibration handeye_gui` 即可。

## 手动采集接口

1. 检查彩色内参和畸变系数确实匹配当前分辨率。内参不准确时，先做相机内参标定。
2. 每次停稳后采集一组，推荐 20～30 组训练数据，至少 15 组：

   ```bash
   ros2 service call /handeye_calibration/capture std_srvs/srv/Trigger '{}'
   ```

3. 改变距离、位置和倾角，让末端绕不同方向旋转，避免仅平移或只绕一个轴。
   完整棋盘格始终在视野内。普通棋盘格存在角点编号对称歧义，保持同一面朝向相机，
   不要在画面内旋转接近 180°；检查保存的 `_corners.png`，保持编号起点对应同一物理角。
   如果编号翻转，该样本不可混入求解，应重新采集或离线剔除。
4. 另外采集至少 5 组新姿态作为验证数据，不参与拟合：

   ```bash
   ros2 service call /handeye_calibration/capture_validation std_srvs/srv/Trigger '{}'
   ros2 service call /handeye_calibration/solve std_srvs/srv/Trigger '{}'
   ```

失败会返回原因，如图像过期、缺少对应时刻的 TF、角点不全或重投影误差大。
图像应在停稳后获取；采样会检查实际关节反馈连续停稳至少 0.5 秒，且图像不得早于本次停稳时刻。驱动时间戳是发布时刻，
不是硬件曝光时刻，所以停稳采集也是降低时间偏差影响的必要条件。

数据保存在 `~/handeye_sessions/<时间>/`，可用 `output_directory` 参数修改。
每组保存原图、标注图、角点、内参、时间戳、机械臂位姿和标定板位姿。

输出：

- `session.json`：原始采样信息，可修改副本剔除坏样本后复算。
- `result.json`：`T_tool_camera` 及训练/独立验证误差。
- `camera_tf_candidate.yaml`：候选彩色相机外参，单位米，四元数 xyzw。

离线复算，不需要连接硬件：

```bash
ros2 run handeye_calibration handeye_solve /完整路径/session.json
```

误差计算为每个姿态的 `T_base_tool @ T_tool_camera @ T_camera_board`，
与第一组训练数据算出的固定标定板位姿比较，报告位置和旋转的 RMS、最大值。
这是固定板一致性指标，不代表绝对抓取精度。验证误差应满足实际任务要求；
没有验证样本时输出 `validation: null`，不能据此确认标定成功。
求解服务成功仅表示已产生候选结果，不表示通过精度验收。

## 本工程相机注意事项

- `camera/src/nodes/astras_node.cpp` 在发布前水平翻转图像，但仍使用原始内参。
  当前 GUI 默认不撤销这次翻转，与当前 PathPlanner 的像素投影约定保持一致；之前
  同一批固定棋盘数据中，这个约定的固定板残差明显小于撤销翻转的结果。勾选
  “撤销驱动的水平翻转”会切换到未翻转图像约定，必须同时让后续视觉定位使用同一约定，
  不能只单独切换标定端。若更换相机驱动，应重新核对图像、内参和 PathPlanner 的约定。
- 不使用现有相机静态 TF 参与求解，仅查询机械臂基座到末端的 TF。
  输出对应 PnP 光学坐标系：x 向右、y 向下、z 向前。
- 当前求解使用 OpenCV Park 方法。旧 Windows 采集程序虽然读取了 Rokae SDK 法兰位姿，
  但 `SaveImg()` 实际写入的是预设目标位姿字符串；当前 ROS2 采集器记录机器人反馈 TF，
  避免把目标位姿当作实际位姿。旧程序的法兰原点与当前 URDF `arm2_tool_link` 也不同，
  新结果应以会话中记录的 `tool_frame` 为准，不应直接混用旧法兰外参。
- 此处末端是 `arm2_tool_link`，不是控制器上任意配置的 TCP。
  若改用控制器反馈，需要先统一参考基座与 TCP 定义。
- 全流程使用米。不要再经过已有 `handeye_txt2yaml.py` 的毫米转米步骤。
- 不自动覆盖 `camera/config/camera_tf.yaml`，也不发布候选 TF。
  验证合格后可人工把候选外参写入工程配置，重建 camera 包并重启相机。
- 当前相机节点把相同外参同时发布给彩色和深度坐标系。
  本次只标定彩色光学坐标系，不能据此认为原始深度光学坐标系已标定。
  只有确认深度已配准到彩色坐标系时才可共用，其他情况需单独接入 RGB/深度外参。

## 验证软件

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=215 PYTHONPATH="src/handeye_calibration:$PYTHONPATH" /usr/bin/python3 -m pytest \
  src/handeye_calibration/test -q
```

合成数据测试验证变换方向、单位、四元数、独立验证误差与退化姿态拒绝；
GUI 测试使用 Qt offscreen 模式，覆盖历史会话求解、样本排除、导出、
无相机提示及后台线程退出；性能回归模拟 300 毫秒的慢角点检测，
验证视频仍持续刷新，并检查帧缓存与检测任务都不会积压。
实机精度需要上述实际采集流程确认。

手动控制测试使用模拟驱动服务，不连接实机；覆盖单步参数、实际反馈停稳判定、
迟到使能响应、窗口关闭时停止与释放。C++ 驱动的 `manual_hardware_test` 同样注入
假机械臂，验证使能、关节/笛卡尔互斥、坐标系和越界拒绝以及心跳超时停止，不建立机械臂 SDK 连接。
`manual_cartesian_test` 覆盖基座/工具增量、旋转组合、姿态环绕和逆解限位。
GUI 测试覆盖 mm/deg 到服务 m/rad 的换算、SDK TCP 到位判定及迟到运动响应后的停止。

驱动拒绝控制请求的原因会保留在右侧状态、操作记录和节点错误日志中，直到下一次显式使能。
`/handeye_calibration_gui/status` 的 JSON 同时包含 `arm.last_error` 和手动控制状态，便于只读诊断。

短暂重启界面后续采同一固定场景时，可设置节点参数 `resume_session_path` 为原 `session.json` 完整路径。
续采会核对基座、末端、相机、内角点数、单格尺寸、镜像补偿和米单位，使用原目录和样本编号。
相机安装、棋盘格固定位置或机器人基座发生变化后应新建会话，不把不同固定场景混入同一组数据。

手动控制空闲时，界面记录实际关节位置作为基准。没有运动请求却累计偏移超过 0.05°，
或反馈连续 1 秒未停稳时，会请求停止并释放控制，不会自动发送纠偏运动。
界面状态按当前反馈更新；反馈过期或仍在变化时不会沿用历史“已停稳”提示。
SDK 报告空闲不等于实机关节已稳定。此检查不能替代控制器安全功能或实体急停；
若观察到无指令运动，暂停标定并排查控制器/驱动状态。请求和驱动确认会写入节点日志以便核对。

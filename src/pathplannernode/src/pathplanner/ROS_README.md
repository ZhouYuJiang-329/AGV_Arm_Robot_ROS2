# PathPlanner ROS2 节点说明

本文档详细说明 `pathplanner_ros` 包中的 ROS2 节点功能和使用方法。

---

## 目录

1. [节点概览](#节点概览)
2. [pathplanner_ros2_node](#pathplanner_ros2_node)
3. [test_click_publisher](#test_click_publisher)
4. [启动方式](#启动方式)
5. [坐标系说明](#坐标系说明)
6. [调试与测试](#调试与测试)

---

## 节点概览

| 节点名 | 文件 | 功能描述 |
|--------|------|----------|
| `pathplanner_ros2_node` | `pathplanner_ros2_node.py` | 主路径规划节点，基于 SAM2 分割和注意力机制生成超声扫描路径 |
| `test_click_publisher` | `test_click_publisher.py` | 测试节点，发布点击点触发路径规划 |

---

## pathplanner_ros2_node

### 功能描述

SAM2 根据彩色图上的像素提示分割试件。节点使用最新的彩色图和已配准的同尺寸深度图，按候选分数依次检查连通域、正负提示、收缩后的面积和原始有效深度比例。分割失败时本次不发布路径。

- `/click_point` 保持单个正点直接触发。
- `/path_planner/prompts` 一次提交同一目标的 `points`、`labels` 和可选 `bbox`。像素原点在图像左上角，点的格式为 `[x, y]`，标签 `1` 表示前景、`0` 表示背景。省略标签时各点均为前景。框为 `[x1, y1, x2, y2]`，可单独使用。
- `interactive_mode:=true` 在收到彩色图和深度图后打开实时预览。第一次加点或开始画框时冻结当前帧，左键加正点，右键加负点，左键拖动设框。`U` 撤销，`R` 清空并恢复实时预览，Enter 确认后填补深度并规划，`Q` 或 Esc 退出窗口。同一冻结帧内的提示修改复用 SAM2 图像特征。

话题示例（坐标按当前画面填写）：

```bash
ros2 topic pub --once /path_planner/prompts std_msgs/msg/String \
  'data: "{\"points\": [[390,120],[30,40]], \"labels\": [1,0], \"bbox\": [270,55,570,270]}"'
```

### 订阅话题

| 话题名 | 类型 | 默认话题 | 描述 |
|--------|------|----------|------|
| 彩色图像 | `sensor_msgs/Image` | `color/image_raw` | 彩色图像 (BGR8) |
| 深度图像 | `sensor_msgs/Image` | `depth/image_raw` | 与彩色图配准，16UC1 单位 mm，32FC1 单位 m |
| 点击点 | `geometry_msgs/PointStamped` | `/click_point` | 点击点像素坐标 (x, y) |
| 分割提示 | `std_msgs/String` | `/path_planner/prompts` | 同一个目标的一组像素点、标签及目标框，内容为 JSON |

### 多物体规划预览

相机已经运行时，启动批量模式：

```bash
ros2 launch pathplanner ros2_pathplanner_launch.py batch_mode:=true
```

- 第一次加点或画框时冻结整批使用的彩色图和深度图。每选好一个物体，按 **A** 加入任务，再选下一个。重叠区域显示为洋红色。
- **Tab** 切换已选物体，**E** 编辑、**D** 删除当前物体。编辑后按 **A** 保存，**C** 取消当前编辑或清空草稿，**R** 清空整批并恢复实时预览。
- 按 **Enter** 对已保存的物体分别规划。RViz 按编号和颜色显示 `/path_planner/batch_preview`。各物体的位姿、掩码、质检结果和失败原因保存在 `~/pathplanner_result/batches/`。

独立启动的批量模式发布 `MarkerArray` 预览。冻结时若取得对应图像时间戳的臂基座 TF，整批位姿都使用这份变换。否则保留在 `camera_color_frame`。使用臂基座预览时，可把 RViz 固定坐标系设为 `arm2_cartesionbase_link`。

已打开 RViz 时可加 `preview_rviz:=false`，然后手动添加 `MarkerArray` 显示项。arm2 调试组合启动也支持 `batch_mode:=true`。

#### 从批量窗口执行

arm2 组合启动使用 `batch_mode:=true execute_paths:=true` 时，按 Enter 会根据加入任务的顺序连接全部物体，生成相邻物体间的转场，并使用实际六轴反馈检查整条路线。完整路线显示在 RViz 的 **Batch MoveL execution preview**，并随批次保存为 `movl_batch.json`。

在 **PathPlanner - Send batch route** 窗口按 **X**，才会把整条路线一次性发给 `/path_planner/cartesian_path`。按 Esc 返回选取。若缺少冻结时的基座 TF、关节反馈失效、路线检查失败或起始关节角已经变化，终端会报告原因。工件和环境碰撞仍需单独配置场景检查。

### 离线 MoveL 检查

检查器读取批量结果的 `summary.json`，用 arm2 的 URDF 和 KDL 从起始关节角逐段求逆解。每个物体独立检查“起始姿态 → 第 1 点”及后续点间直线段。默认按 5 mm 或 3° 取样，沿段连续使用上一个采样点的关节角作为 IK 初值。

使用记录的实际起始角，按 `arm2_joint1` 到 `arm2_joint6` 的顺序传六个弧度值：

```bash
ros2 run pathplanner movl_check /路径/summary.json \
  --object-id 1 --start-joints "${Q1}" "${Q2}" "${Q3}" "${Q4}" "${Q5}" "${Q6}" --rviz
```

已有 arm2 关节反馈时，也可以用 `--joint-states` 代替 `--start-joints`，读取下一条包含六轴的 `/joint_states`。去掉 `--object-id` 时，各物体分别使用同一起始姿态检查，结果不含物体间转场。

- 批量报告的 `scan_poses` 是探头扫描位姿，检查器用 URDF 的工具偏移换算成 `arm2_tool_link` 目标。也可输入包含 `frame_id: "arm2_cartesionbase_link"` 和 `objects` 的 JSON，每个物体提供 `object_id` 和 `sdk_poses`。每个 SDK 目标可直接填 `[x,y,z,rx,ry,rz]`，位置为米，角度为弧度。
- 输入只有 `camera_color_frame` 时，传入采集当时保存的 `--camera-transform` JSON。字段为 `source_frame: "camera_color_frame"`、`target_frame: "arm2_cartesionbase_link"`、`translation_m` 和 `quaternion_xyzw`。已有基座坐标的批量报告可直接使用。
- 默认生成同目录的 `movl_check.json`。红色为第一处失败，黄色为接近关节限位或奇异性的警告，绿色为采样通过，灰色为失败后无法继续传播关节解的段。报告记录目标点编号、异常在该段中的比例和位置，以及适用的关节名或求解器状态码。
- 使用 `--rviz` 时，在 RViz 添加 `MarkerArray`，话题为 `/path_planner/movl_check`，固定坐标系为 `arm2_cartesionbase_link`，Durability 选 **Transient Local**。

检查使用模型和离散采样。控制器自身的轨迹、软限位和奇异规避由珞石控制器判定。检查器只读取输入和关节反馈，发布可视化标记。

#### 两个物体之间的过渡

```bash
ros2 run pathplanner movl_check /路径/summary.json \
  --transition 1 2 --joint-states --lift-mm 60 --clearance-mm 40 --rviz
```

`--transition 1 2` 按指定顺序连续检查：起始关节姿态 → 物体 1 扫描 → 沿末点法向退刀 → 抬升到巡航平面 → 跨越 → 在巡航平面换姿 → 下降 → 沿入口法向接近 → 物体 2 扫描。整条路线传播同一组连续 IK 初值。离线测试时可换成 `--start-joints`。相机坐标输入同样需要冻结时的基座变换。

- `--up-direction X Y Z` 指定臂基座下的抬升方向，默认 `0 0 1`。巡航平面以批中已采样表面的最高投影为基准，并补偿换姿期间探头偏置扫过的高度。可用 `--obstacle-top-mm` 再提供已测量的障碍物最高投影，以基座原点为零。
- 有已建模的 MoveIt 场景时，加 `--check-scene` 调用 `/get_planning_scene` 和 `/check_state_validity`。报告记录场景内的物体名和被拒绝采样点的碰撞对象。场景需要包含工件、夹具和实际工具的碰撞几何。空场景只能检查模型内碰撞。
- 输出 `movl_transition.json`。RViz 沿用 `/path_planner/movl_check`，通过的转场段以青色显示。遇到碰撞或 IK 失败时标出第一处，后续段标为未检查。候选路线仅用于预览和检查，碰撞后不自动搜索绕行路线。

#### 手动发布已检查的完整路线

```bash
ros2 run pathplanner movl_publish /路径/movl_transition.json
```

默认只验证报告并显示目标数。确认使用的是现场要执行的报告后，加 `--send` 将“A 扫描 → 转场 → B 扫描”一次性发布成 `/path_planner/cartesian_path` 的 `PoseArray`。目标已是 arm2 基座下的工具位姿。发布前读取实际六轴角，若与检查时的起始姿态相差过大，先从当前姿态重新运行 `movl_check`。

硬件处于路径执行模式时，收到这条消息就会尝试执行。硬件日志按目标序号报告发送和到位情况，失败或超时即停止追加目标。发布端的 DDS 收包确认与硬件执行结果分别记录。

### 发布话题

| 话题名 | 类型 | 默认话题 | 描述 |
|--------|------|----------|------|
| 3D 路径 | `sensor_msgs/PointCloud2` | `/path_planner/path_3d` | 3D 路径点 [x,y,z,rx,ry,rz]（单位：米和弧度） |
| 笛卡尔路径 | `geometry_msgs/PoseArray` | `/path_planner/cartesian_path` | 笛卡尔路径（位置单位 m，姿态为四元数） |

### TF 查询

节点通过 TF 将路径从 `camera_color_frame` 转到 `arm2_cartesionbase_link`，并按 `arm2_tool_link` 与 `arm2_toolscan_link` 的变换补偿探头偏移。

### 参数说明

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `color_topic` | string | `color/image_raw` | 彩色图像话题名 |
| `depth_topic` | string | `depth/image_raw` | 深度图像话题名 |
| `click_point_topic` | string | `/click_point` | 点击点话题名 |
| `output_3d_path_topic` | string | `/path_planner/path_3d` | 3D 路径输出话题名 |
| `output_cartesian_path_topic` | string | `/path_planner/cartesian_path` | 笛卡尔路径输出话题名 |
| `scan_mode` | string | `Long` | 扫描模式: `Long` / `Short` |
| `spacing` | int | `10` | 步进间隔（像素） |
| `shrink_factor` | int | `-1` | `-1` 使用毫米边界，`>=0` 使用固定像素半径，`0` 关闭收缩 |
| `mask_safety_margin_mm` | float | `10.0` | 按掩码内原始深度中位数和相机内参换算像素半径 |
| `mask_min_area_ratio` | float | `0.0005` | 收缩后掩码占全图面积的下限 |
| `mask_max_area_ratio` | float | `0.95` | 收缩后掩码占全图面积的上限 |
| `mask_min_depth_valid_ratio` | float | `0.5` | 掩码内填洞前有效深度的比例下限 |
| `fx` | float | `498.3686770748583` | 相机内参 fx |
| `fy` | float | `501.9355502582987` | 相机内参 fy |
| `cx` | float | `314.3019441792476` | 相机内参 cx（主点 x） |
| `cy` | float | `225.6695918834769` | 相机内参 cy（主点 y） |
| `model_path` | string | `''` | 显式权重路径。默认优先查找 `sam2model/sam2.1_b.pt`，找不到时查找本地 Large 权重 |
| `sam_device` | string | `auto` | 自动选择 CUDA 或 CPU，也可以指定 `cpu` 或 `cuda:0` |
| `sam_confidence` | float | `0.25` | SAM2 推理置信度阈值 |
| `interactive_mode` | bool | `false` | 是否启用交互模式（OpenCV 弹窗） |
| `enable_visualization` | bool | `false` | 是否显示规划结果窗口 |

---

## test_click_publisher

### 功能描述

测试节点，用于发布点击点来触发路径规划。适用于测试 `pathplanner_ros2_node` 的功能。

### 参数说明

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `x` | int | `320` | 点击点 x 坐标（像素） |
| `y` | int | `240` | 点击点 y 坐标（像素） |
| `topic` | string | `/click_point` | 发布的话题名 |

### 使用示例

```bash
# 发布默认点击点 (320, 240)
ros2 run pathplanner test_click_publisher

# 发布指定点击点 (400, 300)
ros2 run pathplanner test_click_publisher --ros-args -p x:=400 -p y:=300
```

---

## 启动方式

### 方式 1: 使用 `ros2 run` 启动主节点

#### 基本启动（使用默认参数）

```bash
ros2 run pathplanner pathplanner_ros2_node
```

#### 带参数启动（非交互模式，推荐用于实际运行）

```bash
ros2 run pathplanner pathplanner_ros2_node \
  --ros-args \
  -p color_topic:=/camera/color/image_raw \
  -p depth_topic:=/camera/depth/image_raw \
  -p scan_mode:=Short \
  -p spacing:=15 \
  -p shrink_factor:=10 \
  -p interactive_mode:=false
```

#### 交互模式启动（推荐用于调试）

```bash
ros2 run pathplanner pathplanner_ros2_node \
  --ros-args \
  -p interactive_mode:=true \
  -p enable_visualization:=true
```

### 方式 2: 使用启动文件

```bash
ros2 launch pathplanner ros2_pathplanner_launch.py interactive_mode:=true
```

### 方式 3: 使用参数文件

创建 `params.yaml` 文件：

```yaml
pathplanner_ros2_node:
  ros__parameters:
    color_topic: "/camera/color/image_raw"
    depth_topic: "/camera/depth/image_raw"
    scan_mode: "Short"
    spacing: 15
    shrink_factor: 10
    interactive_mode: false
    enable_visualization: true
```

使用参数文件运行：

```bash
ros2 run pathplanner pathplanner_ros2_node --ros-args --params-file params.yaml
```

---

## 坐标系说明

### 输入坐标系

| 数据 | 坐标系 | 单位 |
|------|--------|------|
| 点击点 (x, y) | 图像坐标系 | 像素 (px) |
| 深度值 | 相机坐标系 | 毫米 (mm) |

### 输出坐标系

| 话题 | 坐标系 | 位置单位 | 姿态表示 |
|------|--------|----------|----------|
| `/path_planner/path_3d` | `camera_color_frame` | 米 (m) | 欧拉角 (rx, ry, rz)，单位：弧度 |
| `/path_planner/cartesian_path` | `arm2_cartesionbase_link` | 米 (m) | 四元数 (x, y, z, w) |

### 坐标转换流程

```
图像坐标 (u, v) + 深度值
        ↓
相机内参反投影 → 相机坐标系 3D 点 (mm)
        ↓
路径规划算法 → 生成扫描路径点
        ↓
发布到 ROS 话题
```

---

## 调试与测试

### 典型使用流程

#### 场景 1: 话题触发模式（推荐用于实际运行）

```bash
# 终端 1: 启动路径规划节点
ros2 run pathplanner pathplanner_ros2_node

# 终端 2: 发布点击点触发路径规划
ros2 run pathplanner test_click_publisher --ros-args -p x:=320 -p y:=240

# 终端 3: 查看输出的笛卡尔路径
ros2 topic echo /path_planner/cartesian_path
```

#### 场景 2: 交互模式（推荐用于调试）

```bash
# 启动交互模式
ros2 run pathplanner pathplanner_ros2_node --ros-args -p interactive_mode:=true
```

在 OpenCV 窗口用正负点或框修正目标掩码，按 Enter 确认。

### 查看输出

```bash
# 查看 3D 路径 (PointCloud2)
ros2 topic echo /path_planner/path_3d

# 查看笛卡尔路径 (PoseArray)
ros2 topic echo /path_planner/cartesian_path

# 查看话题列表[1776684434.040963316] [pathplanner_ros2_node]: 订阅彩色图: color/image_raw

ros2 topic list

# 查看节点图
rqt_graph
```

### RViz2 可视化

```bash
# 启动 RViz2
rviz2
```

在 RViz2 中添加以下显示：
- **TF**: 显示坐标系关系
- **PoseArray**: 订阅 `/path_planner/cartesian_path`，显示路径点姿态
- **PointCloud2**: 订阅 `/path_planner/path_3d`，显示 3D 路径点

### 常用调试命令

```bash
# 查看节点信息
ros2 node info /pathplanner_ros2_node

# 查看话题信息
ros2 topic info /path_planner/cartesian_path

# 查看 TF 树
ros2 run tf2_tools view_frames

# 实时查看 TF 变换
ros2 run tf2_ros tf2_echo arm2_cartesionbase_link camera_color_frame
```

---

## 注意事项

1. **模型依赖**：把 Base 权重放在 `pathplanner/sam2model/sam2.1_b.pt`（Python 模块目录内），构建时会随包安装。权重文件由 Git 忽略，部署到其他机器时需要随部署分发权重或设置 `model_path`。

2. **相机内参**：启动参数文件使用 Astra S 的标定值。换相机或分辨率时，设置与输入图像坐标匹配的 `fx`、`fy`、`cx`、`cy`。

3. **TF 标定**：换相机安装位置时，更新 TF 树里的手眼标定变换。

4. **深度图格式**: 确保深度图像的单位正确（通常为毫米），且与彩色图像对齐

5. **坐标系方向**: 
   - 图像坐标系: 原点在左上角，x 向右，y 向下
   - 相机坐标系: z 向前，x 向右，y 向下（符合 ROS 相机坐标系约定）

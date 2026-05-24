# 自瞄与导航 TF 统一修复文档

> 修复目标：让自瞄和导航功能**同时运行**，消除 TF 树冲突  
> 修改原则：**自瞄适配导航的帧名体系**，因为 Nav2 严重依赖正确的 TF 帧，改自瞄比改导航简单得多  
> 生成日期：2026-05-21

---

## 一、问题总结

### 根因：两套系统使用完全不同的 TF 帧名和 URDF 模型，TF 树断裂无法对接

| 对比项 | 自瞄模块 | 导航模块 |
|--------|---------|---------|
| URDF 文件 | `rm_gimbal.urdf.xacro` | `pb2025_sentry_robot.sdf.xmacro` |
| 根帧 | `odom` | `map` |
| 里程计帧 | `odom` | `odom` |
| 底盘帧 | `base_link` | `base_footprint` / `body` |
| 云台帧 | `gimbal_link` | `gimbal_yaw` |
| 雷达帧 | `livox_frame` | `front_mid360` |
| 相机帧 | `camera_optical_frame` | `industrial_camera` |

### 6 个核心冲突

1. **帧名不匹配**：自瞄的 `gimbal_link` ≠ 导航的 `gimbal_yaw`，ROS2 TF 认帧名不认物理实体
2. **URDF 中 base_link→gimbal_link 是 fixed joint，同时又被 serial 动态发布** → TF 冲突
3. **URDF 中 odom→base_link 是 fixed joint** → 和 LIO 的动态 `odom→base_footprint` 冲突
4. **两组 robot_state_publisher** 发布不同的静态 TF 到 `/tf_static`
5. **vision_nav.launch.py 中 `use_lio=False`** → serial 和 LIO 争夺底盘 yaw
6. **serial 节点硬编码 `base_link`/`gimbal_link`** → 无法通过参数修改

---

## 二、统一后的 TF 树目标结构

```
map
 └─ odom                    ← small_gicp 发布 (map→odom)
     └─ base_footprint      ← loam_interface 发布 (odom→base_footprint, 来自 Point-LIO)
         └─ gimbal_yaw      ← serial 发布 (base_footprint→gimbal_yaw, pitch+yaw或仅pitch)
             ├─ front_mid360     ← robot_state_publisher 静态 (gimbal_yaw→front_mid360)
             ├─ gimbal_pitch     ← robot_state_publisher 静态 (gimbal_yaw→gimbal_pitch)
             │   └─ camera_link ← robot_state_publisher 静态 (gimbal_pitch→camera_link)
             │       └─ camera_optical_frame ← robot_state_publisher 静态
             └─ gimbal_yaw_fake ← fake_vel_transform 发布 (消除旋转速度)
```

### 帧名映射表（旧→新）

| 旧帧名（自瞄） | 新帧名（统一后） | 发布者 |
|----------------|----------------|--------|
| `odom` | `odom` | 不变，small_gicp/loam_interface |
| `base_link` | `base_footprint` | loam_interface 动态发布 |
| `gimbal_link` | `gimbal_yaw` | serial 动态发布 |
| `livox_frame` | `front_mid360` | robot_state_publisher 静态 |
| `camera_link` | `camera_link` | 不变 |
| `camera_optical_frame` | `camera_optical_frame` | 不变 |
| — | `gimbal_pitch` | robot_state_publisher 静态（新增） |
| — | `gimbal_yaw_fake` | fake_vel_transform 动态（导航用） |

---

## 三、逐项修复

### 修复 1：重写 `rm_gimbal.urdf.xacro`，帧名对齐导航体系

**文件**：`rm_gimbal_description-main/urdf/rm_gimbal.urdf.xacro`

**修改前**（75 行）：
```xml
<?xml version="1.0" encoding="utf-8"?>

<robot name="rm_gimbal"
  xmlns:xacro="http://ros.org/wiki/xacro">

  <!-- 雷达参数 (相对于云台gimbal_link的安装位置) -->
  <xacro:arg name="livox_xyz" default="0.0 -0.16 0.14" />
  <xacro:arg name="livox_rpy" default="3.14159 0 0" />

  <!-- 相机参数 -->
  <xacro:arg name="camera_xyz" default="0.0693 0 0.0763" />
  <xacro:arg name="camera_rpy" default="0 0 0" />

  <!-- ========== 根坐标系：odom ========== -->
  <link name="odom" />

  <!-- ========== base_link（底盘中心）========== -->
  <!-- 注意：虽然底盘跟随云台，但保留base_link用于兼容性 -->
  <!-- FAST_LIO和rm_unified_serial都依赖这个坐标系 -->
  <link name="base_link" />

  <joint name="odom_to_base_link" type="fixed">
    <parent link="odom" />
    <child link="base_link" />
    <origin xyz="0 0 0" rpy="0 0 0" />
  </joint>

  <!-- ========== 云台坐标系 ========== -->
  <!-- gimbal_link的姿态由rm_unified_serial动态发布 (base_link -> gimbal_link) -->
  <link name="gimbal_link" />

  <joint name="base_to_gimbal" type="fixed">
    <parent link="base_link" />
    <child link="gimbal_link" />
    <origin xyz="0 0 0" rpy="0 0 0" />
  </joint>

  <!-- ========== 雷达（包含内置IMU）========== -->
  <link name="livox_frame">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.05 0.05 0.05"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1.0 1" />
      </material>
    </visual>
  </link>

  <joint name="livox_joint" type="fixed">
    <origin xyz="$(arg livox_xyz)" rpy="$(arg livox_rpy)" />
    <parent link="gimbal_link" />
    <child link="livox_frame" />
  </joint>

  <!-- ========== 相机 ========== -->
  <link name="camera_link" />

  <joint name="camera_joint" type="fixed">
    <origin xyz="$(arg camera_xyz)" rpy="$(arg camera_rpy)" />
    <parent link="gimbal_link" />
    <child link="camera_link" />
    <axis xyz="0 0 0" />
  </joint>

  <link name="camera_optical_frame" />

  <joint name="camera_optical_joint" type="fixed">
    <origin xyz="0 0 0" rpy="${-pi/2} 0 ${-pi/2}" />
    <parent link="camera_link" />
    <child link="camera_optical_frame" />
  </joint>

</robot>
```

**修改后**：
```xml
<?xml version="1.0" encoding="utf-8"?>

<robot name="rm_gimbal"
  xmlns:xacro="http://ros.org/wiki/xacro">

  <!-- 雷达参数 (相对于云台gimbal_yaw的安装位置) -->
  <xacro:arg name="livox_xyz" default="0.0 -0.16 0.14" />
  <xacro:arg name="livox_rpy" default="3.14159 0 0" />

  <!-- 相机参数 (相对于gimbal_pitch的安装位置) -->
  <xacro:arg name="camera_xyz" default="0.0693 0 0.0763" />
  <xacro:arg name="camera_rpy" default="0 0 0" />

  <!-- 注意：odom, base_footprint, gimbal_yaw 由动态节点发布，不在 URDF 中定义 -->
  <!-- odom → base_footprint：由 loam_interface 动态发布 -->
  <!-- base_footprint → gimbal_yaw：由 rm_unified_serial 动态发布 -->

  <!-- ========== 云台偏航坐标系 ========== -->
  <!-- gimbal_yaw 的姿态由 rm_unified_serial 动态发布 (base_footprint → gimbal_yaw) -->
  <link name="gimbal_yaw" />

  <!-- ========== 云台俯仰坐标系 ========== -->
  <!-- gimbal_pitch 相对于 gimbal_yaw 的固定偏移（高度差） -->
  <!-- 根据实际机械结构调整 z 值，这里用 0.15m 作为默认值 -->
  <link name="gimbal_pitch" />

  <joint name="gimbal_yaw_to_pitch" type="fixed">
    <parent link="gimbal_yaw" />
    <child link="gimbal_pitch" />
    <origin xyz="0 0 0.15" rpy="0 0 0" />
  </joint>

  <!-- ========== 雷达（包含内置IMU）========== -->
  <!-- 帧名对齐导航体系：front_mid360 -->
  <link name="front_mid360">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.05 0.05 0.05"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 1.0 1" />
      </material>
    </visual>
  </link>

  <joint name="livox_joint" type="fixed">
    <origin xyz="$(arg livox_xyz)" rpy="$(arg livox_rpy)" />
    <parent link="gimbal_yaw" />
    <child link="front_mid360" />
  </joint>

  <!-- ========== 相机 ========== -->
  <!-- 相机安装在 gimbal_pitch 上（俯仰跟随） -->
  <link name="camera_link" />

  <joint name="camera_joint" type="fixed">
    <origin xyz="$(arg camera_xyz)" rpy="$(arg camera_rpy)" />
    <parent link="gimbal_pitch" />
    <child link="camera_link" />
  </joint>

  <link name="camera_optical_frame" />

  <joint name="camera_optical_joint" type="fixed">
    <origin xyz="0 0 0" rpy="${-pi/2} 0 ${-pi/2}" />
    <parent link="camera_link" />
    <child link="camera_optical_frame" />
  </joint>

</robot>
```

**关键变更**：
- 删除 `odom` 和 `base_link` link 及其 fixed joint → 由 LIO/loam_interface 动态发布
- `base_link` → `base_footprint`（不在 URDF 中，由动态节点发布）
- `gimbal_link` → `gimbal_yaw`
- `livox_frame` → `front_mid360`
- 新增 `gimbal_pitch` 帧及 `gimbal_yaw→gimbal_pitch` fixed joint
- 相机的 parent 从 `gimbal_link` 改为 `gimbal_pitch`（相机跟随俯仰）
- 雷达的 parent 从 `gimbal_link` 改为 `gimbal_yaw`

---

### 修复 2：修改 `rm_unified_serial_node.cpp` 的 TF 帧名

**文件**：`rm_unified_serial/src/rm_unified_serial_node.cpp`

#### 2a. 第 259-260 行，TF 发布的 frame_id 和 child_frame_id

**修改前**（第 259-260 行）：
```cpp
          t.header.frame_id = "base_link";
          t.child_frame_id = "gimbal_link";
```

**修改后**：
```cpp
          t.header.frame_id = "base_footprint";
          t.child_frame_id = "gimbal_yaw";
```

#### 2b. 第 41 行，增加 target_frame 和 source_frame 参数声明

**修改前**（第 40-41 行）：
```cpp
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  use_lio_ = this->declare_parameter("use_lio", false);
```

**修改后**：
```cpp
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  use_lio_ = this->declare_parameter("use_lio", false);
  target_frame_ = this->declare_parameter<std::string>("target_frame", "gimbal_yaw");
  source_frame_ = this->declare_parameter<std::string>("source_frame", "camera_optical_frame");
```

**注意**：如果头文件中没有 `target_frame_` 和 `source_frame_` 成员变量，需要在 `rm_unified_serial_node.hpp` 中添加：
```cpp
  std::string target_frame_;
  std::string source_frame_;
```

---

### 修复 3：修改 `vision_nav.launch.py`

**文件**：`rm_bringup/launch/vision_nav.launch.py`

#### 3a. 第 136-146 行，serial 节点参数

**修改前**（第 136-146 行）：
```python
        parameters=[{
            'timestamp_offset': 0.006,
            'device_name': '/dev/ttyACM0',
            'baud_rate': 115200,
            'flow_control': 'none',
            'parity': 'none',
            'stop_bits': '1',
            'use_lio': False,
            'target_frame': 'vision_gimbal_link',
            'source_frame': 'vision_camera_optical_frame',
        }],
```

**修改后**：
```python
        parameters=[{
            'timestamp_offset': 0.006,
            'device_name': '/dev/ttyACM0',
            'baud_rate': 921600,
            'flow_control': 'none',
            'parity': 'none',
            'stop_bits': '1',
            'use_lio': True,
            'target_frame': 'gimbal_yaw',
            'source_frame': 'camera_optical_frame',
        }],
```

**变更说明**：
- `baud_rate`: 115200 → 921600（P0修复，消除带宽瓶颈）
- `use_lio`: False → True（导航模式下，底盘 yaw 由 LIO 提供）
- `target_frame`: `vision_gimbal_link` → `gimbal_yaw`
- `source_frame`: `vision_camera_optical_frame` → `camera_optical_frame`

#### 3b. 第 125-126 行，导航启动参数

**修改前**（第 121-127 行）：
```python
    nav_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_localization_launch_path),
        launch_arguments={
            'slam': slam,
            'use_robot_state_pub': use_robot_state_pub,
            'world': world,
            'use_serial': 'False',
        }.items()
    )
```

**修改后**：
```python
    nav_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_localization_launch_path),
        launch_arguments={
            'slam': slam,
            'use_robot_state_pub': 'False',
            'world': world,
            'use_serial': 'False',
        }.items()
    )
```

**变更说明**：
- `use_robot_state_pub` 硬编码为 `'False'`：不再由导航启动 robot_state_publisher，而是由 vision 端的 `common.py` 统一启动（加载修改后的 `rm_gimbal.urdf.xacro`）
- `use_serial` 保持 `'False'`：serial 节点由 vision 端启动（带正确参数），导航端不重复启动

---

### 修复 4：修改 `node_params.yaml` 帧名参数

**文件**：`rm_bringup/config/node_params.yaml`

#### 4a. 第 32 行，aim_tracker 的 target_frame

**修改前**：
```yaml
/aim_tracker:
  ros__parameters:
    target_frame: vision_odom
```

**修改后**：
```yaml
/aim_tracker:
  ros__parameters:
    target_frame: odom
```

**说明**：`vision_odom` 不存在于任何 TF 树中，改为标准的 `odom` 帧名。aim_tracker 会把检测结果从 `camera_optical_frame` 变换到 `odom` 坐标系下做 EKF 跟踪。

#### 4b. 第 124-126 行，ballistic_solver 的帧名

**修改前**：
```yaml
    use_tf_transform: false
    target_frame: vision_gimbal_link
    source_frame: vision_camera_optical_frame
```

**修改后**：
```yaml
    use_tf_transform: true
    target_frame: gimbal_yaw
    source_frame: camera_optical_frame
```

**说明**：
- `use_tf_transform`: false → true（启用 TF 变换，补偿相机-云台偏角）
- `target_frame` 和 `source_frame` 对齐导航帧名

#### 4c. 同步 P0 修复（波特率 + R 噪声）

顺便把 P0 修复的参数也改了：

**第 11 行**，波特率：
```yaml
# 修改前
    baud_rate: 115200
# 修改后
    baud_rate: 921600
```

**第 42-43 行**，EKF 测量噪声：
```yaml
# 修改前
      r_xyz_factor: 6e-4
      r_yaw: 8e-3
# 修改后
      r_xyz_factor: 2e-3
      r_yaw: 2e-2
```

---

### 修复 5：修改 `nav_localization.launch.py` 的 serial 参数

**文件**：`rm_bringup/launch/nav_localization.launch.py`

#### 第 71-79 行

**修改前**：
```python
                parameters=[{
                    'timestamp_offset': 0.006,
                    'device_name': '/dev/ttyACM0',
                    'baud_rate': 115200,
                    'flow_control': 'none',
                    'parity': 'none',
                    'stop_bits': '1',
                    'use_lio': True
                }],
```

**修改后**：
```python
                parameters=[{
                    'timestamp_offset': 0.006,
                    'device_name': '/dev/ttyACM0',
                    'baud_rate': 921600,
                    'flow_control': 'none',
                    'parity': 'none',
                    'stop_bits': '1',
                    'use_lio': True,
                    'target_frame': 'gimbal_yaw',
                    'source_frame': 'camera_optical_frame',
                }],
```

---

### 修复 6：修改 `ballistic_solver_node.cpp` 硬编码帧名

**文件**：`ballistic_solver/src/ballistic_solver_node.cpp`

#### 6a. 第 322-323 行，TF 发布的帧名

**修改前**（第 322-323 行）：
```cpp
  t.header.frame_id = "base_link";
  t.child_frame_id = "gimbal_link";
```

**修改后**：
```cpp
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "gimbal_yaw";
```

#### 6b. 第 455 行，aiming_point 的帧名

**修改前**（第 455 行）：
```cpp
  aiming_point.header.frame_id = "gimbal_link";
```

**修改后**：
```cpp
  aiming_point.header.frame_id = "gimbal_yaw";
```

#### 6c. 第 70-71 行，默认帧名参数

**修改前**（第 70-71 行）：
```cpp
  params_.target_frame = declare_parameter<std::string>("target_frame", "gimbal_link");
  params_.source_frame = declare_parameter<std::string>("source_frame", "camera_optical_frame");
```

**修改后**：
```cpp
  params_.target_frame = declare_parameter<std::string>("target_frame", "gimbal_yaw");
  params_.source_frame = declare_parameter<std::string>("source_frame", "camera_optical_frame");
```

---

### 修复 7：修改 `fake_vel_transform` 帧名（如果需要保持一致）

**文件**：`pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml`

`fake_vel_transform` 的帧名已经使用 `gimbal_yaw` 和 `gimbal_yaw_fake`，**无需修改**。确认一下：

```yaml
fake_vel_transform:
  ros__parameters:
    robot_base_frame: "gimbal_yaw"          # ✓ 已正确
    fake_robot_base_frame: "gimbal_yaw_fake" # ✓ 已正确
```

Nav2 各组件的 `robot_base_frame: gimbal_yaw_fake` 也**无需修改**（这是给 Nav2 用的消除旋转帧，不影响自瞄）。

---

## 四、修改文件清单汇总

| # | 文件 | 修改内容 | 风险等级 |
|---|------|---------|---------|
| 1 | `rm_gimbal_description-main/urdf/rm_gimbal.urdf.xacro` | 重写，帧名对齐，删除 odom/base_link fixed joint | 中 |
| 2 | `rm_unified_serial/src/rm_unified_serial_node.cpp` | TF 帧名 base_link→base_footprint, gimbal_link→gimbal_yaw | 低 |
| 3 | `rm_unified_serial/include/rm_unified_serial/rm_unified_serial_node.hpp` | 添加 target_frame_/source_frame_ 成员变量 | 低 |
| 4 | `rm_bringup/launch/vision_nav.launch.py` | use_lio→True, 波特率→921600, 帧名更新, use_robot_state_pub→False | 低 |
| 5 | `rm_bringup/config/node_params.yaml` | target_frame, use_tf_transform, 波特率, R噪声 | 低 |
| 6 | `rm_bringup/launch/nav_localization.launch.py` | 波特率→921600, 添加帧名参数 | 低 |
| 7 | `ballistic_solver/src/ballistic_solver_node.cpp` | 硬编码帧名 base_link→base_footprint, gimbal_link→gimbal_yaw | 低 |
| 8 | `rm_autoaim/aim_tracker/src/tracker_node.cpp` | P0修复：F矩阵阻尼, dt上限（见P0修复文档） | 低 |

---

## 五、gimbal_yaw→gimbal_pitch 高度值说明

新 URDF 中 `gimbal_yaw→gimbal_pitch` 的 `origin xyz="0 0 0.15"` 需要根据**实际机械结构**调整。

这个值表示云台偏航轴到俯仰轴的垂直距离。如果不确定，可以：
1. 用尺子量云台偏航轴中心到俯仰轴中心的 z 方向距离
2. 或者先设为 0，通过 RViz 观察相机点云和实际环境的对齐情况微调

---

## 六、验证清单

### 步骤 1：编译
```bash
cd ~/ros2_ws
colcon build --packages-select rm_gimbal_description rm_unified_serial ballistic_solver aim_tracker rm_vision_bringup
source install/setup.bash
```

### 步骤 2：检查 TF 树
```bash
# 启动 vision_nav.launch.py 后
ros2 run tf2_tools view_frames
# 检查生成的 frames.pdf，确认：
# - map→odom 存在（small_gicp 发布）
# - odom→base_footprint 存在（loam_interface 发布）
# - base_footprint→gimbal_yaw 存在（serial 发布）
# - gimbal_yaw→front_mid360 存在（robot_state_publisher 静态）
# - gimbal_yaw→gimbal_pitch 存在（robot_state_publisher 静态）
# - gimbal_pitch→camera_link→camera_optical_frame 存在（robot_state_publisher 静态）
# - 不存在 base_link 或 gimbal_link（旧帧名已移除）
```

### 步骤 3：验证 TF 查询
```bash
ros2 run tf2_ros tf2_echo odom camera_optical_frame
# 应该能查到完整的变换链，不报错
```

### 步骤 4：单独测试自瞄
```bash
ros2 launch rm_vision_bringup vision_only.launch.py
# 确认自瞄正常工作（检测、跟踪、弹道解算）
```

### 步骤 5：联合测试
```bash
ros2 launch rm_vision_bringup vision_nav.launch.py world:=RMUL2026
# 确认：
# - 自瞄正常（检测→跟踪→弹道→串口）
# - 导航正常（SLAM/定位→路径规划→运动控制）
# - TF 无冲突报错
# - serial 节点正常接收/发送
```

### 步骤 6：动态目标测试
```bash
# 用动态目标测试自瞄锁定能力
# 确认 EKF 跟踪不再飘移
# 确认弹道解算命中远距目标
```

---

## 七、注意事项

1. **STM32 波特率必须同步改**：P0 修复的波特率 115200→921600，下位机也要同步修改
2. **gimbal_pitch 高度值**：URDF 中的 `0.15` 是默认值，需要根据实际机械结构调整
3. **不要同时运行两个 robot_state_publisher**：修改后只保留一个（由 `common.py` 启动），导航端的 `use_robot_state_pub` 设为 False
4. **相机安装位置**：如果相机实际安装在 gimbal_yaw 上而不是 gimbal_pitch 上，需要把 camera joint 的 parent 改回 gimbal_yaw
5. **Point-LIO 的 tf_send_en 保持 False**：TF 由 loam_interface 转发，不要改 Point-LIO 的这个参数
6. **serial 节点在 use_lio=True 时只发布 pitch**：yaw 由 LIO 的里程计提供（通过 loam_interface 发布 odom→base_footprint），serial 只补充 pitch 旋转

---

## 八、如果只跑自瞄不跑导航

如果暂时不需要导航，只跑 `vision_only.launch.py`，需要额外处理：

因为没有 loam_interface 发布 `odom→base_footprint`，需要在 `vision_only.launch.py` 中：
1. 让 serial 节点 `use_lio=False`（同时发布 yaw+pitch）
2. serial 发布 `base_footprint→gimbal_yaw` 而不是 `base_link→gimbal_link`
3. 添加一个静态 TF 发布 `odom→base_footprint`（identity 变换）

```python
# 在 vision_only.launch.py 中添加
from launch.actions import ExecuteProcess

static_tf = ExecuteProcess(
    cmd=['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
         '0', '0', '0', '0', '0', '0', 'odom', 'base_footprint'],
    output='screen'
)
```

或者修改 serial 节点，在 `use_lio=False` 时同时发布 `odom→base_footprint`（identity）和 `base_footprint→gimbal_yaw`（yaw+pitch）。

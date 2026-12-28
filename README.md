# Odin_ROS_Driver 使用说明

本仓库为XDU IRobot战队适配哨兵机器人导航使用的版本，非官方原版驱动。主要对官方Odin驱动进行去ROS1处理，保留ROS2 Humble版本。

本次将IMU和雷达坐标系改为 `odin1_imu` 和 `odin1_lidar`，话题名不变。TF主链为 `odom -> odin1_imu -> odin1_lidar -> camera_0`，其中后两段为静态TF，第一段随里程计发布。重定位成功后再发布 `map -> odom`。同时修正了IMU姿态标记、图像坐标系和部分配置开关，RViz仍默认开启。

Odin 传感器模块的 ROS2 驱动套件（Manifold Tech Ltd.）

Odin1 维基： https://manifoldtechltd.github.io/wiki/Odin1/Cover.html

## Odin_ROS_Driver

兼容性：

● ROS 2（LTS：推荐 Humble）

## 重要声明

本驱动包为点云 SLAM 等应用提供核心能力，并面向特定使用场景。该软件仅供具备二次开发能力的技术人员使用。最终用户需要根据自身场景进行针对性的优化与定制开发，以满足实际部署环境中的运行需求。

## 1. 版本

当前版本：v0.14.6（IRobot ROS 2 分支，选择性同步[官方 v0.14.3 至 v0.14.6 的改动](https://github.com/manifoldsdk/odin_ros_driver/compare/a592cf2cc...978bae984)）。

本次更新包含 SDK、USB 重连、标定校验、自动曝光上限和录包配置。未引入 MAVROS、在线切换 SLAM 模式或切图服务。双雷达接入见 [MID-360 联调](#mid360)。

所需设备固件版本：v0.14.0

## 2. 环境准备

### 2.1 操作系统要求

● Ubuntu 22.04（ROS2 Humble）；

● Ubuntu 18.04：当前不支持；

● Ubuntu 24.04：非官方支持，可能需要额外修改。

### 2.2 依赖项

● OpenCV >= 4.2.0（推荐 4.5.5/4.8.0；请确保系统中只安装并使用一套 OpenCV）

● yaml-cpp

● thread

● OpenSSL

● Eigen3

### 2.3 依赖安装

#### 2.3.1 基础工具
```shell
sudo apt update
sudo apt-get install build-essential cmake git libgtk2.0-dev pkg-config libavcodec-dev libavformat-dev libswscale-dev
```

#### 2.3.2 yaml-cpp
```shell
sudo apt update
sudo apt install -y libyaml-cpp-dev
```

#### 2.3.3 libusb
```shell
sudo apt update
sudo apt install -y libusb-1.0-0-dev
```

#### 2.3.4 OpenCV
```shell
sudo apt update
sudo apt-get install libopencv-dev
```

#### 2.3.5 ROS 安装

ROS2 Humble 的安装请参考：
[ROS Humble 安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

## 3. 编译与运行

### 3.1 配置 Udev 规则
```shell
sudo vim /etc/udev/rules.d/99-odin-usb.rules
```
在 99-odin-usb.rules 中加入如下内容：
```shell
SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0019", MODE="0666", GROUP="plugdev"
```
重新加载规则并重新插入设备：
```shell
sudo udevadm control --reload
sudo udevadm trigger
```

### 3.2 获取源码
```shell
git clone https://github.com/zhnnky329/IRobot_odin_ros_driver.git ros2_ws/src/odin_ros_driver
```
注意：
请将源码克隆到“[ros2_workspace]/src/”目录下，否则可能出现编译错误。

### 3.3 编译

#### ROS2（以 Humble 为例）

```shell
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select odin_ros_driver
colcon test --packages-select odin_ros_driver
colcon test-result --verbose
```

### 3.4 运行

#### ROS2（以 Humble 为例）

```shell
source [ros2_workspace]/install/setup.bash
ros2 launch odin_ros_driver [launch file]
```
● odin_ros_driver：包名；

● launch file：launch 文件名；

● ros2_workspace：用户的 ROS2 工作区路径；

ROS2 示例启动命令：
```shell
ros2 launch odin_ros_driver odin1_ros2.launch.py
```

用 `config_file` 指定整份控制文件，`rviz:=false` 可关闭 RViz。未指定配置时，主驱动、深度和重投影节点优先读取编译时源码目录的配置，源码不可用时读取安装目录。图像叠加节点默认从安装目录加载参数。使用 `--symlink-install` 或显式指定文件可让各节点使用同一份配置。

```shell
ros2 launch odin_ros_driver odin1_ros2.launch.py config_file:=/absolute/path/control_command.yaml rviz:=false
```

设备断开后驱动等待重连。读取固件版本失败或标定无效时，驱动会重试初始化。标定先下载到临时目录，校验相机参数和 `Tcl_0` 后再替换运行目录中的 `calib.yaml`。若固件低于驱动代码的版本门槛，驱动会报错退出。退出时若正在保存地图，会等待 SDK 任务结束。

### 3.5 工作模式

工作模式可通过 config/control_command.yaml 中的 `custom_map_mode` 参数配置。

#### 里程计模式（Odometry）

设置 `custom_map_mode = 0` 启用里程计模式。在该模式下，map 坐标系与 odom 坐标系保持同一位姿。

如果发现 odom 数据发生漂移，可在驱动源码目录执行脚本命令 "./set_param.sh algo_reset 1" 动态重置算法。

#### SLAM 模式

设置 `custom_map_mode = 1` 启用 SLAM 模式。该模式在里程计模式基础上增加**回环检测**与**地图保存**能力，从而提供完整 SLAM 系统。

启动驱动后，odin1 会自动建图并缓存地图数据。场景采集完成后，用户需要在驱动源码目录执行 `./set_param.sh save_map 1`，将程序启动以来收集到的地图数据保存到文件。地图保存路径由 config/control_command.yaml 中的 `mapping_result_dest_dir` 与 `mapping_result_file_name` 参数决定；若未指定，将使用默认路径与默认文件名。

首次保存后，你可以再次执行该命令来保存新的地图；每次保存都会生成一个新地图文件。（两次保存之间建议至少间隔 5 秒）

地图原点对应程序启动时 odom 坐标系的原点。

##### 重定位模式（Relocalization）

要启用重定位，将 `custom_map_mode = 2`，并在 config/control_command.yaml 中通过 `relocalization_map_abs_path` 指定预先构建好的地图文件绝对路径。

启动后，odin1 将基于当前视角与指定地图进行重定位。为获得更高成功率，建议在 SLAM 轨迹的原始位置与姿态附近启动：距离 1 米以内、角度 ±10° 以内。

重定位性能高度依赖环境。在特征明显的场景中，即使超过 1m/10° 范围也可能匹配成功；而在其他场景可能需要更严格条件。建议在目标环境中实际测试，以确定可用容差。

如果初次重定位失败，系统会暂时进入回退 SLAM 模式（该状态下不可保存地图）。此期间你可以自由移动 odin1，系统会在后台持续尝试重定位。匹配成功后，会发布 map 与 odom 之间的 TF。（小提示：初始化后轻轻摇晃/移动设备有时有助于提高重定位成功率。）

以下话题发布在 odom 坐标系下：`/odin1/cloud_slam`、`/odin1/odometry`、`/odin1/odometry_highfreq` 和 `/odin1/path`。如需在 map 坐标系下使用，请应用 map->odom 的 TF。

## 4. 文件结构与数据格式
### 4.1 文件结构
```shell
Odin_ROS_Driver/                // ROS2 驱动包
    3rdparty/                   // 第三方库
    src/
        host_sdk_sample.cpp     // 示例源码
        yaml_parser.cpp         // 读取 yaml 参数的源码
        rawCloudRender.cpp      // 点云渲染相关源码
        depth_image_ros2_node.cpp // depth_image_ros2_node
        pcd2depth_ros2.cpp      // pcd2depth_ros2 的源码
        pointcloud_depth_converter.cpp // pointcloud_depth_converter 的源码
        cloud_reprojection_ros.cpp // 云重投影节点源码
        cloud_reprojector.cpp   // 云重投影核心逻辑
    lib/
        liblydHostApi_amd.a     // AMD 平台静态库
        liblydHostApi_arm.a     // ARM 平台静态库
    include/
        host_sdk_sample.h       // 示例头文件
        lidar_api_type.h        // API 数据结构定义
        lidar_api.h             // API 函数声明
        yaml_parser.h           // 读取参数头文件
        rawCloudRender.h        // 点云渲染相关 API
        data_logger.h           // 保存数据的日志相关
        depth_image_ros2_node.hpp // depth_image_ros2_node
        pointcloud_depth_converter.hpp // pointcloud_depth_converter
        cloud_reprojection_ros_node.hpp // cloud_reprojection_ros_node
        cloud_reprojector.hpp   // 云重投影核心类
    config/
        control_command.yaml    // 驱动控制参数
        calib.yaml              // 设备标定参数（每台设备不同，设备连接驱动时会从设备读取）
    launch/
        odin1_ros2.launch.py    // ROS2 launch 文件
    script/
        build_ros2.sh           // ROS2 安装/编译脚本
    recorddata/                 // 录制的数据，可导入 MindCloud(TM) 后处理
    log/                        // 日志目录
        Driver_{timestamp}/     // 每次启动驱动生成一份日志目录
            Conn_{timestamp}/   // 每次设备连接生成一份连接日志
                dev_status.csv  // 设备状态日志
    README.md                   // 使用说明
    CMakeLists.txt              // CMake 构建文件
    License                     // 许可证文件
```

### 4.2 Launch 文件
| Launch 文件名         | 说明 |
|-----------------------|------|
| odin1_ros2.launch.py  | ROS2 示例启动文件（Odin1 基础操作 Demo） |

### 4.3 ROS 话题
Odin ROS 驱动的内部参数定义在 config/control_command.yaml。下面是常用参数/话题说明：

| Topic                           | control_command.yaml | 详细说明 |
|--------------------------------|----------------------|----------|
| odin1/imu                      | sendimu              | 原始角速度和线加速度，无姿态估计（`orientation_covariance[0] = -1`） |
| odin1/image                    | sendrgb              | RGB 相机图像（bgr8，坐标系为 `camera_0`） |
| odin1/image/undistorted        | sendrgbundistort     | 去畸变 RGB 图像（需开启 `sendrgb`） |
| odin1/image/compressed         | sendrgbcompressed    | 可单独开启。MJPEG 直接转发，NV12 在主机编码为 JPEG |
| odin1/cloud_raw                | senddtof             | 原始点云（Raw_Cloud） |
| odin1/cloud_render             | sendcloudrender      | 渲染点云（由 raw 点云 + rgb 图像 + 设备 calib.yaml 计算得到） |
| odin1/cloud_slam               | sendcloudslam        | SLAM 点云 |
| odin1/odometry                 | sendodom             | 里程计（Odom） |
| odin1/odometry_highfreq        | sendodom             | 高频里程计 |
| odin1/path                     | showpath             | 里程计轨迹（Path） |
| tf                             | send_odom_baselink_tf | 发布 `odom -> odin1_imu`（需开启 `sendodom`），重定位成功后的 `map -> odom` 独立发布 |
| tf_static                      | send_static_tf       | 固定外参 `odin1_imu -> odin1_lidar -> camera_0`，设备就绪后发布，重连时更新 |
| odin1/wiwc                     | —                    | 保留 SDK 外参调试数据，TF 和重投影不依赖该话题 |
| odin1/overlay_image            | sendoverlay          | 启动图像叠加节点，默认输入为重投影图和去畸变图 |
| odin1/depth_img_competetion    | senddepth            | 稠密深度图（Demo，计算资源消耗高；需开启 `senddtof` 和 `sendrgb`。请直接订阅该话题而非 echo；其值本身已是深度数据，无需再次转换） |
| odin1/depth_img_competetion_cloud | senddepth         | 稠密深度点云（Demo，计算资源消耗高） |
| odin1/reprojected_image        | sendreprojection     | 重投影图像（使用里程计将 cloud_slam 投影到相机图像上，主机侧处理） |

### 4.4 数据格式

1. 原始点云（cloud_raw）包含如下字段：
```
float32 x             // X 轴，单位：米
float32 y             // Y 轴，单位：米
float32 z             // Z 轴，单位：米
uint8  intensity      // 反射强度，范围 0–255
uint16 confidence     // 点置信度：典型场景下取值范围 0 到约 1300；值越大越可靠。推荐过滤阈值 30–35，需按场景调整。
float32 offset_time   // 相对基准时间戳的偏移量，单位：秒
```

若要在 PCL 中使用该自定义格式，请先定义点类型：
```cpp
/*** LS ***/
namespace ls_ros {
    struct EIGEN_ALIGN16 Point {
        float x;
        float y;
        float z;
        uint8_t intensity;
        uint16_t confidence;
        float offset_time;
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
}  // namespace ls_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(ls_ros::Point,
      (float, x, x)
      (float, y, y)
      (float, z, z)
      (uint8_t, intensity, intensity)
      (uint16_t, confidence, confidence)
      (float, offset_time, offset_time)
)
```
随后可将 ROS 的 sensor_msgs::PointCloud2 转成 PCL 点云：
```
pcl::PointCloud<ls_ros::Point> ls_cloud;
pcl::fromROSMsg(*msg, ls_cloud);
```

2. SLAM 点云（cloud_slam）与直接渲染点云（cloud_render）包含如下字段：
```
float32 x             // X 轴，单位：米
float32 y             // Y 轴，单位：米
float32 z             // Z 轴，单位：米
float32 rgb           // RGB 值
```

### 4.5 其他功能参数说明

| control_command.yaml                         | 详细说明 |
|---------------------------------------------|----------|
| streamctrl                                    | 设为 0 时主驱动直接退出，不打开设备。 |
| use_host_ros_time                             | 0 使用设备时间（默认）。1 使用节点处理数据时的 ROS 时间。2 用设备时间减去平滑后的时钟偏移，映射到主机时间轴。 |
| strict_usb3.0_check                           | 严格 USB3.0 检查：关闭时，即使连接不满足 USB3.0 也允许连接（仍强烈建议使用 USB3.0）。 |
| recorddata                                    | 以专有格式录制数据（可导入 MindCloud(TM) 后处理）。注意：会占用大量存储空间，测试数据显示 10 分钟约 9.5G。录制文件（IMU / 图像 / 点云 / Pose / Rotate）中每帧的时间戳与 `use_host_ros_time` 采用相同对齐策略：模式 1 取主机系统时间，模式 2 应用设备与主机间的平滑偏移。 |
| devstatuslog                                  | 设备状态记录：保存设备状态（SoC 温度、CPU 使用率、内存、dtof 传感器温度等）以及数据收发速率到 log 目录下的 dev_status.csv。启用后按连接记录。 |
| showcamerapose                                | 显示相机位姿与视场。 |
| custom_map_mode                               | 工作模式：0 - 里程计模式（map 与 odom 同位姿）；1 - 建图模式（含回环），支持保存地图；2 - 重定位模式，需要指定地图绝对路径；重定位成功后将输出 map 与 odom 的 TF 关系。 |
| custom_init_pos                               | 初始化位姿（当前未使用）。 |
| relocalization_map_abs_path                   | 地图文件绝对路径：用于重定位模式。 |
| mapping_result_dest_dir and mapping_result_file_name | 建图模式保存地图的路径与文件名：未指定时使用默认值。 |

### 4.6 通过 ROS Service 在线调节 AE/AWB

驱动启动后会注册 5 个相机 ROS Service，允许在不重启 driver 的前提下，从另一个终端动态调节相机的自动曝光（AE）和自动白平衡（AWB）。底层 SDK 调用与驱动主控制路径共享同一把互斥锁，因此可以与正常数据流并发调用。

**Service 一览**

| Service 名称 | 类型 | 用途 |
|---|---|---|
| `/odin1/get_ae`  | `odin_ros_driver/srv/GetAe`  | 查询当前 AE 状态 |
| `/odin1/get_awb` | `odin_ros_driver/srv/GetAwb` | 查询当前 AWB 状态 |
| `/odin1/set_ae`  | `odin_ros_driver/srv/SetAe`  | 设置 AE 模式和手动曝光/增益 |
| `/odin1/set_ae_max_exposure` | `odin_ros_driver/srv/SetAeMaxExposure` | 设置自动曝光上限（毫秒） |
| `/odin1/set_awb` | `odin_ros_driver/srv/SetAwb` | 设置 AWB 模式和手动 R/B 增益 |

#### 4.6.1 请求字段、范围与物理含义

**`SetAe.Request`**

| 字段 | 范围 | 含义 |
|---|---|---|
| `mode` | `0`（AUTO）或 `1`（MANUAL） | `0` = 设备自动调 AE，下方参数被忽略<br>`1` = 设备锁 AE 并应用提供的值 |
| `exposure_time` | `0.0001` ~ `0.033` s（仅手动模式） | 每帧传感器曝光时间。越长越亮但运动模糊增大 |
| `gain` | `1.0` ~ `64.0`（仅手动模式） | 模拟增益。越大越亮但信噪比越差 |

**`SetAeMaxExposure.Request`**

`max_exposure_ms` 单位为毫秒，最小 5 ms，仅影响自动曝光。缩短曝光可以减轻运动模糊，也会使暗处画面变暗。配置文件的 `ae_max_exposure_time` 在每次连接后生效，默认 `0.0` 跳过下发。运行时服务不会修改 YAML。

**`SetAwb.Request`**

| 字段 | 范围 | 含义 |
|---|---|---|
| `mode`  | `0`（AUTO）或 `1`（MANUAL） | `0` = 设备自动 AWB<br>`1` = 设备锁定 AWB 并应用所给增益 |
| `rgain` | `0.1` ~ `4.0`（仅手动模式） | R 通道增益，相对 bgain 越大，画面越偏暖 |
| `bgain` | `0.1` ~ `4.0`（仅手动模式） | B 通道增益，相对 rgain 越大，画面越偏冷 |

> Gr / Gb 通道被设备固定为 1.0，不可调节。

#### 4.6.2 响应字段

5 个相机 Service 都返回 `success` (bool) 与 `rc` (int32)。Get 类还会返回查询到的状态字段。

**`GetAe.Response`**

| 字段 | 典型范围 | 含义 |
|---|---|---|
| `exposure_time` | `0.0001`~`0.033` s | 当前曝光时间 |
| `gain` | `1.0`~`64.0` | 当前模拟增益 |
| `iso` | `100`~`6400` | 等效 ISO |
| `brightness` | `0`~`255` | 平均帧亮度 |
| `is_converged` | `0` or `1` | `1` = AE 已收敛 |
| `env_lv` | `0`~`15` | 环境光强度指数，越大越亮 |
| `fps` | `~10` / `~14.5` / `~29` | 当前帧率 |

**`GetAwb.Response`**

| 字段 | 典型范围 | 含义 |
|---|---|---|
| `rgain` / `bgain` | `0.1`~`4.0` | R / B 通道增益 |
| `grgain` / `gbgain` | `1.0`（固定） | Gr / Gb 增益，设备固定 |
| `cct` | `2500`~`8000` K | 相关色温 |
| `ccri` | `-50`~`50` | 色温偏离指数，0 表示在普朗克轨迹上 |
| `is_converged` | `0` or `1` | `1` = AWB 已收敛 |

#### 4.6.3 `rc` 返回码

| `rc` | 含义 |
|---|---|
| `0` | 成功 |
| `400` | 设备载荷过短 |
| `401` | 设备不支持该 opcode |
| `402` | 参数长度错误 |
| `403` | **参数越界** — 手动值超出上表范围时最常见 |
| `404` | 设备端 socket 错误 |
| `405` | 设备端 `ae_control` 无应答（确认 lydapp 已运行） |
| `255` (`0xFF`) | ae_control 报未知 opcode |
| `-1` | SDK 未初始化 |
| `-2` ~ `-5` | USB 传输异常、超时、应答畸形。后台地图传输占用设备时也会返回 `-2` |
| `-100` | **driver 还未打开设备，请等设备连接成功** |

#### 4.6.4 调用示例

ROS2（Humble）—— 在一个终端启动 driver，在另一个终端：

```bash
source install/setup.bash

# 查询当前状态
ros2 service call /odin1/get_ae  odin_ros_driver/srv/GetAe
ros2 service call /odin1/get_awb odin_ros_driver/srv/GetAwb

# 设置 AE 为自动
ros2 service call /odin1/set_ae odin_ros_driver/srv/SetAe "{mode: 0}"

# 将自动曝光上限设为 10 毫秒
ros2 service call /odin1/set_ae_max_exposure odin_ros_driver/srv/SetAeMaxExposure "{max_exposure_ms: 10.0}"

# 设置 AE 为手动，10 毫秒曝光，增益 4.0
ros2 service call /odin1/set_ae odin_ros_driver/srv/SetAe \
  "{mode: 1, exposure_time: 0.010, gain: 4.0}"

# 设置 AWB 为手动，rgain=1.5、bgain=2.0
ros2 service call /odin1/set_awb odin_ros_driver/srv/SetAwb \
  "{mode: 1, rgain: 1.5, bgain: 2.0}"

# 一键回自动
ros2 service call /odin1/set_ae  odin_ros_driver/srv/SetAe  "{mode: 0}"
ros2 service call /odin1/set_awb odin_ros_driver/srv/SetAwb "{mode: 0}"

# 查看 srv 完整定义
ros2 interface show odin_ros_driver/srv/SetAe
```

#### 4.6.5 不同场景推荐起步参数

**AE（`exposure_time`、`gain`）**

| 场景 | `exposure_time` | `gain` |
|---|---|---|
| 明亮室外 | `0.001` ~ `0.005` s | `1.0` ~ `2.0` |
| 普通室内 | `0.008` ~ `0.015` s | `2.0` ~ `8.0` |
| 暗光环境 | `0.020` ~ `0.030` s | `8.0` ~ `32.0` |
| 极暗 | `0.033` s | `32.0` ~ `64.0` |

**AWB（`rgain`、`bgain`）**

| 目标色调 | `rgain` | `bgain` |
|---|---|---|
| 暖（钨丝灯、夕阳） | `2.0` ~ `2.5` | `1.0` ~ `1.2` |
| 中性（D65 日光） | `1.5` ~ `1.7` | `1.8` ~ `2.0` |
| 冷（阴天、荧光） | `1.2` ~ `1.4` | `2.2` ~ `2.6` |
| 极冷 | `1.0` | `3.0` ~ `4.0` |

#### 4.6.6 注意事项

- Service 最长阻塞约 10 秒等设备应答；正常几十毫秒返回。
- 手动模式**不会**跨重启保留；每次重连默认回到 AUTO。
- 返回 `rc = -100` 表示 driver 还没打开设备，等到 driver 日志显示 `device connected` 再调用。
- 最大可用 `exposure_time` 受帧周期 `1/fps` 限制。在 `dtof_fps = 290`（29 Hz、周期 ~34 ms）下，上限 0.033 s 已经贴到帧边界。

### 4.7 运行时设备控制

除上述 AE/AWB 服务外，驱动还提供 `/odin1/get_device_logs`、`/odin1/save_map` 和 `/odin1/reset_algo`。完整请求字段、返回码和 `set_param.sh` 用法见 [运行时服务说明](docs/runtime_service_operations.md)。

## 5. 常见问题（FAQ）
### 5.1 重新启动 host SDK 触发 Segmentation fault
**报错信息**  
No device connected after 60 seconds

**解决方法**  
1. 重新给 Odin 模块上电（断电后再上电）

2. 重新初始化 Odin SDK（设备重启后再次执行 SDK）

### 5.2 编译时报库绑定失败

**报错信息**  
ld: cannot find -llydHostApi or symbol lookup errors

**处理方法**

1. 清理历史构建产物

```shell
rm -rf build/ install/ log/
```
2. 重新运行安装/编译脚本

### 5.3 Docker GUI 透传失败

**报错信息**  
Unable to open X display or No protocol specified

**处理方法**
```shell
xhost + # 该命令用于启用 Docker 容器的图形界面透传
```

### 5.4 ROS 驱动提示 get version failed 并退出

**报错信息**
```shell
<ERROR><api.cpp:lidar_get_version:672>: get device version fail.
get version failed.
```

**处理方法**

设备固件版本过低，请升级到最新版本。

### 5.5 RViz 长时间无响应

**现象/报错信息**
Rviz does not respond, and after a while the terminal prints Device disconnected, waiting for reconnection...

**处理方法**

请重新给 Odin 模块上电。

### 5.6 设备无响应

**报错信息**
Missed ok response from device,probably wrong interaction procedure.

**处理方法**

请参考 5.1 的处理步骤。

### 5.7 设备没有外部标定文件

**报错信息**
ERROR：Missing camera node 'cam_0'

**处理方法**

请重新插拔 USB。

### 5.8 数据流启动后立刻断连

**报错信息**
```shell
Device ready and streams activated
Device detaching...
Wating for device reconnection...
Device disconnected, waiting for reconnection...
```

**原因**

该问题多发生在 ROS2 环境且网络环境复杂（如办公室 WiFi + 有线网并存）的场景。ROS2 默认使用广播发现，复杂网络可能导致 ROS2 发布阻塞，从而引发设备断连。

**处理方法**

若不需要跨设备通信，可将 ROS2 限制为仅本机通信：
```shell
export ROS_LOCALHOST_ONLY=1
```

若需要跨设备通信，建议尽可能简化网络环境；推荐搭建仅包含必要设备的小型局域网。

### 5.9 数据流启动后驱动进程立刻退出

**报错信息**
```shell
Device ready and streams activated
[host_sdk_sample-2] process has died ......
```

**测试方法**

在 control_command.yaml 中同时设置 `sendrgb: 0` 和 `sendrgbcompressed: 0` 后再试。如果此时驱动可以正常运行，通常意味着系统中存在多套 OpenCV 版本导致问题。

**处理方法**

清理/卸载多余 OpenCV，确保系统中仅保留一套完整 OpenCV 后，重新编译驱动再试。

### 5.10 RViz 出现 "TF_OLD_DATA ignoring data" 警告

**报错信息**
```shell
[rviz2-3] Warning: TF_OLD_DATA ignoring data from the past for frame odin1_imu at time 20.547632 according to authority Authority undetectable
[rviz2-3] Possible reasons are listed at http://wiki.ros.org/tf/Errors%20explained
[rviz2-3]          at line 294 in ./src/buffer_core.cpp
```

**原因**

这是 ROS/tf 与 rviz 的提示机制：当时间戳冲突导致部分 TF 数据被忽略时，会输出该警告。常见场景是：保持驱动运行的情况下对设备进行断电重启，导致设备内部时间被重置，新数据时间戳与上一次运行期间 rviz 缓存的旧数据冲突。

**处理方法**

rviz 界面底部有一个 reset 按钮，点击后可重置 rviz 的内部状态并停止该警告。

### 5.11 驱动打印 "unknown cmd code: xx" 错误

**报错信息**
```shell
<ERROR><api.cpp:cmd_data_deal:418>: unknow command code 21.
```

**原因**

驱动版本与设备固件版本不匹配，导致驱动无法解析新固件新增的数据。

**处理方法**

请确保使用最新版本的驱动与对应的设备固件。

### 5.12 USB 设备访问错误（LIBUSB_ERROR_BUSY 或 LIBUSB_ERROR_ACCESS）

**报错信息**

```shell
libusb: error [udev_hotplug_event] ignoring udev action bind
LIBUSB_ERROR_BUSY
```

或

```shell
libusb: error [_get_usbfs_fd] libusb couldn't open USB device /dev/bus/usb/xxx/xxx, errno=13
LIBUSB_ERROR_ACCESS
```

**原因**

- **LIBUSB_ERROR_BUSY**：已有其他进程在使用该 USB 设备。常见于同时运行了多个驱动实例，或其他程序（如之前崩溃的实例）仍持有设备句柄。

- **LIBUSB_ERROR_ACCESS**：当前用户没有访问该 USB 设备的权限。通常由缺少 udev 规则或用户权限不足导致。

**处理方法**

对于 **LIBUSB_ERROR_BUSY**：

1. 检查是否有其他驱动实例在运行：
```shell
ps aux | grep host_sdk_sample
```

2. 结束已存在的实例：
```shell
killall host_sdk_sample
```

3. 若问题仍存在，拔插 USB 设备以重置设备状态。

对于 **LIBUSB_ERROR_ACCESS**：

1. 为设备添加 udev 规则。创建文件 `/etc/udev/rules.d/99-odin.rules`，内容如下：
```shell
SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0019", MODE="0666", GROUP="plugdev"
```

2. 重新加载 udev 规则：
```shell
sudo udevadm control --reload-rules
sudo udevadm trigger
```

3. 或者用 sudo 运行驱动（不建议用于生产环境）：
```shell
sudo -E ros2 launch odin_ros_driver odin_ros_driver.launch.py
```

4. 确保你的用户在 `plugdev` 组中：
```shell
sudo usermod -aG plugdev $USER
```
然后注销并重新登录，使组变更生效。

### 5.13 ros2 bag 录制丢失高频话题（IMU / odometry_highfreq）

**现象**

使用 `ros2 bag record` 录制时，低频话题（cloud、image、odometry、wiwc）完整无丢，但 `/odin1/imu`（400 Hz）和 `/odin1/odometry_highfreq`（400 Hz）会出现丢帧——分析脚本上看到消息间隔达到正常周期的 2 倍以上，而 SDK 侧不报丢，独立的 `ros2 topic hz` 订阅者也看不到丢。

**原因**

驱动以 `RELIABLE` QoS 发布 `/odin1/imu` 与 `/odin1/odometry_highfreq`。`ros2 bag record` 默认订阅使用 `history = keep_last`、`depth = 10`，在 400 Hz 下只能缓冲约 25 ms。一旦录制端有短暂阻塞（落盘 flush、mcap/sqlite chunk 写入、调度抖动），订阅队列就会溢出，DDS 在**订阅端**静默丢掉最旧的样本。SDK 与 publisher 不受影响，因此驱动日志和 `ros2 topic hz` 都看不到丢。

**解决方案**

使用本仓库提供的 QoS 配置 `script/rosbag2_qos.yaml`，把高频话题的录制订阅 depth 拉大：

```yaml
# script/rosbag2_qos.yaml
/odin1/imu:
  reliability: reliable
  history: keep_last
  depth: 4000

/odin1/odometry_highfreq:
  reliability: reliable
  history: keep_last
  depth: 4000
```

录制时通过 `--qos-profile-overrides-path` 应用：

```shell
ros2 bag record -a \
    --qos-profile-overrides-path src/odin_ros_driver/script/rosbag2_qos.yaml \
    -o my_bag
```

也可以只录制高频话题：

```shell
ros2 bag record \
    --qos-profile-overrides-path src/odin_ros_driver/script/rosbag2_qos.yaml \
    -o my_bag \
    /odin1/imu /odin1/odometry_highfreq /odin1/odometry /odin1/wiwc /odin1/cloud_raw
```

**可选的进一步优化**

套用上述 override 后仍有丢包时（通常发生在慢盘上），可叠加以下措施：

```shell
# 使用 mcap 后端 + 更大的内部缓存（比 sqlite3 快）。
ros2 bag record -s mcap --max-cache-size 1073741824 \
    --qos-profile-overrides-path src/odin_ros_driver/script/rosbag2_qos.yaml \
    -o my_bag \
    /odin1/imu /odin1/odometry_highfreq ...

# 放大内核 UDP socket buffer（400 Hz RELIABLE 流量最常见的隐藏瓶颈，默认仅 208 KB）。
sudo sysctl -w net.core.rmem_max=33554432
sudo sysctl -w net.core.wmem_max=33554432
```

### 5.14 RViz 点云/TF 无法转换

当 Fixed Frame 设为 `odom` 时，若 `cloud_raw` 无法显示，可先切到 `odin1_lidar` 确认点云，再用以下命令分别检查静态外参和里程计：

```bash
ros2 run tf2_ros tf2_echo odin1_imu odin1_lidar
ros2 run tf2_ros tf2_echo odom odin1_imu
```

若点云时间戳领先于里程计，需等待覆盖该时刻的真实 TF。持续出现外推错误时，检查点云和里程计的时间基准与延迟。旧参数 `tf_extra_publish_rate` 已停用，驱动不再用上一帧位姿补发未来时间的 TF。

### 5.15 低性能主机出现 USB `transfer no mem` / `transfer error`

**现象**

```shell
<ERROR>: submit x transfer fail LIBUSB_ERROR_NO_MEM.
<ERROR>: transfer error: LIBUSB_TRANSFER_ERROR.
```

低性能主机或嵌入式 ARM 平台运行一段时间后，可能因 libusb 异步传输
占满 usbfs 内存池而出现上述错误。v0.14.0 的 SDK 已限制同时进行的
OUT 传输数量，并在传输结束时释放缓冲区，修复此前的 USB 内存泄漏。

在慢速主机或传输重定位地图等大文件时，仍建议适当提高 usbfs 内存：

```shell
# 查看当前值（通常默认为 16 MB）
cat /sys/module/usbcore/parameters/usbfs_memory_mb

# 临时提高到 128 MB，重启后失效
echo 128 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb
```

如需永久生效，可将以下内核启动参数加入 GRUB 或板卡 bootargs：

```text
usbcore.usbfs_memory_mb=128
```

也可以使用 modprobe 配置：

```shell
echo "options usbcore usbfs_memory_mb=128" | \
    sudo tee /etc/modprobe.d/usbcore.conf
```

## 6. 联系方式

如需支持，请联系：support@manifoldtech.cn

为便于诊断问题，请向 FAE 提供以下信息：

1. 当前固件版本
```shell
[device_version_capture]: ros_driver_version: [Version Number]
```
2. 当前使用的电源适配器与转换线照片

3. 问题是偶发还是必现

4. 问题场景的图片

5. 是否已尝试第 5 节（FAQ）中的排查方法，结果如何

6. 期望的问题解决时间窗口

<a id="mid360"></a>

## Odin1 与 MID-360 联调

先用两路原始点云和 IMU 录包，验证时间基准与外参。融合节点、双雷达外参和运动补偿需单独实现，本驱动不依赖 Livox SDK。

### 选输入与时间基准

| 来源 | 帧时间与逐点时间 |
|---|---|
| Odin1 `/odin1/cloud_raw` | `frame_id=odin1_lidar`。四路 DTOF 数据且 SDK 返回有效子帧频率时，`offset_time` 为按每 6 行一组估算的相对秒数。点时间（ns）为 `header.stamp` 转纳秒后加 `round(offset_time * 1e9)`。低置信度点被清零，融合前过滤零点。 |
| MID-360 `livox_ros_driver2/CustomMsg` | `timebase` 为首点时间，`points[i].offset_time` 为相对纳秒数，二者直接相加。 |
| MID-360 `PointCloud2` | [Livox 官方发布代码](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/src/lddc.cpp)将点的完整时间写入 `timestamp`，不再叠加帧头。请核对所用驱动版本和实际字段。 |

Odin1 的 `cloud_slam` 已在 `odom` 下，`cloud_render` 使用图像时间戳。逐点去畸变时优先选 `cloud_raw`。如果缺少子帧频率，不能靠全零偏移恢复真实点时间。

- 保留单雷达默认值 `use_host_ros_time: 0`。若 MID-360 时间已对齐主机，可在独立配置中试用 `2`。模式 1 包含 USB 和线程调度延迟。
- 模式 2 在首个同步样本到达前按零偏移发布。每次重连清空 300 个样本的平滑窗口，尚未发布的队列数据会丢弃。融合端在时间跳变时清空缓存，等两路时间稳定后再配对。用同一段转动时两路 IMU 角速度模长的峰值检查相对延迟，再比较录包首尾的延迟变化。
- 使用 Odin1 里程计时，保持 `odom → odin1_imu → odin1_lidar`，将实测的 `odin1_lidar → livox_frame` 刚性外参挂到该链上。不要为同一子坐标系配置多个父节点。外部定位接管时，设置 `send_odom_baselink_tf: 0` 和 `send_static_tf: 1` 保留传感器外参。若 URDF 已提供两段固定外参，则设置 `send_static_tf: 0`。旧配置缺少该项时沿用 `send_odom_baselink_tf` 的值。
- 静止时先比对墙面和棱角，转动时再检查重影。

### 录包

以下命令假设 Livox 使用单一话题。先用 `ros2 topic list -t` 确认实际名称和类型。在两个驱动均已启动的终端环境中运行，使用 Livox 自定义消息时还需加载对应工作区。

```bash
share=$(ros2 pkg prefix --share odin_ros_driver)
ros2 bag record --qos-profile-overrides-path "$share/script/rosbag2_qos.yaml" \
  /odin1/cloud_raw /odin1/imu /odin1/odometry /odin1/wiwc \
  /livox/lidar /livox/imu /tf /tf_static
```

录包配置仅覆盖 Odin1 的订阅队列。点云队列深度为 300，内存紧张时可调小。未压缩图像队列限制为 10 帧。只采集几何数据时可在独立配置中关闭 `sendrgb`、`sendrgbcompressed`、`sendcloudrender` 和 `sendcloudslam`，保留 `senddtof`、`sendimu` 和 `sendodom`。

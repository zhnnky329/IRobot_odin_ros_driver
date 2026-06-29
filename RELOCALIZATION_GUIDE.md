# 重定位使用指南

本指南介绍如何使用 Odin ROS Driver 的重定位功能，包括自动重定位和指定初始位置重定位两种模式。

---

## 目录

1. [概述](#概述)
2. [前提条件](#前提条件)
3. [模式一：自动重定位](#模式一自动重定位)
4. [模式二：指定初始位置重定位](#模式二指定初始位置重定位)
5. [init_pos 格式说明](#init_pos-格式说明)
6. [配置示例](#配置示例)
7. [编程接口](#编程接口)
8. [故障排除](#故障排除)

---

## 概述

重定位模式（`custom_map_mode: 2`）允许 Odin 在预先构建的地图中进行自我定位。有两种方式：

| 模式 | 描述 | 适用场景 |
|------|------|----------|
| **自动重定位** | 算法自动在地图中搜索位置 | 起始位置未知，或在推荐范围内 |
| **指定初始位置重定位** | 用户通过 `init_pos` 提供初始位姿估计 | 起始位置已知，需要更快收敛 |

---

## 前提条件

1. **预构建的地图文件**：在 SLAM 模式（`custom_map_mode: 1`）下创建的 `.bin` 地图文件
2. **地图文件路径**：知道地图文件的绝对路径
3. **起始位置**：对于指定初始位置模式，需要知道在地图坐标系中的大致起始位姿

---

## 模式一：自动重定位

在自动重定位模式下，算法根据当前传感器观测自动在地图中搜索设备位置。

**配置** (`config/control_command.yaml`):

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/path/to/your/map.bin"
  # custom_init_pos 不设置或使用默认值 [0,0,0,0,0,0,1]
```

**推荐起始条件**：
- 距离原始 SLAM 轨迹上某点 **1 米**以内
- 朝向与原始方向偏差在 **±10 度**以内
- 位于地图中视觉特征明显的区域

**行为**：
1. 启动时，Odin 尝试将当前观测与地图匹配
2. 如果成功，发布 `map` 和 `odom` 坐标系之间的 TF
3. 如果失败，系统进入后备 SLAM 模式（地图保存功能禁用）
4. 后台持续尝试重定位直到成功

**提示**：
- 启动后轻轻晃动或移动设备可以提高重定位精度
- 在特征明显的场景中，可能在超出 1m/10° 范围时也能成功匹配

---

## 模式二：指定初始位置重定位

在指定初始位置重定位模式下，您提供初始位姿估计以帮助算法更快收敛。

**配置** (`config/control_command.yaml`):

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/path/to/your/map.bin"
  custom_init_pos: [x, y, z, qx, qy, qz, qw]
```

**适用场景**：
- 您知道大致的起始位置（例如，来自外部定位系统）
- 起始位置远离推荐的 1m/10° 范围
- 需要更快的重定位收敛速度
- 部署在已知位姿的固定充电桩

**行为**：
1. 算法使用提供的 `init_pos` 作为初始位姿估计
2. 在提供位置的附近搜索匹配
3. 当估计准确时，比自动模式收敛更快

---

## init_pos 格式说明

`init_pos` 是一个包含 **7 个 float 值**的数组，表示位置和朝向：

```yaml
custom_init_pos: [x, y, z, qx, qy, qz, qw]
```

| 索引 | 参数 | 描述 | 单位 |
|------|------|------|------|
| 0 | x | 地图坐标系中的 X 位置 | 米 |
| 1 | y | 地图坐标系中的 Y 位置 | 米 |
| 2 | z | 地图坐标系中的 Z 位置 | 米 |
| 3 | qx | 四元数 X 分量 | - |
| 4 | qy | 四元数 Y 分量 | - |
| 5 | qz | 四元数 Z 分量 | - |
| 6 | qw | 四元数 W 分量 | - |

**重要说明**：
- 四元数必须归一化：`sqrt(qx² + qy² + qz² + qw²) ≈ 1.0`
- 坐标相对于**地图坐标系**（SLAM 启动时的世界坐标系）
- 默认值 `[0, 0, 0, 0, 0, 0, 1]` 表示原点且无旋转

**常用四元数值**：

| 朝向 | qx | qy | qz | qw |
|------|----|----|----|----|
| 无旋转（单位四元数） | 0 | 0 | 0 | 1 |
| 绕 Z 轴旋转 90° | 0 | 0 | 0.707 | 0.707 |
| 绕 Z 轴旋转 180° | 0 | 0 | 1 | 0 |
| 绕 Z 轴旋转 -90° | 0 | 0 | -0.707 | 0.707 |

---

## 配置示例

### 示例 1：自动重定位

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/home/user/maps/office_map.bin"
```

### 示例 2：在原点指定初始位置

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/home/user/maps/office_map.bin"
  custom_init_pos: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
```

### 示例 3：带偏移的初始位置

位置在 (5.2, -3.1, 0)，绕 Z 轴旋转 90°：

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/home/user/maps/warehouse_map.bin"
  custom_init_pos: [5.2, -3.1, 0.0, 0.0, 0.0, 0.707, 0.707]
```

### 示例 4：充电桩位置

已知充电桩位置在 (10.5, 2.3, 0)，朝向 -X 方向（旋转 180°）：

```yaml
register_keys:
  custom_map_mode: 2
  relocalization_map_abs_path: "/home/user/maps/factory_map.bin"
  custom_init_pos: [10.5, 2.3, 0.0, 0.0, 0.0, 1.0, 0.0]
```

---

## 编程接口

您也可以使用 `lidar_set_custom_parameter` API 以编程方式设置 `init_pos`。适用于：
- 运行时动态重定位
- 与外部定位系统集成
- 从机器人上次已知位置设置初始位姿

#### API 函数

```cpp
#include "lidar_api.h"

/**
 * @brief 在设备上设置自定义参数
 * @param device      从 lidar_open_device() 获取的设备句柄
 * @param param_name  参数名称（如 "init_pos"）
 * @param value_data  指向参数数据的指针
 * @param value_length 数据大小（字节）
 * @return 成功返回 0，错误返回 -1，文件传输中返回 -2
 */
int lidar_set_custom_parameter(device_handle device, 
                                const char* param_name, 
                                const void* value_data, 
                                size_t value_length);
```

#### 完整示例

```cpp
#include "lidar_api.h"
#include <cstdio>
#include <cmath>

// 辅助函数：从偏航角（绕 Z 轴旋转）创建四元数
void yaw_to_quaternion(float yaw_rad, float* qx, float* qy, float* qz, float* qw) {
    *qx = 0.0f;
    *qy = 0.0f;
    *qz = sinf(yaw_rad / 2.0f);
    *qw = cosf(yaw_rad / 2.0f);
}

int set_init_position(device_handle device, 
                      float x, float y, float z, 
                      float qx, float qy, float qz, float qw) {
    // init_pos 格式: [x, y, z, qx, qy, qz, qw] - 7 个 float
    float init_pos[7] = {x, y, z, qx, qy, qz, qw};
    
    int result = lidar_set_custom_parameter(
        device,
        "init_pos",           // 参数名
        init_pos,             // 数据指针
        sizeof(init_pos)      // 7 * sizeof(float) = 28 字节
    );
    
    if (result == 0) {
        printf("成功设置 init_pos: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]\n",
               x, y, z, qx, qy, qz, qw);
    } else {
        printf("设置 init_pos 失败，错误码: %d\n", result);
    }
    
    return result;
}

// 使用示例：

// 示例 1：在原点设置位置，无旋转
void example_origin(device_handle device) {
    set_init_position(device, 
                      0.0f, 0.0f, 0.0f,      // x, y, z
                      0.0f, 0.0f, 0.0f, 1.0f // qx, qy, qz, qw（单位四元数）
    );
}

// 示例 2：设置带 90° 偏航旋转的位置
void example_with_rotation(device_handle device) {
    float qx, qy, qz, qw;
    float yaw_degrees = 90.0f;
    float yaw_rad = yaw_degrees * M_PI / 180.0f;
    
    yaw_to_quaternion(yaw_rad, &qx, &qy, &qz, &qw);
    
    set_init_position(device,
                      5.2f, -3.1f, 0.0f,    // x, y, z
                      qx, qy, qz, qw        // 从偏航角计算的四元数
    );
}

// 示例 3：从外部定位系统设置位置
void example_from_external_localization(device_handle device,
                                         double ext_x, double ext_y, double ext_yaw) {
    float qx, qy, qz, qw;
    yaw_to_quaternion((float)ext_yaw, &qx, &qy, &qz, &qw);
    
    set_init_position(device,
                      (float)ext_x, (float)ext_y, 0.0f,
                      qx, qy, qz, qw
    );
}
```

#### ROS 集成示例

```cpp
#include "lidar_api.h"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>  // ROS2

// /initialpose 话题的回调函数（来自 RViz 的 "2D Pose Estimate" 工具）
void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg,
                         device_handle device) {
    float init_pos[7] = {
        (float)msg->pose.pose.position.x,
        (float)msg->pose.pose.position.y,
        (float)msg->pose.pose.position.z,
        (float)msg->pose.pose.orientation.x,
        (float)msg->pose.pose.orientation.y,
        (float)msg->pose.pose.orientation.z,
        (float)msg->pose.pose.orientation.w
    };
    
    int result = lidar_set_custom_parameter(device, "init_pos", init_pos, sizeof(init_pos));
    
    if (result == 0) {
        ROS_INFO("从 RViz 设置 init_pos: [%.2f, %.2f, %.2f]", 
                 init_pos[0], init_pos[1], init_pos[2]);
    } else {
        ROS_ERROR("设置 init_pos 失败: %d", result);
    }
}
```

#### 重要说明

1. **调用时机**：在调用 `lidar_start_stream()` 启动数据流**之前**设置 `init_pos`
2. **地图模式**：确保 `custom_map_mode` 设置为 `2`（重定位模式）
3. **地图文件**：必须通过 `lidar_set_relocalization_map()` 或 YAML 配置设置重定位地图
4. **线程安全**：`lidar_set_custom_parameter` 是线程安全的，但会阻塞直到收到响应

---

## 故障排除

### 重定位失败

- 确保起始位置在推荐范围内（1m/10°）
- 检查地图文件路径是否正确且文件存在
- 验证环境自建图以来没有显著变化
- 尝试轻轻移动设备以提供更多观测

### init_pos 未生效

- 验证 `custom_map_mode` 设置为 `2`
- 检查 `custom_init_pos` 是否恰好有 7 个值
- 确保四元数已归一化（平方和 ≈ 1）
- 修改配置后重启驱动程序

### TF 未发布

- 重定位可能仍在进行中
- 检查 ROS 日志中的重定位状态消息
- 系统在重定位成功前以后备模式运行

### 地图文件未找到

- 使用绝对路径（以 `/` 开头）
- 检查文件权限
- 验证文件扩展名为 `.bin`

---

## 相关话题

| 话题 | 说明 |
|------|------|
| `/odin1/odometry` | odom 坐标系下的里程计 |
| `/odin1/odometry_highfreq` | 高频里程计 |
| `/odin1/cloud_slam` | odom 坐标系下的 SLAM 点云 |
| `/tf` | TF 变换树（重定位成功后包含 map→odom） |

---

## 参见

- [README.md](README.md) - 主文档
- [config/control_command.yaml](config/control_command.yaml) - 配置文件

# BetterLiDAR.Gazebo

## 背景

FSAE系列赛事下，无人系统的仿真全流程需要提供锥桶赛道环境的点云数据。

Gazebo原生雷达的点云数据只包含点云空间位置和材质反射强度，不返回随距离和入射角衰减的强度信息。

故自定义雷达插件，使得点云强度更加接近真实情况，用于传递给雷达子系统仿真。

## 环境

- Gazebo Harmonic
- Ubuntu 22.04 / 24.04
- ROS2 Humble / Jazzy

下载依赖：`sudo apt install nlohmann-json3-dev`

## 点云输出

### 发布话题

- **话题名称**：`/lidar/points`（默认值，可通过 SDF 插件参数 `<output_topic>` 修改）
- **消息类型**：`sensor_msgs/msg/PointCloud2` ← `gz.msgs.PointCloudPacked`

### 数据布局

每个点由 4 个 `FLOAT32` 字段构成，共 16 字节（`point_step = 16`）：

| 字段          | 类型      | 字节偏移 | 说明                    |
|-------------|---------|------|-----------------------|
| `x`         | FLOAT32 | 0    | 雷达局部坐标 X（前）           |
| `y`         | FLOAT32 | 4    | 雷达局部坐标 Y（左）           |
| `z`         | FLOAT32 | 8    | 雷达局部坐标 Z（上）           |
| `intensity` | FLOAT32 | 12   | 强度（0 ~ max_intensity） |

- `is_bigendian = false`，`is_dense = true`
- 点云坐标为雷达局部坐标（前 / 左 / 上），需结合 `frame_id` 与 TF 变换到世界坐标系
- 未命中或超出通道测距范围的射线强度为 0，打包时被过滤，因此 `data` 仅包含有效点，`width = 1`、`height = 有效点数`

## 目录

``` text
.
├── CHANGELOG.md
├── CMakeLists.txt
├── license
├── package.xml
├── README.md
├── scripts  # python脚本目录
│   ├── write_material.py       # 写入材质extras属性到GLB文件
│   ├── check_material.py       # 打印材质extras属性
│   ├── clear_material.py       # 清除材质extras属性
│   └── gen_channel_texture.py  # 生成通道纹理（水平偏移、距离上下限）
└── src
    ├── plugin   # BetterLiDAR雷达插件本体
    │   ├── <files>  
    │   ├── glad     
    │   └── shader   
    └── example  # 使用示例场景
        ├── config
     	│   └── lidar.rviz      # rviz2 配置文件
     	├── launch
     	│   ├── simulation_basic.launch.py # 启动基础场景（圆柱、球、方块、锥体）
     	│   └── simulation_cone.launch.py  # 启动锥桶赛道场景
     	├── lidar
     	│   ├── AT128.ctex      # AT128P 雷达通道纹理（水平偏移、距离上下限）
     	│   └── AT128P.xacro    # AT128P 雷达定义（各种参数）
     	├── models
     	│   ├── cone_map        # 锥桶赛道地图
     	│   ├── blue_cone       # 蓝色锥体
     	│   └── yellow_cone     # 黄色锥体
     	└── worlds
     	    ├── basic_world.sdf # 基础场景（圆柱、球、方块、锥体）
     	    └── cone_world.sdf  # 锥桶赛道场景
```

## 运行

```bash
# 编译
colcon build --packages-select better_lidar --cmake-args -DCMAKE_BUILD_TYPE=Release
```

```bash
# 运行：基础场景（圆柱、球、方块、锥体）
source install/setup.bash
ros2 launch better_lidar simulation_basic.launch.py
```

```bash
# 运行：锥桶赛道场景
source install/setup.bash
ros2 launch better_lidar simulation_cone.launch.py
```

```bash
# 关闭进程
pkill -f "gz sim" && pkill -f "ros2" && pkill -f "rviz2"
```

![rviz-lidar](./assets/rviz-lidar.png)
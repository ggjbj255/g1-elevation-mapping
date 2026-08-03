# G1 Elevation Mapping

面向 Unitree G1 真机的 MID360 局部高程感知系统。项目集成 Livox ROS Driver2、FAST-LIO 与 ANYbotics Elevation Mapping，并将机器人前方局部地图转换为策略网络使用的 `17 x 11 = 187` 维高度观测。

本仓库基于 [elevation_mapping_humanoid](https://github.com/smoggy-P/elevation_mapping_humanoid)、[ANYbotics/elevation_mapping](https://github.com/ANYbotics/elevation_mapping)、[FAST-LIO](https://github.com/hku-mars/FAST_LIO) 和 [Livox ROS Driver2](https://github.com/Livox-SDK/livox_ros_driver2) 开发，当前 D1 分支使用固定雷达安装外参，不再执行启动或逐帧点云调平。

![Elevation mapping demo](./figs/demo.gif)

## 功能

- 接入 MID360 点云与内置 IMU，使用 FAST-LIO 输出里程计和注册点云。
- 统一 `/odom` 消息和 TF 的语义，使用 `odom -> mid360_link` 动态变换。
- MID360 刚性固定在机器人基座上，安装位姿由静态 TF 表达。
- 过滤后的注册点云保持在 FAST-LIO 的 `odom` 坐标系，不额外旋转或调平。
- 以单模块中心 `d1_imu_link` 为机器人基准维护 `2.4 m x 2.4 m`、`0.05 m` 分辨率局部高程图。
- 按机器人 yaw 旋转采样网格，输出 `17 x 11` 策略高度数组和有效性掩码。
- 使用最近邻采样保留台阶硬边缘，并提供顶面过滤和边界离群点抑制。
- 提供 ARM64/x86_64 Docker 环境和 G1 真机启动脚本。

## 数据流与坐标系

```text
/livox/lidar + /livox/imu
            |
            v
         FAST-LIO
      /odom             /cloud_registered (odom)
        |                         |
        |                         v
        |                    pc_filter.py
        |                 高度与顶面过滤
        |                         |
        |                         v
        |            /cloud_registered/filtered
        |                       (odom)
        |                         |
        v                         v
 odom_to_pose.py          elevation_mapping
 /odom_pose                    |
        |                      v
        +----------> /elevation_mapping/elevation_map
                                  |
                                  v
                    grid_map_to_height_array.py
                                  |
                 +----------------+----------------+
                 v                                 v
/unitree/elevation_height_array   /unitree/elevation_height_array_valid
             187 float                        187 uint8
```

主 TF 链：

```text
odom -> mid360_link -> d1_imu_link
```

各变换来源：

| 变换 | 来源 | 类型 |
|---|---|---|
| `odom -> mid360_link` | FAST-LIO | 动态 |
| `mid360_link -> d1_imu_link` | `FAST_LIO/script/publish_tf.py` | 静态外参（单模块 D1 IMU 中心） |

`pc_filter.py` 只在 `odom` 中执行高度过滤与顶面过滤。MID360 的安装俯仰和 XYZ 平移必须由机器人基座与 `mid360_link` 之间的静态外参正确表达。

## 策略观测

默认采样配置位于 `elevation_mapping/elevation_mapping_demos/launch/realsense_demo.launch`：

| 参数 | 默认值 |
|---|---:|
| X 方向采样数 | 17 |
| Y 方向采样数 | 11 |
| X 范围 | `[-0.3, 1.3] m` |
| Y 范围 | `[-0.5, 0.5] m` |
| 数组长度 | 187 |
| 平地默认值 | `0.3285` |
| 采样方法 | nearest |
| 发布频率 | 50 Hz |

数组采用 Y 行、X 列展平，索引为：

```text
index = y_index * 17 + x_index
```

`/unitree/elevation_height_array_valid` 中 `1` 表示对应高度来自直接有效地图观测，`0` 表示缺测、保持值或默认值。策略端不应把有效掩码中的 `0` 自动解释为障碍物。

## 仓库结构

```text
FAST_LIO/                         FAST-LIO 和 G1/MID360 配置
livox_ros_driver2/                Livox ROS Driver2 与 Livox SDK2 源码
elevation_mapping/
  elevation_mapping/             ANYbotics Elevation Mapping
  elevation_mapping_demos/       G1 配置、launch 和桥接节点
kindr/                            kindr 依赖源码
kindr_ros/                        kindr ROS 依赖
message_logger/                   message_logger 依赖
docker/                           ROS Noetic ARM64/x86_64 Docker 环境
tools/start_real_mapping_docker.sh G1 真机一键启动脚本
docs/                             坐标系、调平与真机排查文档
```

## 环境要求

- Unitree G1，Ubuntu 20.04，ARM64/aarch64。
- Livox MID360，默认雷达 IP 为 `192.168.123.120`。
- ROS Noetic。
- Docker；真机脚本使用 host network。
- 机器人主机默认地址 `192.168.123.164`。

静态外参和网络地址与具体机器人安装相关。部署到另一台 G1 前，必须核对：

- `livox_ros_driver2/config/MID360_config.json` 中主机和雷达 IP；
- `FAST_LIO/script/publish_tf.py` 中 `mid360_link -> d1_imu_link` 外参；
- D1 基座与 MID360 之间的静态外参；
- `fixed_height_bias` 与训练期平地基线。

## Docker

按主机架构构建基础环境：

```bash
cd docker
./build.sh --ros noetic
```

Dockerfile负责安装 ROS、Grid Map、PCL、PyKDL 和 Python 依赖。当前真机启动脚本默认使用已经完成 catkin 编译的镜像：

```text
elevationmap:noetic-level
```

如果只从 Dockerfile 构建基础镜像，仍需在容器工作空间内编译 Livox SDK2、Livox ROS Driver2、FAST-LIO 和 elevation_mapping。不要把本地 `build/devel/install/log` 目录提交到仓库。

## 编译

进入容器并确保工程挂载为 `/home/ws/src/elevation_mapping_g1`，然后执行 ARM64 entrypoint 中相同的构建流程，或直接运行：

```bash
source /opt/ros/noetic/setup.bash

cd /home/ws/src/elevation_mapping_g1/livox_ros_driver2/Livox-SDK2
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
make -j"$(nproc)"
make install

cd /home/ws/src/elevation_mapping_g1/livox_ros_driver2
cp -f package_ROS1.xml package.xml

cd /home/ws
catkin config \
  --build-space builds/noetic/build \
  --devel-space builds/noetic/devel \
  --log-space builds/noetic/log \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
catkin build livox_ros_driver2 -p 1 -j 4 -DROS_EDITION=ROS1
source /home/ws/builds/noetic/devel/setup.bash
catkin build -p 1 -j 4
```

## 真机启动

在机器人宿主机运行：

```bash
cd /home/unitree/elevation_mapping_g1_play
./tools/start_real_mapping_docker.sh
```

可通过环境变量覆盖默认配置：

```bash
IMAGE_NAME=elevationmap:noetic-level \
CONTAINER_NAME=elevationmap-noetic-fixed-tf \
ROS_MASTER_URI=http://192.168.123.164:11311 \
ROS_IP=192.168.123.164 \
./tools/start_real_mapping_docker.sh
```

启动自动标定期间，机器人和雷达必须在已知平地保持静止。标定完成后再让机器人站立或行走。

停止容器：

```bash
sudo docker stop elevationmap-noetic-fixed-tf
```

启动脚本使用 `docker run --rm`，停止后容器会被删除，但镜像和宿主机源码不会被删除。

## 运行验证

检查 TF 和核心话题：

```bash
rosrun tf tf_echo odom mid360_link
rosrun tf tf_echo odom d1_imu_link

rostopic hz /livox/lidar
rostopic hz /cloud_registered
rostopic hz /cloud_registered/filtered
rostopic hz /odom_pose
rostopic hz /elevation_mapping/elevation_map
rostopic hz /unitree/elevation_height_array
```

预期结果：

- `/cloud_registered/filtered.header.frame_id` 为 `odom`；
- `odom`、`mid360_link` 和 `d1_imu_link` 位于同一 TF 树；
- 高度数组长度恒为 187；
- 已知平地上的有效采样值接近训练期基线，且机器人移动、转向后不出现持续的位置相关坡度。

远程 RViz 示例：

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://192.168.123.164:11311
export ROS_IP=<your_pc_ip>
rviz
```

建议同时显示：

- `/cloud_registered`；
- `/cloud_registered/filtered`；
- `/elevation_mapping/elevation_map`；
- `/unitree/elevation_sample_points`；
- TF 与 Odometry。

## 常见问题

### 有过滤点云但没有高程图

依次检查 `/odom_pose`、`odom -> d1_imu_link`、过滤点云的 `frame_id` 和 `simple_demo_robot.yaml` 的 `map_frame_id`。任一 TF 断链都会使 elevation_mapping 无法更新。

### 台阶被建成斜坡

确认顶面过滤已经启用，并优先使用 nearest 高度采样。双线性插值会在台阶边缘产生中间高度，不适合需要硬边缘的策略观测。

### 平地整体偏离 0.3285

先确认 FAST-LIO 的 `odom` 地面水平且 D1-MID360 静态外参正确，再在已知平地上标定 `fixed_height_bias`；不要通过高度 bias 修复错误外参或平面斜率。

## 已知限制

- `mid360_link -> d1_imu_link` 是固定安装外参；雷达与单模块 D1 机体刚性连接。
- 系统不再自动修正 `odom` 的固定倾斜；必须保证 FAST-LIO 姿态估计和雷达静态外参正确。
- `fixed_height_bias` 与机器人安装高度和策略训练定义有关，跨机器人部署需要重新校验。
- Dockerfile提供依赖环境，但当前真机镜像还包含容器内的 catkin 编译结果；从零复现时必须重新编译工作空间。

## 文档

- [FAST-LIO 坐标系与高程地图调平总结](./docs/fast_lio_coordinate_leveling_summary_zh.md)
- [G1 真机高程链路排查总结](./docs/real_robot_elevation_debug_summary_zh.md)

## 引用与许可

本仓库包含多个上游项目，各子目录继续遵循其原始许可证。使用或再发布前请分别查看：

- `FAST_LIO/LICENSE`
- `elevation_mapping/LICENSE`
- `livox_ros_driver2/LICENSE.txt`
- `livox_ros_driver2/Livox-SDK2/LICENSE.txt`
- `kindr/LICENSE`
- `kindr_ros/LICENSE`
- `message_logger/LICENSE`

使用 Elevation Mapping 和 FAST-LIO 的研究成果时，请引用原论文：

```bibtex
@article{fankhauser2018probabilistic,
  title={Probabilistic Terrain Mapping for Mobile Robots With Uncertain Localization},
  author={Fankhauser, Peter and Bloesch, Michael and Hutter, Marco},
  journal={IEEE Robotics and Automation Letters},
  volume={3},
  number={4},
  pages={3019--3026},
  year={2018}
}

@article{xu2022fastlio2,
  title={FAST-LIO2: Fast Direct LiDAR-Inertial Odometry},
  author={Xu, Wei and Cai, Yixi and He, Dongjiao and Lin, Jiarong and Zhang, Fu},
  journal={IEEE Transactions on Robotics},
  volume={38},
  number={4},
  pages={2053--2073},
  year={2022}
}
```

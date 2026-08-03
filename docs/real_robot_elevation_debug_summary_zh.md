# G1 真机高程图接入排查记录

> D1 分支说明：本文记录的是原 G1 真机方案。D1 当前运行链已删除
> `odom_level` 和启动自动调平，MID360 安装姿态由静态外参负责。

本文记录 `elevation_mapping_g1_play` 接入 G1 真机 MID360 + FAST-LIO + elevation_mapping + `wbc_fsm_elevation` 过程中遇到的主要问题、已经做过的修改、当前判断以及下一步建议。

目标不是讲完整原理，而是方便后续在真机或容器里快速对照。

## 1. 最终目标

目标链路如下：

1. G1 真机 MID360 发布 `/livox/lidar` 和 `/livox/imu`
2. FAST-LIO 订阅上述话题，输出 `/odom` 和 `/cloud_registered`
3. `pc_filter.py` 对点云做坐标修正和高度筛选，输出 `/cloud_registered/filtered`
4. `elevation_mapping` 订阅 `/cloud_registered/filtered` 和 `/odom_pose`，输出 `/elevation_mapping/elevation_map`
5. `grid_map_to_height_array.py` 从高程图采样 17x11 局部高度，发布 `/unitree/elevation_height_array`
6. `wbc_fsm_elevation` 订阅 `/unitree/elevation_height_array`，替代原始射线高度输入

## 2. 主要问题现象

### 2.1 地图或点云整体倾斜

典型现象：

- RViz 中 `/cloud_registered` 明显斜
- `/cloud_registered/filtered` 有时正、有时斜
- `/elevation_mapping/elevation_map` 也随之倾斜

根因判断：

- `/cloud_registered` 是 FAST-LIO 在 `odom` 下输出的原始点云，本身保留了 MID360 安装俯仰，斜是正常现象
- 真正需要“扶正”的应该是送给 `elevation_mapping` 的过滤后点云，而不是强行改 FAST-LIO 原始里程计
- 之前多次尝试把水平补偿放在不同层，曾出现重复补偿或补偿被关掉的情况

### 2.2 障碍距离对，但高程图形状不对

已经验证过：

- 用 `/cloud_registered` 配合 `check_box_distance.py`，箱子前向距离约 `1.23m ~ 1.27m`
- 这个距离和实物摆放距离基本一致

但高程图表现为：

- 障碍没有呈现为“横向一整条长箱子”
- 常表现为一小块凸起，或者沿 `x` 方向拖长
- `height_array` 中只有局部区域明显小于 `0.3285`

根因判断：

- 这更像是上游输入点云已经不完整，而不是最后 `187` 个数展平顺序错了
- `pc_filter.py` 使用 `z <= distance_threshold` 的硬阈值筛点，容易把箱体上表面或侧面点删掉，只留下局部边缘/低边
- `elevation_mapping` 只能根据输入点云建图，输入不完整时不会自动恢复出完整箱体几何

### 2.3 `height_array` 看起来“前方没有障碍”

实际不是没有障碍，而是：

- `0.3285` 被当作平地基准值
- 小于 `0.3285` 代表更高的障碍
- `height_array` 里已经出现过 `0.24`、`0.10`、`0.0`、负数等值，说明障碍已经进入局部地图

问题在于：

- 高度分布不符合预期箱体形状
- 有时障碍在 `y≈0` 附近沿 `x` 拖长，而不是在固定 `x` 上沿 `y` 展宽

## 3. 已经改过的文件和目的

### 3.1 `FAST_LIO/config/mid360_g1.yaml`

关键配置：

- `odom_frame: "odom"`
- `body_frame: "mid360_link"`

目的：

- 明确 FAST-LIO 输出的是 `odom -> mid360_link`
- 不再混用 `lidar_link` / `mid360_link`

当前判断：

- 这部分方向是对的
- 真机物理雷达就是 MID360，本体 frame 直接叫 `mid360_link` 更清晰

### 3.2 `FAST_LIO/script/publish_tf.py`

做过的修改：

- 删除了错误的 `torso_link -> odom` 静态 TF
- 现在保留 `mid360_link -> torso_link` 静态外参

目的：

- 让 FAST-LIO 负责动态 `odom -> mid360_link`
- 静态脚本只负责“雷达到机身”的固定安装关系
- 避免一个 child frame 同时挂两个 parent，导致 TF 树语义错误

当前判断：

- 这是必要修改
- 真实问题不在这里，而在后续点云是否做了正确水平化

### 3.3 `elevation_mapping/elevation_mapping_demos/scripts/pc_filter.py`

主要逻辑：

1. 先把 `/cloud_registered` 变换到目标 frame，当前通常是 `odom`
2. 再围绕 `mid360_link` 原点做俯仰补偿
3. 再按 `z <= distance_threshold` 过滤点
4. 输出 `/cloud_registered/filtered`

做过的关键修改：

- 加入围绕传感器原点的水平化旋转，而不是围绕 `odom` 原点旋转
- 支持参数：
  - `target_frame`
  - `level_correction_origin_frame`
  - `level_correction_roll/pitch/yaw`
  - `distance_threshold`

当前判断：

- 现在“整体扶正”应该放在这一层，而不是硬改 FAST-LIO 里程计
- 当前最大疑点是 `distance_threshold` 过于激进
- 之前使用 `-0.5` 时，很可能把箱子大量几何点删掉了
- 用 `0.0` 做验证更合理：先看箱体能否变完整

### 3.4 `elevation_mapping/elevation_mapping_demos/launch/realsense_demo.launch`

做过的关键修改：

- livox 驱动频率改为 50Hz
- `odom_to_pose.py` 继续从 `/odom` 生成 `/odom_pose`
- 启动 `grid_map_to_height_array.py`
- 主 launch 中注释掉了内嵌版 `pc_filter.py`，改由容器启动脚本单独起一份

目的：

- 避免 launch 内一份、脚本外一份 `pc_filter` 重复运行
- 保证真机流程中只存在一个 `/cloud_registered/filtered` 发布者

注意：

- 真正生效的 `pc_filter` 参数，不是看 `realsense_demo.launch`
- 而是看 `tools/start_real_mapping_docker.sh`

### 3.5 `elevation_mapping/elevation_mapping_demos/config/robots/simple_demo_robot.yaml`

当前关键参数：

- `map_frame_id: odom`
- `robot_base_frame_id: torso_link`
- `track_point_frame_id: torso_link`
- `track_point_x: 0.5`
- `length_in_x: 2.4`
- `length_in_y: 1.6`
- `min_update_rate: 50`
- `fused_map_publishing_rate: 50`

目的：

- 让 elevation map 以机器人附近为中心更新
- 地图范围覆盖策略真正使用的前向窗口

说明：

- `track_point_x: 0.5` 控制地图子窗口跟踪中心向前偏
- 它和 bridge 里的 `offset_x=0.5` 不是完全同一个概念
- 一个控制“地图跟着谁走”，一个控制“在地图里采哪 187 个点”

### 3.6 `elevation_mapping/elevation_mapping_demos/scripts/odom_to_pose.py`

作用：

- 将 FAST-LIO 输出的 `/odom` 转换为 `/odom_pose`
- 实际上输出的是 `target_frame -> robot_frame` 的实时 TF 查询结果

目的：

- 给 `elevation_mapping` 提供机器人位姿

当前判断：

- 这一层逻辑基本成立
- 重点仍然不是 pose，而是点云进入地图前已经被删掉太多

### 3.7 `elevation_mapping/elevation_mapping_demos/scripts/grid_map_to_height_array.py`

当前桥接逻辑：

1. 从 `GridMap` 取 `elevation` layer
2. 以 `torso_link` 为采样参考
3. 使用 yaw 对齐的 17x11 局部网格采样
4. 计算

```text
raw = torso_z - sample_z - height_offset
```

5. 可选做平地归一化：

```text
bias = median(raw_valid) - flat_value
height = raw - bias
```

6. 发布 `/unitree/elevation_height_array` 和 `/unitree/elevation_height_array_valid`

关键判断：

- 这层的网格生成方式已经和训练版 `g1_deploy (副本)` 对齐
- `17 x 11` 的 flatten 顺序本身不是当前主问题
- 当前主问题更像是“输入地图就已经不完整”

### 3.8 `tools/start_real_mapping_docker.sh`

这是当前真机启动最关键的脚本。

它负责：

1. 起容器
2. 容器内 `roslaunch elevation_mapping_demos realsense_demo.launch`
3. 再 `docker exec` 进入容器单独拉起 `pc_filter.py`

当前最重要的参数都在这里：

```bash
_input_topic:=/cloud_registered
_output_topic:=/cloud_registered/filtered
_target_frame:=odom
_level_correction_origin_frame:=mid360_link
_distance_threshold:=...
_level_correction_enabled:=true
_level_correction_pitch:=...
```

已经确认的一点：

- 之前明明改过 launch，但图还是斜，原因就是实际生效的是这个脚本里的参数，而不是 launch 注释里的那份

## 4. 当前最可信的结论

### 4.1 已经基本确认正确的部分

- 真机 MID360 原始距离基本是对的
- FAST-LIO 原始 `/cloud_registered` 距离基本是对的
- `17x11` 采样网格的生成和训练版是一致的
- `wbc_fsm_elevation` 已经能成功订阅 `/unitree/elevation_height_array`

### 4.2 还没有解决的核心问题

- 过滤后的点云 `/cloud_registered/filtered` 仍然可能丢失了大量描述箱体形状的点
- `elevation_map` 中障碍常表现为边缘或残缺局部，不是完整长条箱体
- 所以最终 `height_array` 虽然“检测到了障碍”，但几何形状和真实物体不一致

### 4.3 当前最可疑的根因

最可疑的是：

- `pc_filter.py` 里的 `distance_threshold`

因为当前过滤逻辑是：

```python
mask = points[:, 2] <= self.distance_threshold
```

也就是只保留低于某个 z 高度的点。

如果阈值太低，比如 `-0.5`：

- 地面点会保留
- 箱子上表面、正面、很多侧面点会被删掉
- 最终地图只剩边缘/底边残片

## 5. 建议的下一步排查顺序

### 第一步：先验证是不是阈值太狠

优先改 `tools/start_real_mapping_docker.sh`，把：

```bash
_distance_threshold:=-0.5
```

临时改成：

```bash
_distance_threshold:=0.0
```

目的：

- 不是定最终参数
- 只是验证箱体几何能不能变完整

如果改成 `0.0` 后：

- `/cloud_registered/filtered` 中箱子更完整
- `/elevation_mapping/elevation_map` 不再只剩局部边缘
- `/unitree/elevation_height_array` 在某个固定 `x` 上出现更宽的 `y` 向响应

那就可以确认问题主要在过滤阈值。

### 第二步：确认是 `/cloud_registered/filtered` 先坏，还是 `elevation_map` 再坏

排查顺序必须是：

1. 看 `/cloud_registered`
2. 看 `/cloud_registered/filtered`
3. 看 `/elevation_mapping/elevation_map`
4. 最后看 `/unitree/elevation_height_array`

如果第 2 步就已经坏了，后面都不用怀疑。

### 第三步：不要优先改 bridge 展平逻辑

当前不建议优先修改：

- `grid_rows/grid_cols`
- `ordering`
- `flatten`
- `wbc_fsm` 接收顺序

原因：

- 训练版和 bridge 的网格生成逻辑已经核对过
- 当前现象更像是上游障碍几何就不完整

## 6. 真机测试时的实用判断标准

### 判断 1：原始距离是否正确

如果

```bash
python3 check_box_distance.py _topic:=/cloud_registered _target_frame:=torso_link
```

测得前方箱子约 `1.2m`，说明原始几何链路基本没问题。

### 判断 2：高程图是否“看到了”障碍

看 `/unitree/elevation_height_array` 时：

- `0.3285` 附近表示平地
- 明显小于 `0.3285` 表示高障碍

只要连续出现 `0.2`、`0.1`、`0.0`、负数，就说明障碍已经进入局部地图。

### 判断 3：高程图是否“看对了形状”

如果箱子真的是机器人正前方的一条长箱子，那么更合理的模式应该是：

- 在某个固定 `x` 附近
- 多个 `y` 行同时出现明显低值

如果总是：

- 在单个 `y` 附近
- 沿多个 `x` 连续拖长

那更像是输入点云只保留了边缘/底边，不是完整箱体。

## 7. 当前版本最值得记住的结论

1. 原始距离基本是对的
2. 高程图采样顺序大概率不是主问题
3. 当前核心矛盾在 `pc_filter.py` 过滤过强，导致输入高程图的箱体几何不完整
4. 下一步最优先验证 `_distance_threshold:=0.0`，而不是继续改 flatten

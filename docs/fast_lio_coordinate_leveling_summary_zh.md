# G1 真机 FAST-LIO 坐标系与高程地图调平改动总结

> D1 分支说明：本文记录的是原 G1 调平方案。D1 当前运行链已删除
> `odom_level` 和启动自动调平，统一直接使用 `odom`；本文仅作为历史排查记录。

本文总结 G1 真机上 MID360、FAST-LIO、点云过滤、`elevation_mapping` 和策略高度数组之间的坐标关系，以及为解决以下问题所做的改动：

- `/cloud_registered` 和高程地图整体倾斜；
- 每次启动后的地面倾角存在差异；
- 机器人前进或转向后，同一片平地被建成一边高、一边低；
- 平地在 `/unitree/elevation_height_array` 中不能稳定接近训练基准 `0.3285`；
- 箱体侧壁进入地图后被融合成斜坡。

## 1. 当前完整数据链路

当前链路为：

```text
/livox/lidar + /livox/imu
        |
        v
FAST-LIO
  /odom
  /cloud_registered           frame_id=odom
        |
        v
pc_filter.py
  启动地面标定 + 固定刚体调平 + 顶面过滤
  /cloud_registered/filtered  frame_id=odom_level
        |
        v
elevation_mapping             map_frame_id=odom_level
  /elevation_mapping/elevation_map
        |
        v
grid_map_to_height_array.py
  /unitree/elevation_height_array       187 个 float
  /unitree/elevation_height_array_valid 187 个有效标记
        |
        v
wbc_fsm_elevation 策略网络
```

当前 TF 主链应为：

```text
odom_level
  -> odom
    -> mid360_link
      -> torso_link
        -> d435_link
```

其中：

- `odom -> mid360_link`：FAST-LIO 动态发布；
- `mid360_link -> torso_link`：雷达到机身的静态安装外参；
- `odom_level -> odom`：`pc_filter.py` 在启动标定完成后发布的一次性静态调平变换。

## 2. FAST-LIO 坐标系为什么会倾斜

### 2.1 `odom` 的含义

这里的 `odom` 是 FAST-LIO 初始化并持续积分得到的局部里程计坐标系，不是天然保证水平的世界坐标系。它的初始方向受以下因素影响：

- MID360 的机械安装角度；
- 启动时 IMU 的姿态估计；
- FAST-LIO 初始化瞬间机器人和雷达是否静止；
- IMU 零偏和短时噪声。

因此，`/cloud_registered` 的 `frame_id=odom` 只表示点已经注册到 FAST-LIO 的里程计系中，不表示 `odom` 的 XY 平面一定与真实地面平行。

### 2.2 原来的 TF 发布方向错误

`nav_msgs/Odometry` 中：

```text
header.frame_id = odom
child_frame_id  = mid360_link
pose            = T_odom_mid360
```

所以 TF 必须发布为：

```text
odom -> mid360_link
```

FAST-LIO 当前在 `FAST_LIO/src/laserMapping.cpp` 中使用：

```cpp
br.sendTransform(
    tf::StampedTransform(transform, stamp, odom_frame, body_frame));
```

并在 `FAST_LIO/config/mid360_g1.yaml` 中配置：

```yaml
odom_frame: "odom"
body_frame: "mid360_link"
```

这保证 `/odom` 消息和 TF 树表达的是同一个变换。旧的反向发布会造成 TF 语义相反，进而使点云、机器人姿态和地图无法在同一坐标链上正确组合。

### 2.3 避免雷达 frame 出现双父节点

FAST-LIO 负责动态发布 `odom -> mid360_link`。静态 TF 脚本只发布：

```text
mid360_link -> torso_link
torso_link  -> d435_link
```

不再额外静态发布 `odom -> mid360_link` 或 `torso_link -> odom`。一个 child frame 只能有一个 parent，否则 TF 会形成冲突或多棵互不连接的树。

## 3. 新增 `odom_level` 的原因

直接修改 FAST-LIO 的 `odom` 会同时影响定位、路径和其他依赖里程计的模块，风险较大。因此保留 FAST-LIO 原始输出，在其上增加只供高程建图使用的水平坐标系：

```text
odom_level -> odom
```

这样：

- FAST-LIO 仍在自己的 `odom` 中正常定位；
- 高程建图统一工作在水平化后的 `odom_level`；
- 原始点云和调平点云都可以保留，便于对照排查；
- 不需要在多个节点中重复手工旋转点坐标。

## 4. 启动自动地面标定

### 4.1 标定过程

`pc_filter.py` 启动后不会立即把未调平点云送进地图，而是执行：

1. 等待 FAST-LIO 稳定 `3 s`；
2. 在雷达前方 ROI 中收集约 `3 s` 的地面数据；
3. 以 `0.10 m` 网格降低点密度差异；
4. 每格选择较低分位点，降低障碍物顶面进入地面拟合的概率；
5. 拟合地面平面；
6. 使用 MAD 剔除离群格后重新拟合；
7. 检查有效格数、拟合 RMS 和最大允许角度；
8. 对所有有效帧的角度取中位数，并在本次运行中冻结。

拟合平面表示为：

```text
z = a*x + b*y + c
```

代码据此计算：

```text
pitch = atan(a)
roll  = -atan(b)
```

当前启动参数位于 `tools/start_real_mapping_docker.sh`：

```bash
_auto_level_enabled:=true
_auto_level_delay:=3.0
_auto_level_duration:=3.0
_auto_level_timeout:=15.0
_auto_level_min_samples:=20
_auto_level_min_cells:=40
_auto_level_max_rms:=0.01
```

标定期间必须满足：

- 机器人和雷达保持静止；
- 机器人处于已知平地；
- 前方 ROI 中不能被大面积台阶或箱子占据；
- 最好先让机器人处于之后实际使用的站立姿态，再启动建图。

成功日志示例：

```text
PointCloudFilter: auto-level frozen for this run:
samples=59 roll=-2.517deg pitch=7.986deg median_rms=0.0031m
```

这表示本次启动测得的校正角已经冻结，不会在经过楼梯时把楼梯误当成新地面继续更新。

## 5. 固定刚体调平为何解决运动后平地高度不同

### 5.1 旧方法的问题

旧方法每帧都围绕雷达当前坐标 `o(t)` 旋转点云：

```text
p' = R * (p - o(t)) + o(t)
```

机器人移动后 `o(t)` 会变化。虽然旋转矩阵 `R` 不变，但等效平移为：

```text
t(t) = o(t) - R*o(t)
```

所以每一帧实际上使用了不同的刚体变换。机器人前进或转向后，同一个世界地面点会被放到不同高度，融合地图就会出现：

- 旧区域和新区域高度不一致；
- 平地一边高、一边低；
- 机器人后方出现 `0.42`，前方仍是 `0.34` 一类方向相关偏差；
- 地图看似跟随机器人移动，但实际坐标几何不一致。

这不是单纯的高度零点问题，使用固定高度偏差无法修复。

### 5.2 当前方法

当前方法在启动标定完成时冻结雷达原点 `o0`，之后所有点云都使用同一个变换：

```text
p_level = R * (p_odom - o0) + o0
```

展开后：

```text
p_level = R * p_odom + t
t = o0 - R*o0
```

`R` 和 `t` 在整次运行中保持不变，因此它是真正的一次固定刚体坐标变换。`pc_filter.py` 同时把完全相同的变换发布为：

```text
odom_level -> odom
```

这样点云、机器人位姿和采样网格使用完全相同的几何关系，不会再出现“点云被旋转了，但机器人位姿还在另一套坐标系”的问题。

## 6. 高程建图相关修改

### 6.1 地图坐标系统一为 `odom_level`

`simple_demo_robot.yaml`：

```yaml
map_frame_id: odom_level
robot_base_frame_id: torso_link
robot_pose_with_covariance_topic: /odom_pose
```

`realsense_demo.launch` 中 `odom_to_pose.py` 查询：

```text
odom_level -> torso_link
```

并发布 `/odom_pose`。它不再直接把 `/odom` 中的雷达位姿冒充机身位姿。

同时：

```text
/cloud_registered/filtered frame_id = odom_level
```

因此 elevation mapping 的点云、机器人 pose 和 map frame 三者一致。

### 6.2 为什么地图效果变好

完成上述统一后：

- 地面平面接近水平，不再把距离变化解释成高度变化；
- 机器人移动后，新点云能与旧地图在同一刚体坐标系中融合；
- 机器人转向时，局部采样网格可通过 `odom_level -> torso_link` 的 yaw 正确转向；
- 箱子和台阶的距离不会因为平面倾斜产生明显前后偏移；
- 策略输入不再因为机器人朝向变化而出现大面积基准漂移。

### 6.3 顶面过滤改善竖直箱体边缘

单高程地图每个 XY 格只能保存一个高度。竖直箱体侧壁若保留了多个中间高度，会被融合成斜坡。当前点云过滤增加了顶面保留：

```bash
_top_surface_filter_enabled:=true
_top_surface_resolution:=0.10
_top_surface_keep_margin:=0.020
```

每个 `0.10 m` XY 单元只保留距最高点 `2 cm` 内的点，尽量删除箱体侧壁中间高度，使箱体更接近“地面直接跳到顶面”。

这个改动解决的是障碍几何形状，不负责地图调平。

## 7. 平地为何仍不一定直接等于 `0.3285`

`grid_map_to_height_array.py` 输出给策略的不是地图绝对 Z，而是：

```text
raw = torso_z - sample_z - height_offset
output = raw - fixed_height_bias
```

当前参数为：

```xml
<param name="height_offset" value="0.5" />
<param name="normalization_mode" value="fixed" />
<param name="fixed_height_bias" value="1.020" />
<param name="flat_value" value="0.3285" />
```

因此需要区分：

- `odom_level`：修正平面斜率，使不同 XY 位置的真实平地高度一致；
- `fixed_height_bias`：修正策略高度定义的整体零点，使平地输出接近训练值 `0.3285`。

如果整片有效平地都稳定在同一个值，例如全部约 `0.288`，这是整体零点偏差，可以调整 `fixed_height_bias`。如果数值随 X、Y 或机器人运动方向持续变化，则仍是坐标或平面斜率问题，不能靠 bias 修复。

不建议在含障碍场景中使用每帧动态中位数归一化，因为障碍占比变化会移动整张地图的零点，甚至削弱真实台阶高度。固定 bias 在标定完成后更稳定。

## 8. 当前参数的职责边界

| 参数或机制 | 解决的问题 | 不能解决的问题 |
|---|---|---|
| FAST-LIO `odom -> mid360_link` | 正确表达雷达动态位姿 | 不保证 `odom` 天然水平 |
| 启动自动调平 | 每次启动测量实际地面倾角 | 不能识别启动后机械外参变化 |
| 固定 `odom_level -> odom` | 保证所有帧使用同一刚体变换 | 不能修复 FAST-LIO 长期漂移 |
| `fixed_height_bias` | 修正策略输入整体高度零点 | 不能修正地图斜率 |
| 顶面过滤 | 减少竖直侧壁形成斜坡 | 不能恢复雷达完全未观测到的顶面 |
| 最近邻采样 | 避免双线性插值人为生成坡面 | 不能消除上游地图中已有的坡面 |

## 9. 启动和验证流程

### 9.1 启动前

1. 将机器人放在平地并进入实际建图时使用的稳定姿态。
2. 保证 MID360 不再发生机械转动。
3. 保证前方标定区域没有箱子、楼梯或人员遮挡。
4. 启动 `./tools/start_real_mapping_docker.sh` 后，在自动标定结束前不要移动机器人。

### 9.2 检查自动标定

```bash
rosparam get /pointcloud_filter/auto_level_status
rosparam get /pointcloud_filter/level_correction_roll_applied
rosparam get /pointcloud_filter/level_correction_pitch_applied
```

正常状态应为：

```text
calibrated
```

若为 `fallback`，说明有效平地样本不足或拟合质量不合格，本次地图不应直接用于真机跨障碍测试。

### 9.3 检查 TF 和话题

```bash
rosrun tf tf_echo odom mid360_link
rosrun tf tf_echo odom_level odom
rosrun tf tf_echo odom_level torso_link

rostopic echo -n 1 /cloud_registered/filtered | grep frame_id
rostopic hz /cloud_registered/filtered
rostopic hz /odom_pose
```

期望结果：

- `odom -> mid360_link` 连通且动态更新；
- `odom_level -> odom` 存在且整次运行不变化；
- `odom_level -> torso_link` 连通；
- 过滤点云的 `frame_id` 是 `odom_level`；
- `/cloud_registered/filtered` 和 `/odom_pose` 均持续发布。

### 9.4 检查地面倾角

```bash
python3 /home/zy/G1/check_ground_tilt.py \
  _topic:=/cloud_registered/filtered \
  _target_frame:=odom_level \
  _origin_frame:=mid360_link \
  _z_max:=-0.3 \
  _min_cells:=40
```

必须确认日志写的是：

```text
Ground tilt in odom_level
```

不要用 `_target_frame:=odom` 验证调平结果，否则会重新在原始倾斜坐标系中测量。静止平地上大部分结果应接近 `0 deg`；偶发少量异常帧应结合 `rms` 和 `cells` 判断。

### 9.5 检查运动后是否仍水平

1. 静止时记录一次地面倾角和高度数组。
2. 机器人直行、转向后回到平地。
3. 再次运行相同倾角检查命令。
4. 比较机器人前后左右有效平地点是否仍处于相近基准。

如果运动后 `odom_level -> odom` 本身发生变化，说明不符合固定变换设计；如果该 TF 不变但地图仍逐渐倾斜，应继续检查 FAST-LIO 位姿漂移、雷达机械松动和时间同步。

## 10. 已知限制和后续风险

### 10.1 雷达相对机身运动

当前 `mid360_link -> torso_link` 是静态外参。如果机器人头部或雷达安装支架在运行中真的转动，TF 树并不知道这个变化。此时会出现：

- 点云与机身姿态不一致；
- 高程地图再次倾斜或错位；
- 固定调平只能保持启动坐标，不能补偿机械关节运动。

彻底解决需要发布真实的动态关节状态或动态 `torso_link <-> mid360_link` TF。没有关节编码器姿态时，只能机械固定雷达并避免运行中移动。

### 10.2 FAST-LIO 长期漂移

`odom_level` 是在 FAST-LIO `odom` 上施加一次固定旋转，不会消除 FAST-LIO 自身长期姿态漂移。若长距离运动后地面重新倾斜，需要检查 IMU 标定、时间同步、雷达运动补偿和 FAST-LIO 状态估计，而不是继续修改 `fixed_height_bias`。

### 10.3 单高程地图的几何限制

`elevation_mapping` 每个 XY 格只能表达一个表面高度，无法完整表达垂直墙面的多层高度。顶面过滤可以减轻箱体边缘斜坡，但边缘仍可能保留一个地图格的过渡，不能要求数学意义上的无限陡直边。

## 11. 最终结论

本次改动解决问题的关键不是单独增加一个角度补偿，而是让整条链路共享同一套、时间上不变化的坐标几何：

1. FAST-LIO 正确发布 `odom -> mid360_link`；
2. 静态外参只连接 `mid360_link -> torso_link`；
3. 启动时从真实平地估计 roll/pitch；
4. 围绕启动原点生成固定刚体变换；
5. 发布对应的 `odom_level -> odom`；
6. 点云、机器人 pose、高程地图和采样网格统一使用 `odom_level`；
7. 最后仅用固定高度 bias 对齐策略训练时的 `0.3285` 零点。

因此，地图不再倾斜和运动后平地高度更一致，主要来自固定 `odom_level` 坐标变换；策略平地基准对齐来自 `fixed_height_bias`；箱体边缘更接近台阶来自顶面过滤。这三类修改职责不同，排查时不能混为一体。

**项目中较难的问题**

1. **FAST-LIO、雷达、机体和高程图的坐标语义统一**  
   `/odom` 的位姿描述的是 `mid360_link`，但 elevation_mapping 需要的是 `torso_link`。同时还要保证 TF 发布方向、点云 `frame_id` 和 `/odom_pose` 含义一致。任何一处父子关系或逆变换错误，都会表现为障碍物距离错误、地图倾斜或机器人转向后采样方向错误。

2. **区分“雷达安装倾角”和“FAST-LIO 初始化后的世界系倾斜”**  
   雷达本身约有固定安装倾角，但 `/cloud_registered` 已经经过 FAST-LIO 位姿变换。不能简单把机械安装角再减一次，否则容易重复补偿。真正要测量的是平地在 `odom` 中的残余斜率。

3. **解决每次启动倾斜角不同的问题**  
   FAST-LIO 根据启动时 IMU、雷达姿态和重力估计建立 `odom`。机器人初始姿态不同，平地在 `odom` 中的 pitch/roll 就可能不同，因此单一手工角度不能适应每次启动。

4. **解决机器人移动后平地高度随位置变化**  
   旧处理围绕雷达当前位置 `o(t)` 旋转：
   \[
   p'=R[p-o(t)]+o(t)=Rp+(I-R)o(t)
   \]
   因为 `o(t)` 随机器人移动，附加平移 `(I-R)o(t)` 也不断改变。结果就是同一平地在地图前后区域出现不同高度。

5. **处理竖直箱体被融合成斜坡**  
   箱子侧壁、顶面和地面落入相邻栅格后，elevation_mapping 的融合和后续采样可能产生连续中间高度，使垂直台阶变成坡面。这需要顶面点筛选、合理分辨率以及避免跨边缘插值共同处理。

6. **保持训练和部署输入语义一致**  
   策略要求固定的 `11×17=187` 个机器人局部采样点、固定展平顺序和接近 `0.3285` 的平地基线。地图看起来正确，不代表策略输入的坐标、符号、有效性和归一化一定正确。

**现在是怎么调平的**

最开始确实是纯手工调参。流程是：

1. 使用 `check_ground_tilt.py` 在平地拟合：
   \[
   z=ax+by+c
   \]
2. 根据 `a`、`b` 得到地面 pitch 和 roll。
3. 手工修改：
   ```bash
   _level_correction_roll:=...
   _level_correction_pitch:=...
   ```
4. 重启后再次测量，逐步从约 `13.9°` 调到 `10°`、`8°`、`5°`、`5.8°` 等。

这种方法只能适配某一次启动状态。后来改成了**启动自动调平并冻结**：

1. FAST-LIO 启动后先等待约 3 秒稳定。
2. 机器人保持静止并位于已知平地上。
3. `pc_filter.py` 连续收集多帧平地点云。
4. 每帧鲁棒拟合地面，拒绝点数不足、残差过大或角度异常的数据。
5. 对有效结果取中位数，例如日志：
   ```text
   samples=57 roll=-3.024deg pitch=8.447deg median_rms=0.0028m
   ```
6. 计算一次固定校正旋转 `R`，并记录启动时雷达原点 `o0`。
7. 整次运行都使用：
   \[
   p_{\text{level}}=R[p_{\text{odom}}-o_0]+o_0
   \]
8. 同时发布固定的：
   ```text
   odom_level -> odom
   ```
   使过滤点云、TF、机器人位姿和 elevation_mapping 使用同一套坐标关系。

所以当前方法不是持续根据地面修改角度，也不是机器人走到台阶后继续把台阶误认为地面。它只在启动平地阶段标定一次，随后固定。

**效果判断**

自动标定后测得的过滤点云大多在：

```text
pitch ≈ -0.35° 到 +0.8°
roll  ≈ -0.45° 到 +0.3°
```

相比原始约 `8°～11°` 的倾斜已经接近水平。它解决的是坐标平面倾斜；`fixed_height_bias` 只负责把整体高度基线移到训练期的 `0.3285`，两者不能互相替代。

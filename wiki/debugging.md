# 调试手册

## 一键健康检查

```bash
/home/moki/orbslam_docker.sh health
```

它检查：

- RGB、深度和 ORB 输出是否有消息
- 各话题频率
- RGB/深度时间戳差
- ORB 输出延迟
- CameraInfo 与 ORB 配置
- `Camera.RGB` 与图像编码
- 深度编码与 `DepthMapFactor`
- 点云是否有限、非零、米级
- Marker 时间戳
- `world -> orb_camera` TF

## 分层排查

### 1. ROS Master

```bash
ss -lnt | grep 11311
rosnode list
```

### 2. 相机

```bash
rostopic hz /camera/rgb/image_raw
rostopic hz /camera/depth_registered/image_raw
rostopic echo -n 1 /camera/depth_registered/image_raw/encoding
```

期望 RGB 和深度约 30 Hz，深度编码为 `32FC1`。
只有深度、没有 RGB 时，RGB-D 同步回调不会执行。

### 3. 同步

RGB 和深度不仅要有数据，还要能按时间戳配对。当前实测平均差约
0.022 秒。

### 4. ORB 初始化

日志应出现：

```text
Vocabulary loaded!
First KF:0
New Map created with ... points
```

未创建地图时检查场景纹理、运动模糊、深度有效区域、内参与深度单位。

### 5. ROS 输出

```bash
rostopic hz /orb_slam3/camera_pose
rostopic hz /orb_slam3/all_points
```

若核心日志显示地图已创建但无话题，检查 `src/common.cc`。

### 6. RViz

确认：

- `Fixed Frame = world`
- `Color Transformer = FlatColor`
- 点大小至少 `0.02 m`
- RViz Status 无 TF 或 channel 错误

## 延迟不断增加

相机约 30 Hz，而 ORB 处理较慢时，大队列会积压旧帧。

实时策略：

```cpp
subscriber queue = 1
synchronizer queue = 5
```

本次实测：

```text
修复前约 3.5 s
修复后约 0.12 s
```

## 点云尺度错误

若真实 3 米物体显示为 `0.003 m`，说明深度多除了一次 1000。

```bash
rostopic echo -n 1 /camera/depth_registered/image_raw/encoding
grep DepthMapFactor \
  /home/orbslam3_ws/src/orb_slam3_ros/config/AstraS_RGBD.yaml
```

## USB 带宽

```bash
lsusb -t
```

Astra S 最好与 USB Wi-Fi 分属不同控制器。RGB 和深度原始数据已接近
USB 2.0 的实际吞吐边界。

## 重新编译

```bash
docker exec -it wheeltec_noetic bash
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH=/home/orbslam3_ws/src:/home/wheeltec_robot/src:/opt/ros/noetic/share
export CMAKE_PREFIX_PATH=/home/orbslam3_ws/devel:/home/wheeltec_robot/devel:/opt/ros/noetic
cd /home/orbslam3_ws
catkin build orb_slam3_ros -j2
```

然后：

```bash
exit
/home/moki/orbslam_docker.sh restart
```

## 修改配置的纪律

1. 先备份。
2. 一次只改一个概念。
3. 记录修改前后的频率、延迟、点数和尺度。
4. 用健康检查证明修改生效。
5. 确认配置键确实被当前解析器读取。


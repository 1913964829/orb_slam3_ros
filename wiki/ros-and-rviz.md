# ROS 话题与 RViz

## 输入话题

| 话题 | 类型 | 含义 |
|---|---|---|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | `rgb8` 彩色图 |
| `/camera/depth_registered/image_raw` | `sensor_msgs/Image` | 对齐 RGB 的 `32FC1` 米制深度 |
| `/camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | RGB 内参 |

## ORB 输出话题

| 话题 | 类型 | 含义 |
|---|---|---|
| `/orb_slam3/tracking_image` | `sensor_msgs/Image` | 特征和跟踪状态叠加图 |
| `/orb_slam3/camera_pose` | `geometry_msgs/PoseStamped` | 光学相机在 `world` 中的位姿 |
| `/orb_slam3/tracked_points` | `sensor_msgs/PointCloud2` | 当前帧跟踪的三维地图点 |
| `/orb_slam3/all_points` | `sensor_msgs/PointCloud2` | 当前地图全部有效稀疏点 |
| `/orb_slam3/kf_markers` | `visualization_msgs/Marker` | 关键帧位置 |
| `/tf` | `tf2_msgs/TFMessage` | `world -> orb_camera` |

`tracked_key_points` 保存二维像素坐标，不是米制三维点，不建议作为 RViz
三维地图显示。

## 远程虚拟机环境

```bash
export ROS_MASTER_URI=http://192.168.2.112:11311
export ROS_IP=<虚拟机自己的192.168.2.x地址>

rosnode list
rostopic list | grep orb_slam3
```

## 推荐 RViz 配置

配置文件：

```text
config/astra_orbslam.rviz
```

关键设置：

```text
Fixed Frame: world
all_points Color Transformer: FlatColor
all_points Size: 0.025 m
tracked_points Color Transformer: FlatColor
```

点云只有 `x/y/z`，没有 `intensity`。若选 Intensity 着色，RViz 可能报告
缺少 channel 或无法正确显示。

## 网络带宽

原始 640x480 RGB 和深度数据很大。平时优先看：

```text
/orb_slam3/tracking_image/compressed
```

避免同时远程订阅多个 raw 图像。

## 常用命令

```bash
rostopic hz /camera/rgb/image_raw
rostopic hz /camera/depth_registered/image_raw
rostopic hz /orb_slam3/all_points
rostopic delay /orb_slam3/camera_pose
rostopic info /orb_slam3/all_points
rosrun tf tf_echo world orb_camera
```


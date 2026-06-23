# 系统架构

## 数据流

```mermaid
flowchart LR
    USB["Astra S USB"] --> DRIVER["astra_camera nodelet"]
    DRIVER --> RGB["/camera/rgb/image_raw<br/>rgb8 640x480"]
    DRIVER --> DEPTH["/camera/depth_registered/image_raw<br/>32FC1 meters"]
    RGB --> SYNC["ApproximateTime synchronizer"]
    DEPTH --> SYNC
    SYNC --> ROSRGBD["src/ros_rgbd.cc"]
    ROSRGBD --> TRACK["ORB_SLAM3::System::TrackRGBD"]
    TRACK --> FRONT["Tracking"]
    FRONT --> LOCAL["LocalMapping"]
    FRONT --> LOOP["LoopClosing"]
    LOCAL --> ATLAS["Atlas / Map / KeyFrame / MapPoint"]
    LOOP --> ATLAS
    ATLAS --> ROSPUB["src/common.cc"]
    ROSPUB --> CLOUD["/orb_slam3/all_points"]
    ROSPUB --> POSE["/orb_slam3/camera_pose"]
    ROSPUB --> IMAGE["/orb_slam3/tracking_image"]
    ROSPUB --> TF["TF: world -> orb_camera"]
```

## 启动层次

`/home/start_camera_orbslam.sh` 负责：

1. 加载 ROS 环境。
2. 自动检测 `wlan0` 地址。
3. 设置 `ROS_IP` 和 `ROS_MASTER_URI`。
4. 检查三个相机话题是否已有发布者。
5. 相机已运行时只启动 ORB-SLAM3。
6. 相机未运行时通过 launch 同时启动 Astra S。

`camera_orbslam.launch` 负责：

- 可选包含 `astra_camera/launch/astra.launch`
- 启动 `orb_slam3_ros/ros_rgbd`
- remap RGB 与注册深度话题
- 指定词典、相机配置和 TF frame

## 坐标系

ORB-SLAM3 初始化时以初始相机位置建立 `world`。地图点和
`camera_pose` 都相对于它。

ORB 图像算法使用光学坐标：

- X：图像右方
- Y：图像下方
- Z：镜头前方

ROS 的 `camera_link` 通常使用机体坐标：

- X：前方
- Y：左方
- Z：上方

因此审计后的 launch 使用独立的 `orb_camera`：

```text
world -> orb_camera
```

相机驱动的 `camera_link` 静态 TF 树保持不变，两套语义不再混淆。

## 这不是 2D 栅格地图

ORB-SLAM3 输出稀疏三维特征地图，不直接输出
`nav_msgs/OccupancyGrid`。若以后需要 2D 栅格，必须增加独立的投影或
建图模块，不能把 `all_points` 当作完整障碍物表面。


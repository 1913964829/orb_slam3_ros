# 代码导读

## 顶层目录

```text
orb_slam3_ros/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── camera_orbslam.launch
├── config/
│   ├── AstraS_RGBD.yaml
│   └── astra_orbslam.rviz
├── src/
│   ├── ros_rgbd.cc
│   └── common.cc
├── include/
│   └── common.h
├── srv/
│   └── SaveMap.srv
├── tools/
│   └── orbslam_health_check.py
├── wiki/
└── orb_slam3/
    ├── Vocabulary/
    ├── include/
    ├── src/
    └── Thirdparty/
```

## ROS 包装层

### `src/ros_rgbd.cc`

RGB-D ROS 节点入口：

1. 读取词典和相机配置路径。
2. 创建 `ORB_SLAM3::System`。
3. 订阅 RGB 与注册深度。
4. 用 `ApproximateTime` 配对时间戳。
5. 在回调中执行 `TrackRGBD()`。
6. 调用 `publish_topics()` 输出 ROS 消息。

关键函数：

```cpp
ImageGrabber::GrabRGBD(...)
```

实时系统让订阅队列保持为 1。算法慢于相机时丢弃旧帧，避免带着数秒延迟
处理历史画面。

### `src/common.cc`

各传感器模式共用的 ROS 输出层，负责：

- `/orb_slam3/camera_pose`
- `/orb_slam3/tracking_image`
- `/orb_slam3/tracked_points`
- `/orb_slam3/all_points`
- `/orb_slam3/kf_markers`
- TF
- 保存地图与轨迹服务

若 ORB 核心已建图，但 ROS 话题异常，优先看这里。

## ORB-SLAM3 核心

### `System.cc / System.h`

系统门面。创建和管理 Tracking、LocalMapping、LoopClosing 等线程，提供
`TrackRGBD()`、保存地图和查询地图点接口。

### `Tracking.cc / Tracking.h`

前端跟踪：

- RGB 转灰度
- 深度单位转换
- ORB 特征提取
- 帧间或局部地图匹配
- 位姿估计
- 判断是否插入关键帧

深度缩放在 `Tracking::GrabImageRGBD()`。
旧格式配置读取在 `Tracking::ParseCamParamFile()`。

### `Frame.cc`

表示一帧图像和特征。RGB-D 根据特征位置的深度恢复三维点。

### `ORBextractor.cc`

图像金字塔、FAST 角点和 ORB 描述子。特征数量与阈值调试主要看这里和
`ORBextractor.*`。

### `ORBmatcher.cc`

帧间、地图点、关键帧和回环候选之间的描述子匹配。

### `LocalMapping.cc`

局部建图线程：

- 处理新关键帧
- 生成和剔除地图点
- 局部 Bundle Adjustment

### `LoopClosing.cc`

闭环检测与地图合并：

- 用词袋查找相似地点
- 估计 Sim3
- 修正累计漂移

### `Atlas.cc / Map.cc`

Atlas 可以包含多个 Map。Map 保存关键帧和地图点集合。

### `KeyFrame.cc`

关键帧数据、共视图关系、位姿和地图点关联。

### `MapPoint.cc`

稀疏三维地图点。`all_points` 最终来自这些对象的 `GetWorldPos()`。

### `Optimizer.cc`

调用 g2o 做位姿优化、局部 BA、全局 BA 和图优化，通常是 CPU 开销最大的
区域之一。

### `FrameDrawer.cc`

生成 `/orb_slam3/tracking_image` 所见的跟踪图。

### `Viewer.cc / MapDrawer.cc`

Pangolin 本机显示。本项目 `enable_pangolin=false`，远程显示由 ROS 和
RViz 完成。

## 第三方库

- `DBoW2`：词袋与地点识别。
- `g2o`：图优化。
- `Sophus`：SE3/Sim3 李群。
- `Pangolin`：官方本机可视化窗口。
- `OpenCV`：图像处理和特征数据。


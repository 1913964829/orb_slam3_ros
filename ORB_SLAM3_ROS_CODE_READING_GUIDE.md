# Astra S + ORB-SLAM3 ROS 代码阅读与调试教程

> 适用工程：`orb_slam3_ros`  
> 运行环境：ROS Noetic、Docker `wheeltec_noetic`、Astra S RGB-D  
> 当前主机：`moki@192.168.2.112`  
> 目标：不仅会启动程序，还能沿着一帧图像读懂 ROS 与 ORB-SLAM3 的完整代码路径。

---

## 1. 先建立整套系统的心智模型

这套程序可分成四层：

```text
┌─────────────────────────────────────────────────────────────┐
│ 第 1 层：Linux / Docker / Shell                             │
│ SSH、docker exec、环境变量、后台运行、日志重定向            │
├─────────────────────────────────────────────────────────────┤
│ 第 2 层：ROS 通信层                                         │
│ rosmaster、node、topic、message、service、TF、launch         │
├─────────────────────────────────────────────────────────────┤
│ 第 3 层：orb_slam3_ros 包装层                               │
│ ros_rgbd.cc、common.cc、cv_bridge、message_filters          │
├─────────────────────────────────────────────────────────────┤
│ 第 4 层：ORB-SLAM3 算法核心                                 │
│ System、Tracking、LocalMapping、LoopClosing、Atlas、Map      │
└─────────────────────────────────────────────────────────────┘
```

一帧数据的主路径：

```mermaid
flowchart LR
    A["Astra S"] --> B["astra_camera"]
    B --> C["RGB topic"]
    B --> D["registered depth topic"]
    C --> E["message_filters"]
    D --> E
    E --> F["ImageGrabber::GrabRGBD"]
    F --> G["cv_bridge"]
    G --> H["System::TrackRGBD"]
    H --> I["Tracking::GrabImageRGBD"]
    I --> J["Frame + ORB features + depth"]
    J --> K["Tracking::Track"]
    K --> L["LocalMapping"]
    K --> M["LoopClosing"]
    L --> N["Atlas / Map / KeyFrame / MapPoint"]
    M --> N
    N --> O["common.cc"]
    O --> P["pose / TF / point clouds / markers"]
```

阅读代码时始终问自己：

1. 当前代码属于哪一层？
2. 输入数据是什么类型？
3. 数据从哪里来？
4. 输出交给谁？
5. 当前函数运行在哪个线程？
6. 数据单位和坐标系是什么？

---

## 2. 工程目录总览

宿主机源码：

```text
/home/moki/orbslam3_ws_from_docker/src/orb_slam3_ros
```

容器内实际编译源码：

```text
/home/orbslam3_ws/src/orb_slam3_ros
```

核心目录：

```text
orb_slam3_ros/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── camera_orbslam.launch
├── config/
│   ├── AstraS_RGBD.yaml
│   └── astra_orbslam.rviz
├── include/
│   └── common.h
├── src/
│   ├── ros_rgbd.cc
│   └── common.cc
├── srv/
│   └── SaveMap.srv
├── tools/
│   └── orbslam_health_check.py
└── orb_slam3/
    ├── Vocabulary/
    │   └── ORBvoc.txt.bin
    ├── include/
    ├── src/
    ├── Thirdparty/
    │   ├── DBoW2/
    │   ├── g2o/
    │   └── Sophus/
    └── Examples/
```

先记住：

- 外层 `src/` 是 ROS 包装代码。
- 内层 `orb_slam3/src/` 是 SLAM 算法核心。
- `launch/` 决定启动哪些节点以及参数如何传入。
- `config/` 决定相机模型和 ORB 参数。
- `CMakeLists.txt` 决定哪些 `.cc` 被编译成哪个库或程序。
- `package.xml` 描述 ROS 包及其依赖。

---

## 3. ROS 基础：读这套代码前必须理解的概念

### 3.1 ROS Master

ROS 1 中，节点需要通过 ROS Master 找到彼此。

本机设置：

```bash
export ROS_MASTER_URI=http://192.168.2.112:11311
```

ROS Master 不转发全部图像数据。它主要负责“登记和介绍”：

1. 相机节点告诉 Master：我发布 `/camera/rgb/image_raw`。
2. ORB 节点告诉 Master：我订阅 `/camera/rgb/image_raw`。
3. Master 把双方地址告诉彼此。
4. 相机节点和 ORB 节点建立直接 TCPROS 连接。

因此：

- `rosnode list` 能工作，说明能访问 Master。
- 能看到话题名称，不代表图像一定在流动。
- 还要用 `rostopic hz` 检查消息是否持续到达。

### 3.2 Node

Node 是一个 ROS 进程中的通信身份。

当前主要节点：

```text
/camera/camera_nodelet_manager
/camera/driver
/orb_slam3
/rosout
```

查看：

```bash
rosnode list
rosnode info /orb_slam3
```

`rosnode info` 会显示：

- Publications：该节点发布什么。
- Subscriptions：该节点订阅什么。
- Services：该节点提供什么服务。
- Connections：TCPROS 实际连接。

### 3.3 Topic

Topic 是持续的数据流，适合图像、点云、位姿。

例如：

```text
/camera/rgb/image_raw
```

类型：

```text
sensor_msgs/Image
```

一个 topic 名称只能对应一种消息类型。

常用命令：

```bash
rostopic list
rostopic type /camera/rgb/image_raw
rostopic info /camera/rgb/image_raw
rostopic hz /camera/rgb/image_raw
rostopic echo -n 1 /orb_slam3/camera_pose
```

### 3.4 Message

Message 是 topic 上传输的数据结构。

例如 `sensor_msgs/Image` 包含：

```text
header.stamp
header.frame_id
height
width
encoding
step
data[]
```

本项目最重要的消息：

| 消息类型 | 用途 |
|---|---|
| `sensor_msgs/Image` | RGB、深度、跟踪图 |
| `sensor_msgs/CameraInfo` | 相机内参 |
| `sensor_msgs/PointCloud2` | 地图点 |
| `geometry_msgs/PoseStamped` | 相机位姿 |
| `visualization_msgs/Marker` | 关键帧可视化 |
| `tf2_msgs/TFMessage` | 坐标变换 |

### 3.5 Publisher 和 Subscriber

发布者：

```cpp
ros::Publisher pose_pub;

pose_pub = node_handler.advertise<geometry_msgs::PoseStamped>(
    "/some_topic", 1);

pose_pub.publish(pose_msg);
```

订阅者：

```cpp
ros::Subscriber sub = node_handler.subscribe(
    "/some_topic", 1, callback);
```

本项目图像使用 `message_filters::Subscriber`，因为 RGB 和深度必须配对。

### 3.6 Callback

Callback 是消息到来时执行的函数。

本项目关键回调：

```cpp
ImageGrabber::GrabRGBD(...)
```

只有 RGB 与深度被同步器配成一对，才会调用它。

所以出现以下情况时 ORB 不会处理新帧：

- RGB 停止。
- 深度停止。
- 两路时间戳相差太大。
- 同步器队列配置不合理。

### 3.7 Service

Service 是一次请求、一次响应，适合保存地图等命令。

本项目：

```text
/orb_slam3/save_map
/orb_slam3/save_traj
```

它们由 `SaveMap.srv` 生成 C++ 类型，并在 `common.cc` 注册。

Topic 和 Service 的区别：

| Topic | Service |
|---|---|
| 持续数据流 | 一次请求响应 |
| 发布者不等待 | 客户端等待结果 |
| 适合图像、位姿 | 适合保存、重置、查询 |

### 3.8 Parameter

Parameter 是 ROS 参数服务器上的配置值。

launch 中：

```xml
<param name="world_frame_id" value="world" />
```

C++ 中：

```cpp
node_handler.param<std::string>(
    node_name + "/world_frame_id",
    world_frame_id,
    "map");
```

第三个参数是读取结果，第四个参数是默认值。

查看：

```bash
rosparam get /orb_slam3/world_frame_id
rosparam get /orb_slam3/settings_file
```

### 3.9 TF

TF 表示坐标系之间随时间变化的变换。

本项目发布：

```text
world -> orb_camera
```

查看：

```bash
rosrun tf tf_echo world orb_camera
```

`world` 是 ORB-SLAM 初始化时建立的局部世界坐标。

`orb_camera` 使用相机光学坐标语义：

```text
X 向右
Y 向下
Z 向前
```

它故意不叫 `camera_link`，因为 ROS 常见 `camera_link` 是：

```text
X 向前
Y 向左
Z 向上
```

### 3.10 Nodelet

Astra 驱动大量使用 nodelet。

普通 ROS 节点跨进程传输大图像时需要序列化和复制。Nodelet 把多个处理模块
加载到同一进程，允许图像在进程内共享，减少复制。

你会看到：

```text
nodelet manager
nodelet load astra_camera/AstraDriverNodelet
nodelet load image_proc/rectify
nodelet load depth_image_proc/convert_metric
```

它们可能是多个 ROS node 名称，但实际处在同一个 manager 进程中。

---

## 4. 从 Shell 到 ROS：程序是怎样启动的

推荐入口：

```bash
/home/moki/orbslam_docker.sh start
```

它最终执行：

```bash
docker exec -d wheeltec_noetic bash -lc \
  'exec /home/start_camera_orbslam.sh > /tmp/camera_orbslam.log 2>&1'
```

解释：

```text
docker exec     在已运行容器内执行命令
-d              detached，后台执行
bash -lc        使用 Bash 解释完整命令
exec            让脚本进程替代当前 Bash 子进程
> log           标准输出写入日志
2>&1            标准错误也写入同一日志
```

查看日志：

```bash
/home/moki/orbslam_docker.sh logs
```

本质是：

```bash
docker exec -it wheeltec_noetic \
  tail -n 100 -f /tmp/camera_orbslam.log
```

启动脚本完成这些工作：

```text
source ROS 环境
    ↓
设置 ROS_PACKAGE_PATH / CMAKE_PREFIX_PATH / LD_LIBRARY_PATH
    ↓
读取 wlan0 地址
    ↓
设置 ROS_IP 和 ROS_MASTER_URI
    ↓
检查现有相机 topic 是否有 publisher
    ↓
决定 start_camera=true 或 false
    ↓
roslaunch orb_slam3_ros camera_orbslam.launch
```

### 为什么要 source 环境？

```bash
source /opt/ros/noetic/setup.bash
```

它设置：

- ROS 命令路径。
- Python 包路径。
- ROS 包搜索路径。
- CMake 包搜索路径。

工作空间还需要：

```text
/home/orbslam3_ws/devel
/home/wheeltec_robot/devel
```

如果环境没加载，常见错误：

```text
roslaunch: command not found
package 'orb_slam3_ros' not found
libxxx.so: cannot open shared object file
No module named rospy
```

---

## 5. 读 `camera_orbslam.launch`

文件：

```text
launch/camera_orbslam.launch
```

### 5.1 `<arg>` 是 launch 参数

```xml
<arg name="start_camera" default="false" />
```

默认不启动相机，但 Shell 脚本会根据现有话题传入：

```bash
start_camera:=true
```

launch 参数不是 ROS parameter。它是 XML 展开时使用的变量。

引用：

```xml
$(arg start_camera)
```

### 5.2 条件包含相机 launch

```xml
<include if="$(arg start_camera)"
         file="$(find astra_camera)/launch/astra.launch">
```

含义：

- `start_camera=true`：展开 Astra 驱动 launch。
- `start_camera=false`：假设外部已有相机节点，只启动 ORB。

这让同一个 launch 可以用于两种场景。

### 5.3 启动 ORB ROS 节点

```xml
<node name="orb_slam3"
      pkg="orb_slam3_ros"
      type="ros_rgbd"
      output="screen"
      required="true">
```

解释：

| 字段 | 含义 |
|---|---|
| `name` | ROS 节点名 `/orb_slam3` |
| `pkg` | 可执行文件属于哪个 ROS 包 |
| `type` | 实际可执行文件名 |
| `output="screen"` | 输出进入 roslaunch 控制台 |
| `required="true"` | ORB 节点退出时，整个 launch 结束 |

### 5.4 remap

```xml
<remap from="/camera/rgb/image_raw"
       to="$(arg rgb_topic)" />
```

源码可以固定订阅一个规范名称，而 launch 把它改到实际设备话题。

若换相机，只需：

```bash
roslaunch ... rgb_topic:=/other/rgb depth_topic:=/other/depth
```

不需要修改 C++。

### 5.5 把参数放入节点私有命名空间

```xml
<param name="voc_file" value="..." />
```

因为 `<param>` 位于 `<node>` 内，实际参数名是：

```text
/orb_slam3/voc_file
```

这正是 `ros_rgbd.cc` 使用 `node_name + "/voc_file"` 读取的值。

---

## 6. 读 `CMakeLists.txt`：源码是怎样变成程序的

### 6.1 查找依赖

```cmake
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  geometry_msgs
  sensor_msgs
  visualization_msgs
  message_filters
  roscpp
  tf
)
```

这些名字对应源码中的头文件和库。

例子：

```text
cv_bridge             cv_bridge/cv_bridge.h
message_filters       message_filters/subscriber.h
sensor_msgs           sensor_msgs/Image.h、PointCloud2.h
visualization_msgs    visualization_msgs/Marker.h
tf                    tf/transform_broadcaster.h
```

### 6.2 生成 Service 类型

```cmake
add_service_files(FILES SaveMap.srv)
generate_messages(DEPENDENCIES std_msgs)
```

构建时会生成：

```cpp
#include <orb_slam3_ros/SaveMap.h>
```

所以这个头文件不在源码仓库中手写，而在 `devel/` 中自动生成。

### 6.3 编译 ORB-SLAM3 核心库

```cmake
add_library(${PROJECT_NAME} SHARED
  orb_slam3/src/System.cc
  orb_slam3/src/Tracking.cc
  ...
)
```

生成共享库：

```text
liborb_slam3_ros.so
```

该库包含算法核心，但它本身不是 ROS 节点。

### 6.4 编译 ROS 节点

```cmake
add_executable(ros_rgbd
  src/ros_rgbd.cc
  src/common.cc
)

target_link_libraries(ros_rgbd
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
```

这表示：

```text
ros_rgbd.cc
common.cc
    ↓ 编译
ros_rgbd 可执行文件
    ↓ 链接
liborb_slam3_ros.so + ROS 库
```

运行文件位于：

```text
/home/orbslam3_ws/devel/lib/orb_slam3_ros/ros_rgbd
```

### 6.5 为什么修改核心代码后必须重编译？

C++ 运行的是编译后的二进制，不是 `.cc` 文本。

修改：

```text
src/ros_rgbd.cc
```

必须执行：

```bash
cd /home/orbslam3_ws
catkin build orb_slam3_ros -j2
```

修改 launch 或 YAML 通常不需要编译，只需重启。

---

## 7. 逐行阅读 `src/ros_rgbd.cc`

这是最适合开始阅读的文件。

### 7.1 引入公共声明

```cpp
#include "common.h"
```

`common.h` 同时引入：

- ROS。
- OpenCV。
- cv_bridge。
- message_filters。
- ORB-SLAM3 `System.h`。
- 公共发布函数声明。

### 7.2 `ImageGrabber` 类

```cpp
class ImageGrabber
{
public:
    void GrabRGBD(
        const sensor_msgs::ImageConstPtr& msgRGB,
        const sensor_msgs::ImageConstPtr& msgD);
};
```

这个类很薄，只负责把 ROS 图像送入 ORB-SLAM3。

参数类型：

```cpp
sensor_msgs::ImageConstPtr
```

它是 ROS 图像消息的共享只读指针：

- 避免复制整张图像消息。
- 回调不能修改原始消息。
- 引用计数结束后自动释放。

### 7.3 初始化 ROS 节点

```cpp
ros::init(argc, argv, "RGBD");
```

源码默认节点名是 `RGBD`，但 launch 的：

```xml
name="orb_slam3"
```

会通过 ROS 重映射把最终名字改成 `/orb_slam3`。

### 7.4 `NodeHandle`

```cpp
ros::NodeHandle node_handler;
```

它是 roscpp 访问 ROS 的主要入口：

- 读取参数。
- 创建 publisher。
- 创建 subscriber。
- 注册 service。

### 7.5 `ImageTransport`

```cpp
image_transport::ImageTransport image_transport(node_handler);
```

它专门处理图像 topic，并支持不同传输插件：

```text
raw
compressed
theora
```

因此发布 `/orb_slam3/tracking_image` 后，还能出现：

```text
/orb_slam3/tracking_image/compressed
```

### 7.6 读取词典和配置

```cpp
node_handler.param<std::string>(
    node_name + "/voc_file",
    voc_file,
    "file_not_set");
```

`voc_file` 是 ORB 词袋文件。用途：

- 关键帧图像转换成词袋向量。
- 回环候选检索。
- 重定位。

`settings_file` 是 Astra 相机参数文件。

### 7.7 创建 ORB-SLAM3 系统

```cpp
sensor_type = ORB_SLAM3::System::RGBD;

pSLAM = new ORB_SLAM3::System(
    voc_file,
    settings_file,
    sensor_type,
    enable_pangolin);
```

构造 `System` 时会：

1. 加载 ORB 词典。
2. 解析相机和 ORB 参数。
3. 创建 Atlas。
4. 创建 Tracking。
5. 启动 LocalMapping 线程。
6. 启动 LoopClosing 线程。
7. 可选启动 Viewer 线程。

`pSLAM` 是全局指针，声明在 `common.h`，定义在 `common.cc`。

### 7.8 同步订阅 RGB 和深度

```cpp
message_filters::Subscriber<sensor_msgs::Image> sub_rgb_img(
    node_handler, "/camera/rgb/image_raw", 1);

message_filters::Subscriber<sensor_msgs::Image> sub_depth_img(
    node_handler, "/camera/depth_registered/image_raw", 1);
```

最后的 `1` 是 subscriber queue size。

为什么使用 1？

- 相机约 30 FPS。
- ORB 实际约 20 FPS。
- 若保留 100 帧，算法会处理数秒前的历史图像。
- 实时机器人应优先处理最新帧，允许丢帧。

### 7.9 ApproximateTime

```cpp
typedef message_filters::sync_policies::ApproximateTime<
    sensor_msgs::Image,
    sensor_msgs::Image> sync_pol;

message_filters::Synchronizer<sync_pol> sync(
    sync_pol(5),
    sub_rgb_img,
    sub_depth_img);
```

RGB 与深度并不保证时间戳完全相等，所以不用 ExactTime。

`sync_pol(5)` 是同步器内部队列长度。

当前实测 RGB/深度平均时间差约：

```text
0.007 至 0.022 秒
```

可以正常配对。

### 7.10 注册回调

```cpp
sync.registerCallback(
    boost::bind(
        &ImageGrabber::GrabRGBD,
        &igb,
        _1,
        _2));
```

含义：

- 调用成员函数 `ImageGrabber::GrabRGBD`。
- 对象实例是 `igb`。
- `_1` 是同步后的 RGB 消息。
- `_2` 是同步后的深度消息。

### 7.11 注册输出和服务

```cpp
setup_publishers(node_handler, image_transport, node_name);
setup_services(node_handler, node_name);
```

具体实现位于 `common.cc`。

### 7.12 `ros::spin()`

```cpp
ros::spin();
```

它进入 ROS 事件循环：

```text
等待消息
  ↓
取出回调
  ↓
执行 GrabRGBD
  ↓
等待下一条消息
```

这个节点使用单线程 spin，因此 `GrabRGBD()` 未返回前不会执行下一次
RGB-D 回调。

这正是为什么大队列会产生延迟。

### 7.13 退出

```cpp
pSLAM->Shutdown();
ros::shutdown();
```

`Shutdown()` 会请求 LocalMapping、LoopClosing 等线程停止并等待退出。

因此应优先用 `SIGINT` 或 `Ctrl+C` 正常停止，不要直接 `kill -9`。

---

## 8. 逐行阅读 `ImageGrabber::GrabRGBD`

### 8.1 ROS Image 转 OpenCV Mat

```cpp
cv_ptrRGB = cv_bridge::toCvShare(msgRGB);
```

ROS 图像数据保存在 `sensor_msgs/Image`。
ORB-SLAM3 接口需要 `cv::Mat`。

`cv_bridge` 负责两者转换。

这里用 `toCvShare()` 而不是 `toCvCopy()`：

- `toCvShare()` 尽可能共享原数据。
- `toCvCopy()` 会复制一份图像。

只读处理时共享更高效。

### 8.2 异常处理

```cpp
catch (cv_bridge::Exception& e)
{
    ROS_ERROR("cv_bridge exception: %s", e.what());
    return;
}
```

如果编码不支持或数据格式错误，本帧被放弃，但节点不退出。

### 8.3 调用算法核心

```cpp
pSLAM->TrackRGBD(
    cv_ptrRGB->image,
    cv_ptrD->image,
    cv_ptrRGB->header.stamp.toSec());
```

三个输入：

1. RGB 图像。
2. 注册深度图。
3. RGB 消息时间戳，单位秒。

为什么用消息时间戳而不是 `ros::Time::now()`？

因为 SLAM 应使用图像真正采集时刻，而不是处理完成时刻。

### 8.4 发布结果

```cpp
publish_topics(cv_ptrRGB->header.stamp);
```

ORB 处理完该帧后，从 System 查询当前位姿、地图点和关键帧，再转换成 ROS
消息发布。

---

## 9. 从 `System::TrackRGBD` 进入算法核心

位置：

```text
orb_slam3/src/System.cc
System::TrackRGBD()
```

建议从约第 309 行开始读。

它的职责不是完成全部跟踪，而是做系统级调度：

```text
检查当前传感器模式
    ↓
处理是否切换地图/重置
    ↓
把 IMU 数据送给 Tracking（RGB-D 当前为空）
    ↓
mpTracker->GrabImageRGBD(...)
    ↓
更新系统对外可查询的跟踪状态
    ↓
返回当前相机位姿
```

注意对象关系：

```text
System
 ├── mpTracker       -> Tracking
 ├── mpLocalMapper   -> LocalMapping
 ├── mpLoopCloser    -> LoopClosing
 ├── mpAtlas         -> Atlas
 ├── mpKeyFrameDatabase
 └── mpViewer
```

`System` 是外部调用门面。ROS 层不应直接操作 LocalMapping 或 Atlas 内部
细节，而通过 System 提供的接口访问。

---

## 10. 读 `Tracking::GrabImageRGBD`

位置：

```text
orb_slam3/src/Tracking.cc
Tracking::GrabImageRGBD()
```

### 10.1 RGB 转灰度

```cpp
mImGray = imRGB;

if (mImGray.channels() == 3)
{
    if (mbRGB)
        cvtColor(mImGray, mImGray, cv::COLOR_RGB2GRAY);
    else
        cvtColor(mImGray, mImGray, cv::COLOR_BGR2GRAY);
}
```

当前输入：

```text
encoding = rgb8
Camera.RGB = 1
```

所以使用 `COLOR_RGB2GRAY`。

若 `Camera.RGB` 配错，灰度亮度会有偏差，虽然程序仍能运行，但特征质量可能
下降。

### 10.2 深度单位转换

```cpp
if ((fabs(mDepthMapFactor - 1.0f) > 1e-5) ||
    imDepth.type() != CV_32F)
{
    imDepth.convertTo(imDepth, CV_32F, mDepthMapFactor);
}
```

当前：

```text
ROS encoding = 32FC1
OpenCV type = CV_32F
DepthMapFactor = 1.0
```

因此不再缩放。

若输入是毫米 `16UC1`：

```text
DepthMapFactor 配置写 1000
解析后内部 mDepthMapFactor = 1 / 1000
convertTo(..., 0.001)
```

最终统一为米。

这是之前 `all_points` 缩小 1000 倍问题的根源。

### 10.3 构造 Frame

```cpp
mCurrentFrame = Frame(
    mImGray,
    imDepth,
    timestamp,
    mpORBextractorLeft,
    mpORBVocabulary,
    mK,
    mDistCoef,
    mbf,
    mThDepth,
    mpCamera);
```

`Frame` 构造过程中会：

1. 建立图像金字塔。
2. 提取 ORB 特征。
3. 计算描述子。
4. 给每个特征读取深度。
5. 将有深度的特征恢复为相机坐标三维点。
6. 建立网格索引以加速区域查询。

### 10.4 `Track()`

```cpp
Track();
```

这是 Tracking 的主状态机。

典型状态：

```text
NO_IMAGES_YET
NOT_INITIALIZED
OK
RECENTLY_LOST
LOST
```

建议搜索：

```bash
grep -n "mState" orb_slam3/src/Tracking.cc
grep -n "NOT_INITIALIZED" orb_slam3/src/Tracking.cc
grep -n "RECENTLY_LOST" orb_slam3/src/Tracking.cc
```

---

## 11. Tracking 状态机应该怎样读

不要试图从 `Tracking.cc` 第一行一次读到底。按功能找入口。

### 11.1 初始化

RGB-D 有每个特征的深度，所以初始化比单目简单。

大致过程：

```text
提取当前帧 ORB 特征
    ↓
检查有深度的有效特征是否足够
    ↓
创建初始 KeyFrame
    ↓
把深度特征转换为 MapPoint
    ↓
加入 Atlas 当前 Map
    ↓
状态切换为 OK
```

日志：

```text
First KF:0; Map init KF:0
New Map created with 603 points
```

说明初始关键帧和地图点创建成功。

### 11.2 正常跟踪

状态为 `OK` 时，常见策略：

1. 根据运动模型预测当前位姿。
2. 或与参考关键帧匹配。
3. 跟踪局部地图。
4. 优化当前相机位姿。
5. 判断是否需要新关键帧。

建议按函数名搜索：

```text
TrackWithMotionModel
TrackReferenceKeyFrame
TrackLocalMap
Relocalization
NeedNewKeyFrame
CreateNewKeyFrame
```

### 11.3 跟踪丢失

当匹配点数量不足或位姿优化失败：

```text
OK
 ↓
RECENTLY_LOST
 ↓ 成功重定位
OK

或

RECENTLY_LOST
 ↓ 超时
LOST
```

进入 LOST 后可能创建新 Map，而不是永远修改旧地图。

这就是 Atlas 支持多个 Map 的原因之一。

---

## 12. ORB 特征是怎样工作的

### 12.1 FAST 角点

FAST 检测局部亮度变化明显的角点。

配置：

```yaml
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
```

通常先用 20。某个网格区域特征不足时再降到 7。

### 12.2 图像金字塔

```yaml
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
```

同一物体距离变化时，特征在不同金字塔层仍能匹配。

### 12.3 描述子

ORB 描述子是二进制串，匹配时使用 Hamming 距离。

代码主要在：

```text
ORBextractor.cc
ORBmatcher.cc
```

### 12.4 特征数量

```yaml
ORBextractor.nFeatures: 1000
```

增大可能：

- 提升弱纹理环境的地图点数量。
- 增加 CPU 占用。
- 降低处理帧率。

不要仅追求 `all_points` 数量大。稳定、分布均匀、可重复匹配更重要。

---

## 13. RGB-D 如何从像素得到三维点

针孔模型：

```text
u = fx * X / Z + cx
v = fy * Y / Z + cy
```

已知像素 `(u, v)` 和深度 `Z`：

```text
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = depth
```

当前内参：

```text
fx = 570.3422
fy = 570.3422
cx = 319.5
cy = 239.5
```

例子：

```text
像素 u=400, v=250
深度 Z=2.0 m

X = (400 - 319.5) * 2 / 570.342 ≈ 0.282 m
Y = (250 - 239.5) * 2 / 570.342 ≈ 0.037 m
Z = 2.0 m
```

这些最初是相机坐标点。结合相机位姿后转换到 `world`，成为 MapPoint。

---

## 14. `Camera.bf` 和 `ThDepth`

当前：

```yaml
Camera.bf: 40.0
ThDepth: 40.0
```

旧解析器计算近点阈值：

```text
mThDepth = bf * ThDepth / fx
         = 40 * 40 / 570.342
         ≈ 2.8 m
```

它主要用于区分：

- close points：深度可靠、对平移和建图更有帮助。
- far points：远处点。

这不是相机最大量程，也不是直接裁掉所有 2.8 米以外点。

---

## 15. 多线程结构

ORB-SLAM3 不是只有 ROS 回调线程。

```mermaid
flowchart TD
    ROS["ROS spin / Tracking caller"] --> T["Tracking"]
    T -->|new keyframe| L["LocalMapping thread"]
    L -->|keyframe database| C["LoopClosing thread"]
    C -->|loop correction| A["Atlas / Map"]
    L --> A
    T --> A
    V["Viewer thread, disabled here"] --> A
```

### Tracking 线程

当前由 ROS 回调调用。

职责：

- 当前帧特征。
- 当前相机位姿。
- 局部地图匹配。
- 判断关键帧。

### LocalMapping 线程

后台持续运行。

职责：

- 接收新关键帧。
- 剔除不良地图点。
- 生成新地图点。
- 局部 Bundle Adjustment。

### LoopClosing 线程

后台运行。

职责：

- 从关键帧数据库找回环候选。
- 几何验证。
- Sim3 校正。
- Pose Graph 或全局优化。

### 为什么需要锁？

这些线程共享：

- Map。
- KeyFrame。
- MapPoint。
- Atlas。

所以源码中会大量出现：

```cpp
std::mutex
unique_lock<mutex>
```

阅读共享对象函数时，要注意它是否持锁，以及返回的是复制还是原对象指针。

---

## 16. LocalMapping 应该怎样读

文件：

```text
orb_slam3/src/LocalMapping.cc
```

建议阅读顺序：

1. `Run()`
2. `InsertKeyFrame()`
3. `ProcessNewKeyFrame()`
4. `MapPointCulling()`
5. `CreateNewMapPoints()`
6. `SearchInNeighbors()`
7. `KeyFrameCulling()`
8. 局部 BA 调用

主循环概念：

```text
等待新关键帧
    ↓
处理关键帧与已有地图点关联
    ↓
剔除质量差的新地图点
    ↓
生成/融合地图点
    ↓
局部 BA
    ↓
剔除冗余关键帧
```

RGB-D 由于有直接深度，可以从单个关键帧产生地图点，不完全依赖双视图三角化。

---

## 17. LoopClosing 应该怎样读

文件：

```text
orb_slam3/src/LoopClosing.cc
```

建议先理解概念再读实现。

### 词袋候选

每个关键帧的 ORB 描述子被转换为词袋向量。
在 `KeyFrameDatabase` 中搜索视觉上相似的历史关键帧。

### 几何验证

视觉相似不代表同一地点，还需：

- 特征匹配。
- RANSAC。
- Sim3/SE3 验证。

### 回环校正

确认回环后：

- 修正当前关键帧及共视关键帧位姿。
- 融合重复 MapPoint。
- 优化关键帧图。

阅读入口：

```text
LoopClosing::Run()
DetectCommonRegionsFromBoW()
CorrectLoop()
MergeLocal()
```

---

## 18. Atlas、Map、KeyFrame、MapPoint 的关系

```mermaid
classDiagram
    class Atlas {
      currentMap
      maps
    }
    class Map {
      keyframes
      mapPoints
    }
    class KeyFrame {
      pose
      descriptors
      observations
      covisibilityGraph
    }
    class MapPoint {
      worldPosition
      observations
      descriptor
      badFlag
    }
    Atlas "1" o-- "*" Map
    Map "1" o-- "*" KeyFrame
    Map "1" o-- "*" MapPoint
    KeyFrame "*" -- "*" MapPoint
```

### Atlas

管理多个 Map，并记录当前活动地图。

### Map

保存当前地图中的 KeyFrame 和 MapPoint。

### KeyFrame

不是每一帧都是关键帧。

关键帧保存：

- 位姿。
- ORB 特征和描述子。
- 与 MapPoint 的关联。
- 与其他关键帧的共视关系。
- 词袋向量。

### MapPoint

三维稀疏特征点。

保存：

- 世界坐标。
- 被哪些 KeyFrame 观察。
- 代表描述子。
- 法向和可见距离。
- 是否被标记为 bad。

`/orb_slam3/all_points` 就是把活动 Map 的有效 MapPoint 世界坐标打包成
`PointCloud2`。

---

## 19. 逐行阅读 `src/common.cc`

### 19.1 全局对象

```cpp
ORB_SLAM3::System* pSLAM;
std::string world_frame_id, cam_frame_id;
ros::Publisher pose_pub;
```

这些变量在 `common.h` 用 `extern` 声明，在 `common.cc` 定义一次。

`extern` 的含义：

```text
这个变量存在于别的编译单元，不要在这里再创建一份。
```

### 19.2 注册 Publisher

```cpp
pose_pub = node_handler.advertise<geometry_msgs::PoseStamped>(
    node_name + "/camera_pose", 1);
```

当 `node_name=/orb_slam3`：

```text
/orb_slam3/camera_pose
```

队列 1 表示订阅者慢时只需保留最新输出。

### 19.3 `publish_topics`

```cpp
Sophus::SE3f Twc = pSLAM->GetCamTwc();
```

命名：

```text
T_ab 表示把 b 坐标中的点变换到 a 坐标
Twc 表示 camera -> world
Tcw 表示 world -> camera
```

相机在世界中的 Pose 应使用 `Twc`。

先检查：

```cpp
if (!Twc.matrix().allFinite())
    return;
```

初始化前或跟踪异常时，位姿可能不是有效有限值。

随后依次发布：

```text
camera_pose
TF
tracking_image
tracked_key_points
tracked_points
all_points
kf_markers
```

### 19.4 PoseStamped

```cpp
pose_msg.header.frame_id = world_frame_id;
pose_msg.header.stamp = msg_time;
```

这两项非常重要：

- `frame_id` 说明 Pose 的参考坐标系。
- `stamp` 说明该 Pose 对应哪一帧图像。

位置来自：

```cpp
Twc.translation()
```

旋转来自四元数：

```cpp
Twc.unit_quaternion()
```

### 19.5 TF

```cpp
tf_broadcaster.sendTransform(
    tf::StampedTransform(
        tf_transform,
        msg_time,
        frame_id,
        child_frame_id));
```

当前：

```text
parent = world
child  = orb_camera
```

TF 与 PoseStamped 表达相同位姿，但用途不同：

- PoseStamped 是普通消息，可记录和单独订阅。
- TF 建立全局坐标树，RViz 可自动变换其他消息。

### 19.6 tracking_image

```cpp
cv_bridge::CvImage(
    header,
    "bgr8",
    image).toImageMsg();
```

`FrameDrawer::DrawFrame()` 生成带状态文字和特征标记的 BGR 图。

这不是相机原始图，而是 ORB 的调试可视化。

### 19.7 tracked_points 和 all_points

二者都调用：

```cpp
mappoint_to_pointcloud(...)
```

区别是输入集合：

```text
tracked_points = 当前帧成功关联的地图点
all_points     = 当前活动地图全部有效地图点
```

如果：

```text
all_points 有点
tracked_points 很少
```

说明地图存在，但当前视野只跟踪到少量地图点。

### 19.8 过滤无效 MapPoint

```cpp
if (!map_point || map_point->isBad())
    continue;

const Eigen::Vector3f position = map_point->GetWorldPos();

if (position.allFinite())
    valid_points.push_back(position);
```

过滤：

- 空指针。
- ORB 已淘汰的 bad 点。
- NaN/Inf 坐标。

### 19.9 构造 PointCloud2

```cpp
cloud.height = 1;
cloud.width = valid_points.size();
cloud.point_step = 3 * sizeof(float);
cloud.row_step = cloud.point_step * cloud.width;
```

每个点三个 `float32`：

```text
x: offset 0
y: offset 4
z: offset 8
```

每点 12 字节。

例如 500 个点：

```text
row_step = 500 * 12 = 6000 bytes
```

该点云没有：

```text
intensity
rgb
normal
```

所以 RViz 应使用 `FlatColor`，不能依赖 Intensity。

### 19.10 关键帧 Marker

```cpp
markers.type = visualization_msgs::Marker::SPHERE_LIST;
```

一条 Marker 消息携带多个球心。

每个球心是一个关键帧位置：

```cpp
for (const Sophus::SE3f& pose : keyframe_poses)
{
    geometry_msgs::Point marker;
    marker.x = pose.translation().x();
    ...
}
```

它只显示位置，不显示完整相机朝向。

---

## 20. 为什么 `tracked_key_points` 不是三维地图

`keypoints_to_pointcloud()` 写入：

```cpp
x = keypoint.pt.x;
y = keypoint.pt.y;
z = 0;
```

这里的 x/y 是图像像素：

```text
x 范围约 0..639
y 范围约 0..479
```

不是米制世界坐标。

它只是为了把二维关键点塞进一个可传输结构，不应与
`tracked_points/all_points` 混淆。

更合理的长期做法是：

- 发布自定义关键点消息。
- 或发布带关键点绘制的 Image。
- 不在 RViz 三维空间显示该 PointCloud2。

---

## 21. 相机配置文件怎样进入算法

launch：

```xml
<param name="settings_file"
       value="$(find orb_slam3_ros)/config/AstraS_RGBD.yaml" />
```

ROS 节点：

```cpp
node_handler.param<std::string>(
    node_name + "/settings_file",
    settings_file,
    "file_not_set");
```

System 构造：

```cpp
new ORB_SLAM3::System(
    voc_file,
    settings_file,
    ...);
```

Tracking 解析：

```text
Tracking::ParseCamParamFile()
Tracking::ParseORBParamFile()
Tracking::ParseViewerParamFile()
```

当前配置是旧格式，没有 `File.version`。

真正生效的是：

```text
Camera.*
Camera.bf
ThDepth
DepthMapFactor
ORBextractor.*
Viewer.*
```

不要随意加入看似更新的 `RGBD.DepthMapFactor`，除非同时确认当前解析器走
新版 `Settings` 路径。

---

## 22. Astra 相机数据链

`astra.launch` 大致启动：

```text
camera_nodelet_manager
 ├── AstraDriverNodelet
 ├── image_proc/rectify
 ├── depth_image_proc/convert_metric
 ├── depth_image_proc/point_cloud_xyz
 └── depth_image_proc/point_cloud_xyzrgb
```

最关键输出：

```text
/camera/rgb/image_raw
/camera/rgb/camera_info
/camera/depth_registered/image_raw
```

### 注册深度

`depth_registered` 表示深度图已对齐到 RGB 相机像素坐标。

这很关键，因为 ORB 特征来自 RGB 图。读取某个 ORB 像素的深度时，深度图
同一像素必须对应同一条空间射线。

### 32FC1

当前注册深度：

```text
encoding = 32FC1
```

含义：

- 每像素一个 32 位浮点数。
- 单位是米。
- 无效深度常为 NaN。

---

## 23. 如何用 ROS 命令观察代码中的对象

### 看订阅是否连接

```bash
rosnode info /orb_slam3
```

对应源码：

```cpp
message_filters::Subscriber<sensor_msgs::Image>
```

### 看 Publisher

```bash
rostopic info /orb_slam3/all_points
```

对应：

```cpp
all_mappoints_pub =
    node_handler.advertise<sensor_msgs::PointCloud2>(...);
```

### 看实际频率

```bash
rostopic hz /orb_slam3/all_points
```

频率主要受：

- ORB 每帧处理时间。
- 输入同步频率。
- CPU。
- 当前场景特征数量。

### 看延迟

```bash
rostopic delay /orb_slam3/camera_pose
```

它比较：

```text
当前 ROS 时间 - 消息 header.stamp
```

修复队列前约 3.5 秒，修复后约 0.12 秒。

### 看点数

```bash
rostopic echo -n 1 /orb_slam3/all_points/width
```

`width` 是当前消息中的点数。

### 看 TF

```bash
rosrun tf tf_echo world orb_camera
```

对应：

```cpp
publish_tf_transform(Twc, world_frame_id, cam_frame_id, msg_time);
```

---

## 24. RViz 显示链

RViz 本身不参与 SLAM，只订阅结果。

推荐：

```text
Fixed Frame = world
```

添加：

```text
Image:
  /orb_slam3/tracking_image

PointCloud2:
  /orb_slam3/all_points
  Color Transformer = FlatColor
  Size = 0.025 m

PointCloud2:
  /orb_slam3/tracked_points
  Color Transformer = FlatColor

Marker:
  /orb_slam3/kf_markers

Pose:
  /orb_slam3/camera_pose

TF:
  world -> orb_camera
```

网络较慢时，图像使用：

```text
/orb_slam3/tracking_image/compressed
```

---

## 25. 一次完整运行时序

```text
1. 用户执行 orbslam_docker.sh start
2. Docker 后台执行 start_camera_orbslam.sh
3. 脚本设置 ROS_IP=192.168.2.112
4. 脚本发现相机话题不存在
5. roslaunch 使用 start_camera=true
6. rosmaster 启动
7. Astra nodelet manager 启动
8. RGB 和注册深度开始发布
9. ros_rgbd 进程启动
10. ORBvoc.txt.bin 加载
11. AstraS_RGBD.yaml 被解析
12. LocalMapping 和 LoopClosing 线程启动
13. RGB 与深度被 ApproximateTime 配对
14. GrabRGBD 转换为 cv::Mat
15. System::TrackRGBD
16. Tracking::GrabImageRGBD
17. Frame 提取 ORB 并关联深度
18. 首帧创建 KeyFrame 与 MapPoint
19. 日志出现 New Map created
20. common.cc 查询位姿和地图
21. 发布 pose、TF、point clouds、markers
22. 远程 RViz 显示
```

---

## 26. 按症状定位到代码

### 症状：没有任何 ROS 节点

检查：

```bash
/home/moki/orbslam_docker.sh status
ss -lnt | grep 11311
```

重点文件：

```text
/home/start_camera_orbslam.sh
camera_orbslam.launch
```

### 症状：有深度，没有 RGB

检查：

```bash
rostopic hz /camera/rgb/image_raw
rostopic hz /camera/depth_registered/image_raw
lsusb -t
```

重点：

- Astra 驱动。
- USB 带宽。
- 是否有 IR 订阅与 RGB 冲突。

ORB 侧回调不会执行，因为同步器无法配对。

### 症状：tracking_image 无输出

检查：

```bash
rostopic hz /orb_slam3/tracking_image
```

重点代码：

```text
ros_rgbd.cc 的同步回调
Tracking::GrabImageRGBD
common.cc 的 publish_tracking_img
```

### 症状：创建过地图，但 all_points 很小

检查深度单位：

```bash
rostopic echo -n 1 \
  /camera/depth_registered/image_raw/encoding

grep DepthMapFactor \
  config/AstraS_RGBD.yaml
```

重点代码：

```text
Tracking::GrabImageRGBD
```

### 症状：输出延迟越来越大

检查：

```bash
rostopic delay /orb_slam3/camera_pose
```

重点代码：

```text
ros_rgbd.cc 的 subscriber queue 和 synchronizer queue
```

### 症状：all_points 有消息，RViz 看不到

检查：

```bash
rostopic info /orb_slam3/all_points
rosrun tf tf_echo world orb_camera
```

RViz：

```text
Fixed Frame = world
Color Transformer = FlatColor
Size > 0.02 m
```

### 症状：地图不随相机移动

检查：

```bash
rostopic echo /orb_slam3/camera_pose
rosrun tf tf_echo world orb_camera
```

观察相机是否真的产生平移和旋转，以及 tracking_image 是否处于 OK。

### 症状：地图点数量不断减少

可能是：

- LocalMapping 正常剔除不稳定点。
- 当前场景缺少纹理。
- 大量运动模糊。
- 深度无效。
- 跟踪丢失后切换了 Map。

重点阅读：

```text
LocalMapping::MapPointCulling
MapPoint::SetBadFlag
Tracking::TrackLocalMap
```

---

## 27. 自动健康检查怎样帮助读代码

执行：

```bash
/home/moki/orbslam_docker.sh health
```

它把多个代码假设变成可验证条件：

| 检查 | 对应代码假设 |
|---|---|
| RGB/深度频率 | Subscriber 有持续输入 |
| RGB-D 配对率 | ApproximateTime 正常 |
| pose/all_points 频率 | GrabRGBD 和 publish_topics 正常 |
| 输出延迟 | 队列未积压 |
| RGB encoding | `Camera.RGB` 正确 |
| 深度 encoding | `DepthMapFactor` 正确 |
| CameraInfo | 内参与实际相机一致 |
| 点云有限非零 | MapPoint 转换正常 |
| 米级范围 | 深度尺度正常 |
| Marker stamp | Marker 构造正确 |
| world -> orb_camera | TF 发布正常 |

当前验证结果：

```text
RGB / depth       约 30 Hz
ORB outputs       约 20 至 22 Hz
output delay      约 0.12 s
failures          0
warnings          0
```

---

## 28. 推荐源码阅读顺序

不要一开始读 `Optimizer.cc`。按以下顺序：

### 第一阶段：ROS 外壳

```text
1. launch/camera_orbslam.launch
2. src/ros_rgbd.cc
3. include/common.h
4. src/common.cc
5. config/AstraS_RGBD.yaml
6. CMakeLists.txt
7. package.xml
```

目标：能解释每个 topic 从哪里来、在哪里发布。

### 第二阶段：一帧跟踪

```text
1. System::TrackRGBD
2. Tracking::GrabImageRGBD
3. Frame RGB-D 构造函数
4. Tracking::Track
5. TrackWithMotionModel
6. TrackReferenceKeyFrame
7. TrackLocalMap
```

目标：能解释一帧如何得到位姿。

### 第三阶段：地图数据结构

```text
1. MapPoint.h / MapPoint.cc
2. KeyFrame.h / KeyFrame.cc
3. Map.h / Map.cc
4. Atlas.h / Atlas.cc
```

目标：能解释 `all_points` 和关键帧来自哪里。

### 第四阶段：后台线程

```text
1. LocalMapping::Run
2. LoopClosing::Run
3. KeyFrameDatabase
4. ORBVocabulary / DBoW2
```

目标：理解地图为什么会优化、剔除和闭环。

### 第五阶段：优化数学

```text
1. Optimizer.cc
2. G2oTypes.cc
3. Sophus SE3/Sim3
```

目标：理解重投影误差、BA 和位姿图。

---

## 29. 建议的实际阅读实验

### 实验 1：把 topic 对到代码

执行：

```bash
rosnode info /orb_slam3
```

然后在 `common.cc` 找到每个 `advertise()`。

目标：建立“运行时 topic ↔ C++ Publisher”的映射。

### 实验 2：观察一帧消息

```bash
rostopic echo -n 1 /orb_slam3/camera_pose
rostopic echo -n 1 /orb_slam3/all_points/header
rostopic echo -n 1 /orb_slam3/all_points/width
```

回到 `publish_camera_pose()` 和 `mappoint_to_pointcloud()`，逐字段对照。

### 实验 3：验证参数来源

```bash
rosparam get /orb_slam3/settings_file
rosparam get /orb_slam3/world_frame_id
rosparam get /orb_slam3/cam_frame_id
```

回到 launch 与 `node_handler.param()` 对照。

### 实验 4：理解处理能力

同时运行：

```bash
rostopic hz /camera/rgb/image_raw
rostopic hz /orb_slam3/camera_pose
```

你会看到相机约 30 Hz，ORB 较低。

理解：

- ROS 输入不等于算法处理频率。
- queue=1 让系统丢旧帧并保持实时。

### 实验 5：观察 MapPoint 数量

```bash
watch -n 1 \
  "rostopic echo -n 1 /orb_slam3/all_points/width"
```

缓慢移动相机，观察地图点随关键帧和局部建图变化。

### 实验 6：观察 TF

```bash
rosrun tf tf_echo world orb_camera
```

平移相机、旋转相机，观察 translation 和 quaternion。

### 实验 7：只改一个 ORB 参数

先备份：

```bash
cp config/AstraS_RGBD.yaml \
   config/AstraS_RGBD.yaml.study_backup
```

把：

```yaml
ORBextractor.nFeatures: 1000
```

改为：

```yaml
ORBextractor.nFeatures: 1500
```

重启后记录：

- ORB 输出 Hz。
- CPU。
- all_points 数量。
- 跟踪稳定性。

实验后恢复。

---

## 30. 如何安全修改代码

### 修改前

```bash
cd /home/moki/orbslam3_ws_from_docker/src/orb_slam3_ros
git status --short
```

确认哪些改动是你自己的。

### 同步到容器

宿主机源码和容器源码不是自动挂载关系时，需要：

```bash
docker cp \
  /home/moki/orbslam3_ws_from_docker/src/orb_slam3_ros/src/ros_rgbd.cc \
  wheeltec_noetic:/home/orbslam3_ws/src/orb_slam3_ros/src/ros_rgbd.cc
```

### 编译

```bash
docker exec -it wheeltec_noetic bash

source /opt/ros/noetic/setup.bash

export ROS_PACKAGE_PATH=/home/orbslam3_ws/src:/home/wheeltec_robot/src:/opt/ros/noetic/share
export CMAKE_PREFIX_PATH=/home/orbslam3_ws/devel:/home/wheeltec_robot/devel:/opt/ros/noetic

cd /home/orbslam3_ws
catkin build orb_slam3_ros -j2
```

### 重启

```bash
/home/moki/orbslam_docker.sh restart
```

### 验证

```bash
/home/moki/orbslam_docker.sh health
```

只有“能编译”不代表“行为正确”。必须观察频率、延迟、坐标和尺度。

---

## 31. 常用搜索方法

找函数定义：

```bash
rg "System::TrackRGBD" orb_slam3/
```

找谁调用函数：

```bash
rg "TrackRGBD\\(" .
```

找 topic 名：

```bash
rg "all_points|camera_pose|tracking_image" src include launch
```

找参数：

```bash
rg "DepthMapFactor|Camera\\.RGB|ThDepth" .
```

找线程入口：

```bash
rg "std::thread|thread\\(" orb_slam3/src/System.cc
```

找状态：

```bash
rg "RECENTLY_LOST|NOT_INITIALIZED|mState" \
  orb_slam3/src/Tracking.cc
```

---

## 32. 调试时应记录的最小数据

每次遇到问题，至少保存：

```bash
date
ip -br addr
lsusb -t
/home/moki/orbslam_docker.sh status
/home/moki/orbslam_docker.sh health
docker exec wheeltec_noetic tail -n 150 /tmp/camera_orbslam.log
```

再记录：

```text
你改了哪个文件
改前值
改后值
是否重新编译
是否重启
健康检查结果
RViz 的 Fixed Frame 和 Status 错误
```

这样可以区分：

- 配置没有生效。
- 编译了错误工作空间。
- 节点没重启。
- 输入数据异常。
- 算法异常。
- 只是 RViz 设置问题。

---

## 33. 当前系统仍需注意的边界

### 33.1 稀疏地图

ORB-SLAM3 地图只包含稳定视觉特征，不是物体表面的完整点云。

### 33.2 动态物体

人、移动椅子等特征可能破坏静态世界假设。

### 33.3 深度范围

Astra 深度远处噪声和无效值会增加，RGB-D 不等于每个像素都有可靠深度。

### 33.4 标定

当前配置与驱动 CameraInfo 一致，但驱动仍提示没有真实标定文件。
默认值可运行，不代表达到最高精度。

### 33.5 世界坐标不是导航地图

`world` 初始方向由相机初始化姿态决定，不自动保证 Z 轴竖直，也不等于
小车底盘 `map/odom/base_link` 坐标树。

若以后接入底盘导航，需要明确做外参和坐标变换设计。

---

## 34. 你读懂这套代码的验收问题

如果能独立回答这些问题，说明已经掌握主干：

1. `roslaunch` 如何找到 `ros_rgbd` 可执行文件？
2. `/orb_slam3/voc_file` 是在哪里创建、在哪里读取的？
3. RGB 和深度为什么不能用两个普通独立 callback？
4. 为什么 subscriber queue 使用 1，而不是 100？
5. `sensor_msgs/Image` 如何变成 `cv::Mat`？
6. `TrackRGBD()` 最终在哪个 Tracking 函数处理图像？
7. 深度为什么必须统一成米？
8. `Camera.RGB` 配错会影响哪段代码？
9. `Frame`、KeyFrame 和 MapPoint 分别是什么？
10. `tracked_points` 和 `all_points` 有何区别？
11. `Twc` 和 `Tcw` 有何区别？
12. 为什么使用 `orb_camera` 而不是直接发布到 `camera_link`？
13. LocalMapping 和 Tracking 为什么需要不同线程？
14. LoopClosing 为什么需要 DBoW2？
15. RViz 为什么应给当前点云使用 `FlatColor`？
16. 修改 `.cc` 后为什么必须编译，修改 launch 后通常不用？
17. 如何证明程序延迟不是正在持续积压？
18. 如何证明点云单位是米而不是毫米？
19. 如何从一个 ROS topic 反查到发布它的 C++ 代码？
20. 如何正常停止所有 ORB 后台线程？

---

## 35. 最后给你的阅读路线

第一次阅读，只追一帧：

```text
camera_orbslam.launch
  ↓
ros_rgbd.cc main()
  ↓
ImageGrabber::GrabRGBD()
  ↓
System::TrackRGBD()
  ↓
Tracking::GrabImageRGBD()
  ↓
Frame(...)
  ↓
Tracking::Track()
  ↓
common.cc publish_topics()
  ↓
mappoint_to_pointcloud()
```

第二次阅读，追一张地图：

```text
Tracking::CreateNewKeyFrame()
  ↓
LocalMapping::InsertKeyFrame()
  ↓
LocalMapping::ProcessNewKeyFrame()
  ↓
MapPoint creation / culling
  ↓
Map / Atlas
  ↓
System::GetAllMapPoints()
  ↓
/orb_slam3/all_points
```

第三次阅读，追一次回环：

```text
KeyFrameDatabase
  ↓
LoopClosing::Run()
  ↓
BoW candidate
  ↓
geometric verification
  ↓
Sim3 correction
  ↓
map point fusion
  ↓
graph optimization
```

不要要求第一次就理解所有数学。先把数据流、对象关系、线程关系和坐标单位
读清楚。做到这一点后，再进入优化公式，代码会突然变得有结构，而不再是一片
互相调用的 C++。


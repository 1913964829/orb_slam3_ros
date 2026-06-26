# RK3588 ORB-SLAM3 OpenCL 加速代码阅读与工程实践

本文是当前 `feature/rk3588-opencl` 分支的完整教学 Wiki，面向希望理解
ROS、ORB-SLAM3、OpenCL 和 RK3588 Mali GPU 协同工作的开发者。

文档对应状态：

| 项目 | 当前值 |
|---|---|
| 分支 | `feature/rk3588-opencl` |
| OpenCL 功能提交 | `3eb0734` |
| 宿主机 | Ubuntu 24.04.4，RK3588 |
| 容器 | Ubuntu 20.04.6，ROS Noetic |
| 相机 | Astra S，640x480 RGB-D，30 Hz |
| GPU | Mali-G610，设备节点 `/dev/mali0` |
| ORB CPU 亲和性 | Cortex-A76 性能核 4-7 |
| OpenCL 开关 | `ORB_SLAM3_OPENCL=true` |

## 1. 先看结论

这次加速没有把整个 ORB-SLAM3 搬到 GPU，也没有用 GPU 生成稠密点云。

实际加速范围是 ORB 特征提取前端中的：

1. FAST-9 高阈值候选点检测。
2. FAST 响应值计算。
3. 非极大值抑制 NMS。

以下部分仍在 CPU 上：

1. 灰度转换和图像金字塔生成。
2. 空网格的低阈值 FAST 补点。
3. 八叉树特征均匀化。
4. 关键点方向计算。
5. ORB/BRIEF 描述子计算。
6. 特征匹配、跟踪、局部建图、回环和优化。
7. ROS 位姿、TF、Marker 和 PointCloud2 消息构造。

当前严格 A/B 结果：

| 模式 | ORB 输出频率 | 位姿延迟 | ORB 进程 CPU |
|---|---:|---:|---:|
| CPU FAST | 18.9-19.6 Hz | 约 0.114 s | 约 105% |
| Mali OpenCL FAST | 22.2-24.3 Hz | 约 0.110 s | 约 102% |

相对吞吐提升约为 18%-24%。当前实际运行时，ORB 稀疏点云通常为
22-29 Hz，典型值约 25 Hz；Astra 稠密点云仍由相机节点以约 29-30 Hz
发布。

OpenCL FAST 当前累计平均耗时约为：

```text
7.09 ms/frame
```

该数值包含金字塔打包、上传、两个 kernel、计数器回读、关键点回读和
CPU 端 `cv::KeyPoint` 构造，不只是纯 kernel 时间。

## 2. 工程目录

工作空间：

```text
/home/orbslam3_ws
├── build/
├── devel/
└── src/
    └── orb_slam3_ros/
        ├── CMakeLists.txt
        ├── GPU_ACCELERATION.md
        ├── config/
        │   └── AstraS_RGBD.yaml
        ├── launch/
        │   └── camera_orbslam.launch
        ├── src/
        │   ├── ros_rgbd.cc
        │   └── common.cc
        ├── tools/
        │   └── setup_rk3588_opencl.sh
        └── orb_slam3/
            ├── include/
            │   ├── ORBextractor.h
            │   └── OpenCLFastSparse.h
            └── src/
                ├── Tracking.cc
                ├── Frame.cc
                ├── ORBextractor.cc
                └── OpenCLFastSparse.cc
```

关键文件职责：

| 文件 | 职责 |
|---|---|
| `src/ros_rgbd.cc` | 订阅并同步 RGB/Depth，调用 ORB-SLAM3 |
| `src/common.cc` | 发布位姿、TF、稀疏点云、关键帧 Marker |
| `Tracking.cc` | RGB-D 图像预处理并创建当前帧 |
| `Frame.cc` | 调用 `ORBextractor` |
| `ORBextractor.cc` | 金字塔、特征分布、方向和描述子 |
| `OpenCLFastSparse.cc` | OpenCL 设备、kernel、缓冲区和回读 |
| `camera_orbslam.launch` | OpenCL 开关、CPU 核绑定、相机与 TF |
| `setup_rk3588_opencl.sh` | 将 Mali 用户态驱动和 ICD 配入容器 |

## 3. 从相机到点云的完整调用链

```mermaid
flowchart TD
    A["Astra S RGB image"] --> B["ros_rgbd.cc ApproximateTime"]
    A2["Astra S registered depth"] --> B
    B --> C["System::TrackRGBD"]
    C --> D["Tracking::GrabImageRGBD"]
    D --> E["Frame RGB-D constructor"]
    E --> F["ORBextractor::operator()"]
    F --> G["ComputePyramid on CPU"]
    G --> H["OpenCLFast::DetectPyramid"]
    H --> I["fast_find kernel"]
    I --> J["fast_nms kernel"]
    J --> K["CPU low-threshold fallback"]
    K --> L["DistributeOctTree"]
    L --> M["Orientation and ORB descriptor on CPU"]
    M --> N["Tracking / Local Mapping / Loop Closing"]
    N --> O["common.cc publish_topics"]
    O --> P["camera_pose and TF"]
    O --> Q["tracked_points"]
    O --> R["all_points"]
    O --> S["kf_markers"]
```

`src/ros_rgbd.cc:55-64` 使用容量很小的同步队列。处理速度低于相机帧率时，
旧帧会被丢弃，避免位姿和地图延迟几秒。

同步回调在 `src/ros_rgbd.cc:103-108` 中先执行：

```cpp
pSLAM->TrackRGBD(rgb, depth, timestamp);
```

跟踪完成后才执行：

```cpp
publish_topics(timestamp);
```

所以 `/orb_slam3/all_points` 的发布频率受整帧 ORB-SLAM3 处理吞吐限制。
OpenCL 没有直接负责 ROS 点云发布，而是缩短了前端特征提取时间，使整条
回调链更快结束。

## 4. 原始 CPU ORB 特征提取在做什么

`ORBextractor::operator()` 的主流程位于
`orb_slam3/src/ORBextractor.cc:1133-1215`：

1. 检查输入为单通道 `CV_8UC1`。
2. `ComputePyramid()` 生成 8 层尺度金字塔。
3. `ComputeKeyPointsOctTree()` 检测并均匀分布关键点。
4. 对每层关键点计算方向。
5. 高斯模糊每层图像。
6. 计算 32 字节 ORB 描述子。
7. 将各层关键点恢复到原始图像尺度。

当前 Astra 配置：

```yaml
ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
```

原始 CPU 检测会把每层图像划分为约 35x35 像素的网格：

1. 每个网格先运行阈值 20 的 FAST。
2. 如果该网格没有关键点，再运行阈值 7 的 FAST。
3. 汇总候选点后使用八叉树，保留空间分布均匀、响应较强的点。

这样做比对整张图直接选响应最大的 1000 个点更适合 SLAM，因为特征不会
全部挤在纹理最丰富的一小块区域。

## 5. 为什么选择 FAST 作为第一阶段 GPU 加速

FAST 对每个像素的计算相对独立，适合 GPU：

1. 读取中心像素。
2. 读取半径 3 圆周上的 16 个像素。
3. 判断是否存在连续 9 个明显更亮或更暗的像素。
4. 计算角点响应。
5. 与 8 邻域比较做 NMS。

与之相比，八叉树分裂、地图点维护、图优化和回环包含大量动态数据结构、
条件分支和跨帧状态，不适合作为第一步直接移植到 GPU。

本实现选择“GPU 找稀疏候选点，CPU 继续原算法”，有三个优点：

1. 对 ORB-SLAM3 主体侵入较小。
2. GPU 失败时容易回退。
3. 输出仍是普通 `cv::KeyPoint`，后续代码无需理解 OpenCL。

## 6. 修改了哪些代码

### 6.1 CMake 接入 OpenCL

`CMakeLists.txt:37`：

```cmake
find_package(OpenCL REQUIRED)
```

`CMakeLists.txt:92` 增加 OpenCL 头文件目录。

`CMakeLists.txt:107` 将 `OpenCLFastSparse.cc` 加入
`orb_slam3_ros` 共享库。

`CMakeLists.txt:168` 链接 `${OpenCL_LIBRARIES}`。

最终 `liborb_slam3_ros.so` 的 ELF 依赖中包含：

```text
NEEDED libOpenCL.so.1
```

需要注意：当前只实现了运行时 CPU 回退，没有实现构建时可选 OpenCL。
没有安装 OpenCL 开发头文件时，CMake 会直接失败。

### 6.2 ORBextractor 持有 GPU 后端

`ORBextractor.h` 增加前置声明：

```cpp
class OpenCLFast;
```

并增加：

```cpp
std::unique_ptr<OpenCLFast> mpOpenCLFast;
```

使用 `unique_ptr` 的原因：

1. OpenCL 类型和头文件不需要暴露给所有包含 `ORBextractor.h` 的文件。
2. `OpenCLFast` 生命周期与 `ORBextractor` 一致。
3. 析构时自动执行 OpenCL 资源释放。

构造函数创建后端：

```cpp
mpOpenCLFast(new OpenCLFast())
```

析构函数移到 `.cc`：

```cpp
ORBextractor::~ORBextractor() = default;
```

这是因为 `unique_ptr` 析构时需要看到 `OpenCLFast` 的完整类型。

### 6.3 运行开关

`OpenCLFast` 构造时读取：

```text
ORB_SLAM3_OPENCL
```

以下值会禁用 GPU：

```text
0
false
off
no
```

变量不存在或为其他值时会尝试初始化 GPU。

Launch 中定义：

```xml
<arg name="orb_use_opencl" default="true" />
```

并通过进程环境传入：

```xml
launch-prefix="env ORB_SLAM3_OPENCL=$(arg orb_use_opencl)
               taskset -c $(arg orb_cpu_cores)"
```

这同时完成两件事：

1. 设置 OpenCL 开关。
2. 将 ORB 进程固定到 RK3588 的 CPU 4-7 性能核。

### 6.4 OpenCL 初始化

`OpenCLFast::Initialize()` 位于
`OpenCLFastSparse.cc:299-395`。

初始化顺序：

1. `clGetPlatformIDs()` 枚举平台。
2. 在各平台中查找 `CL_DEVICE_TYPE_GPU`。
3. 选择找到的第一个 GPU。
4. 获取设备名称。
5. 创建 `cl_context`。
6. 创建 OpenCL 1.2 command queue。
7. 从字符串编译 kernel program。
8. 创建 `fast_find` 和 `fast_nms` 两个 kernel。

成功日志：

```text
[OpenCLFast] enabled sparse FAST on Mali-G610 r0p0
```

当前实现要求 OpenCL 1.2：

```cpp
#define CL_TARGET_OPENCL_VERSION 120
```

kernel 编译参数也是：

```text
-cl-std=CL1.2
```

这样可以避免依赖较新的 OpenCL API，适合当前 Mali 用户态驱动。

### 6.5 fast_find kernel

`fast_find` 为每个金字塔层启动二维 NDRange。

工作组：

```text
16 x 16
```

每个 work-item 对应一个像素，边缘 3 像素不参与检测。

kernel 先使用圆周上的偶数位置进行快速排除，再检查完整 16 像素圆环。
如果满足 FAST-9 条件，就通过原子计数器申请一个候选点槽位：

```cpp
const int index = atomic_inc(&counters[level]);
```

候选缓冲区每个点保存：

```text
x, y
```

每层最多存储：

```text
20000 candidates
```

### 6.6 fast_nms kernel

`fast_nms` 只处理 `fast_find` 输出的候选点，而不是重新扫描整张图。

每个候选点：

1. 计算 FAST corner score。
2. 与左右、上下和四个对角邻居比较。
3. 只保留局部响应最大值。

输出每个点保存：

```text
x, y, score
```

NMS 使用一维 NDRange，local size 为 64。

### 6.7 将8层图像合并成一个 atlas

`DetectPyramid()` 没有为每层单独上传图像，而是在 CPU 端构造一个纵向
atlas：

```text
+----------------------+
| pyramid level 0      |
+----------------------+
| 8 rows gap           |
+----------------------+
| pyramid level 1      |
+----------------------+
| 8 rows gap           |
+----------------------+
| ...                  |
+----------------------+
```

atlas 宽度等于最宽层，即第0层宽度。每层记录 `row_offset`。

优点：

1. 每帧只调用一次图像缓冲区上传。
2. 所有层共享一个 `cl_mem`。
3. 缓冲区可以跨帧复用。

代价：

1. CPU 每帧仍要执行一次逐行 `memcpy`。
2. atlas 中较小层右侧有未使用区域。
3. 集成 GPU 上显式复制不一定是最优的数据通路。

### 6.8 缓冲区布局

`EnsureBuffers()` 维护五个主要 GPU 缓冲区：

| 缓冲区 | 内容 |
|---|---|
| `mImageBuffer` | 整个金字塔 atlas |
| `mCandidateCountersBuffer` | 各层 FAST 候选数量 |
| `mCandidatesBuffer` | 各层候选 `(x,y)` |
| `mOutputCountersBuffer` | 各层 NMS 输出数量 |
| `mOutputBuffer` | 各层输出 `(x,y,score)` |

8层、每层20000点时，候选和输出缓冲区大约占：

```text
candidates: 8 * 20000 * 2 * 4 = 1.28 MB
output:     8 * 20000 * 3 * 4 = 1.92 MB
```

缓冲区只在容量不足时重新分配，正常运行不会每帧创建和销毁 `cl_mem`。

### 6.9 GPU 高阈值与 CPU 低阈值混合

`ORBextractor.cc:791-919` 是集成的关键。

首先对整个8层金字塔运行：

```cpp
mpOpenCLFast->DetectPyramid(
    mvImagePyramid,
    iniThFAST,
    openclFastKeypoints);
```

这里传入的是高阈值 `iniThFAST=20`。

GPU 输出被裁剪到 ORB 有效边界，并转换为八叉树使用的局部坐标。
程序同时记录每个 35x35 网格是否已经有高阈值关键点。

对没有高阈值关键点的网格，CPU 再运行：

```cpp
FAST(cell, vKeysCell, minThFAST, true);
```

即低阈值 `minThFAST=7`。

这样既利用 GPU 批量处理高阈值路径，又保留低纹理区域的补点能力。

之后继续执行原始：

```cpp
DistributeOctTree(...)
computeOrientation(...)
computeDescriptors(...)
```

### 6.10 CPU 回退

以下任一情况会使 `DetectPyramid()` 返回 `false`：

1. 环境变量主动关闭 OpenCL。
2. 找不到 OpenCL platform 或 GPU device。
3. context、queue、program 或 kernel 创建失败。
4. 图像格式不是 `CV_8UC1`。
5. 缓冲区分配失败。
6. kernel 参数、调度或回读失败。

`ComputeKeyPointsOctTree()` 随即进入原始 CPU 高阈值和低阈值流程。

注意：一次运行中发生 OpenCL 错误后，`mAvailable` 会被永久设为 `false`。
该进程不会自动重试 GPU，需要重启 ORB 节点。

## 7. RK3588 容器里怎样让 OpenCL 真正可用

OpenCL 不是只有一个库，它至少涉及三层：

```text
ORB-SLAM3
    |
    v
libOpenCL.so.1          ICD Loader
    |
    v
/etc/OpenCL/vendors/mali.icd
    |
    v
libMaliOpenCL.so.1      Mali vendor implementation
    |
    v
/dev/mali0              Kernel GPU device
```

当前容器中：

```text
/dev/mali0
/usr/lib/aarch64-linux-gnu/libOpenCL.so.1
/etc/OpenCL/vendors/mali.icd
/opt/mali-opencl/libMaliOpenCL.so.1
```

### 7.1 为什么不能直接使用 Ubuntu 24.04 的 libmali-hook

宿主机是 Ubuntu 24.04，容器是 Ubuntu 20.04。

宿主机某些 Mali 包依赖更高版本 glibc，直接复制到 Noetic 容器会遇到
符号或 glibc 版本不匹配。当前方案只复制经过验证、ABI 兼容的实际
`libmali.so`，不使用依赖宿主机新 glibc 的 hook 层。

`tools/setup_rk3588_opencl.sh` 会：

1. 检查宿主机 `/dev/mali0`。
2. 找到宿主机实际 Mali 用户态库。
3. 复制到容器 `/opt/mali-opencl/`。
4. 创建 `libMaliOpenCL.so.1` 软链接。
5. 写入 `/etc/OpenCL/vendors/mali.icd`。
6. 调用 `clGetPlatformIDs()` 验证平台枚举。

当前容器已经配置完成，不需要重复执行。

如果未来重建容器，应先确保容器能访问 GPU：

```text
--device=/dev/mali0
```

当前 `wheeltec_noetic` 使用 `--privileged`，所以已经能访问该设备。

### 7.2 编译头文件和运行库的区别

编译需要：

```bash
apt-get install ocl-icd-opencl-dev opencl-headers
```

运行还需要：

```text
ICD loader + mali.icd + Mali vendor library + /dev/mali0
```

只安装头文件可以编译，但不代表 kernel 会在 GPU 上运行。

## 8. 编译、运行和确认

### 8.1 编译

```bash
docker exec -it wheeltec_noetic bash
source /opt/ros/noetic/setup.bash
cd /home/orbslam3_ws
catkin build orb_slam3_ros --jobs 2 --no-status
```

最后一次完整构建已经成功，包括：

```text
liborb_slam3_ros.so
ros_rgbd
rgbd_tum
其他 mono/stereo/inertial ROS 节点
```

历史构建日志中保留过链接失败记录。判断当前状态应看最新编号日志和实际
二进制，不要只对整个 `logs/` 目录执行一次 `grep error`。

### 8.2 启动

```bash
/home/moki/orbslam_docker.sh start
```

启动脚本会：

1. 检查 RGB、注册深度和 CameraInfo 是否已有发布者。
2. 缺少时启动 Astra S。
3. 启动 `camera_orbslam.launch`。
4. 默认设置 `orb_use_opencl:=true`。
5. 将 ORB 进程固定到 CPU 4-7。

### 8.3 确认不是“只配置了开关”

第一层证据，环境变量：

```bash
docker exec wheeltec_noetic bash -lc '
  p=$(pgrep -f "/orb_slam3_ros/ros_rgbd" | head -1)
  tr "\0" "\n" < /proc/$p/environ | grep ORB_SLAM3_OPENCL
'
```

应看到：

```text
ORB_SLAM3_OPENCL=true
```

第二层证据，日志：

```bash
docker exec wheeltec_noetic \
  grep -E "OpenCLFast|Mali" /tmp/camera_orbslam.log
```

第三层证据，GPU 文件句柄：

```bash
docker exec wheeltec_noetic bash -lc '
  p=$(pgrep -f "/orb_slam3_ros/ros_rgbd" | head -1)
  ls -l /proc/$p/fd | grep /dev/mali0
'
```

第四层证据，动态库映射：

```bash
docker exec wheeltec_noetic bash -lc '
  p=$(pgrep -f "/orb_slam3_ros/ros_rgbd" | head -1)
  grep -Ei "mali|opencl" /proc/$p/maps | awk "{print \$NF}" | sort -u
'
```

当前四层证据都已通过。

## 9. 性能测量应怎样理解

### 9.1 严格 A/B 条件

CPU 和 GPU 对比应保持以下条件一致：

1. 同一台 RK3588。
2. 同一只 Astra S。
3. 同一分辨率和帧率。
4. 同一相机视野和纹理。
5. 同一 ORB 参数。
6. 同样固定到 CPU 4-7。
7. Pangolin 都关闭。
8. 同样的 ROS 订阅者。
9. 运行足够长，避开初始化阶段。
10. 记录温度和是否发生降频。

否则测到的差异可能来自CPU调度、地图规模、网络RViz负载或相机场景。

### 9.2 已测结果

```text
CPU: 18.9-19.6 Hz
GPU: 22.2-24.3 Hz
```

按区间中值粗略计算：

```text
CPU midpoint = 19.25 Hz
GPU midpoint = 23.25 Hz
improvement  = (23.25 / 19.25 - 1) * 100%
             = 20.8%
```

所以将提升描述为 18%-24% 比只报一个最好值更可靠。

### 9.3 当前运行结果

当前实测：

| 话题 | 发布者 | 频率 |
|---|---|---:|
| `/orb_slam3/all_points` | `/orb_slam3` | 约22-29 Hz |
| `/orb_slam3/tracked_points` | `/orb_slam3` | 约23-29 Hz |
| `/camera/depth_registered/points` | 相机 nodelet manager | 约29-30 Hz |

相机稠密点云不经过 ORB-SLAM3，因此它不能作为 OpenCL FAST 性能指标。

### 9.4 GPU阶段长期统计

当前日志在超过12万帧后约为：

```text
[OpenCLFast] average sparse pyramid: 7.09 ms/frame
```

这是从进程启动到当前的累计平均值。优点是稳定，缺点是后期热降频或短时
抖动会被很长的历史平均稀释。

### 9.5 ORB提取分段计时

`ORBextractor` 里增加了默认关闭的分段计时。打开方式：

```bash
export ORB_SLAM3_ORB_PROFILE=1
export ORB_SLAM3_ORB_PROFILE_INTERVAL=200
```

`ORB_SLAM3_ORB_PROFILE_INTERVAL` 表示每处理多少帧打印一次累计平均值。输出示例：

```text
[ORBProfile] avg_ms mode=opencl-requested calls=600 total=19.976 pyramid=2.449 fast=8.647 octree=1.333 orientation=1.180 blur=3.164 descriptor=2.832 output=0.294 other=0.077 keypoints=1006.145
```

字段含义：

| 字段 | 含义 |
|---|---|
| `total` | 单次 ORB 特征提取总耗时 |
| `pyramid` | 灰度图金字塔生成 |
| `fast` | FAST候选点检测，高阈值OpenCL路径和低阈值CPU补点都在这里 |
| `octree` | 八叉树均匀化、保留目标数量特征点 |
| `orientation` | 关键点方向计算 |
| `blur` | 描述子计算前的高斯模糊 |
| `descriptor` | ORB/BRIEF描述子计算 |
| `output` | 关键点坐标缩放、lapping area重排、描述子拷贝 |
| `other` | 总耗时减去以上字段后的零散开销 |
| `keypoints` | 平均输出关键点数量 |

2026-06-26 在 `rgbd_dataset_freiburg1_xyz` 上做2轮交叉顺序 profiling，回归通过，
`OK=100%`，`LOST=0`。最后600帧累计平均值中，FAST阶段稳定体现了OpenCL收益：

| 对比 | CPU FAST | OpenCL FAST | FAST改善 |
|---|---:|---:|---:|
| 低descriptor抖动组 | 10.325 ms | 8.647 ms | 16.3% |
| 高descriptor抖动组 | 10.224 ms | 8.637 ms | 15.5% |

ORB总耗时会受到CPU侧 `descriptor` 阶段抖动影响。这次交叉测试里 `descriptor`
在不同进程顺序下出现约 `2.84 ms` 和 `6.47 ms` 两档，但该波动不跟
`ORB_SLAM3_OPENCL` 绑定。因此判断GPU收益时优先看 `fast` 字段，再看完整
tracking median。两轮 profiling 的 tracking median 约为：

```text
CPU median:    44.824 ms
OpenCL median: 43.032 ms
```

这说明当前OpenCL主要优化了FAST检测段，端到端收益会被描述子、匹配、跟踪和系统调度抖动稀释。

### 9.6 候选点压力检查

2026-06-24 使用当前 Astra 画面、阈值20检查：

| Level | 尺寸 | NMS前候选 | NMS后 |
|---:|---:|---:|---:|
| 0 | 640x480 | 11238 | 2487 |
| 1 | 533x400 | 7835 | 1525 |
| 2 | 444x333 | 6073 | 1265 |
| 3 | 370x278 | 4742 | 1022 |
| 4 | 309x231 | 3558 | 828 |
| 5 | 257x193 | 2723 | 658 |
| 6 | 214x161 | 2143 | 543 |
| 7 | 179x134 | 1628 | 446 |

当前没有任何一层达到20000上限。

## 10. 过程中解决的主要问题

### 10.1 RK3588 不是 CUDA 平台

RK3588 的 GPU 是 Arm Mali-G610，不能使用 CUDA。可选方向包括 OpenCL、
Vulkan Compute 和部分 OpenCV UMat 路径。本实现选择 OpenCL 1.2，是因为
它对当前驱动最直接，并且 FAST kernel 容易独立验证。

### 10.2 宿主机和容器 glibc 不同

Ubuntu 24.04 宿主机与 Ubuntu 20.04 容器不能随意混用所有动态库。
最终方案隔离了 Mali vendor library，并通过 ICD loader 间接加载。

### 10.3 “有GPU设备”不等于“程序在用GPU”

仅看到 `/dev/mali0` 不够。最终使用环境变量、初始化日志、进程文件句柄和
动态库映射四种证据交叉确认。

### 10.4 保留低纹理区域补点

如果只将阈值20的FAST放到GPU，低纹理墙面可能失去过多特征。当前混合设计
保留了阈值7的CPU补点路径。

### 10.5 保持原八叉树和描述子语义

GPU只返回 `(x,y,score)`，后续仍使用 ORB-SLAM3 原本的空间均匀化、方向和
描述子代码，降低了大范围算法回归风险。

### 10.6 控制编译并行度

早期日志出现过共享库或可执行文件链接阶段的未定义引用。后续使用受控的
`catkin build ... --jobs 2` 完成稳定构建，最新日志显示所有目标成功。

### 10.7 固定大核后再比较

RK3588 为大小核架构。如果CPU版本和GPU版本落在不同核心上，A/B没有意义。
Launch 将 ORB 进程固定到 4-7 性能核。

### 10.8 点云频率不是纯FAST耗时

`all_points` 需要先完成整帧跟踪，再遍历地图点并构造ROS消息。它能反映用户
最终看到的吞吐，但不能单独代表 kernel 性能。

## 11. 代码审查结论

### 11.1 当前做得好的部分

1. GPU边界清晰，没有侵入SLAM后端。
2. 保留CPU回退，GPU失败不会直接终止跟踪。
3. OpenCL资源由对象生命周期管理。
4. 图像、计数器和输出缓冲区跨帧复用。
5. 只回传稀疏关键点，不回传整张响应图。
6. 保留低阈值补点和原八叉树流程。
7. 有运行开关，便于严格A/B。
8. 有长期耗时和候选点统计。
9. 当前已稳定运行超过12万帧。

### 11.2 未发现的阻断问题

在当前 Astra S 640x480、阈值20、8层金字塔配置下，没有发现：

1. 候选缓冲区溢出正在发生。
2. OpenCL kernel 持续报错。
3. Mali设备丢失。
4. CPU亲和性失效。
5. 当前构建产物缺少 OpenCL 链接。
6. GPU路径运行后立即崩溃或退回CPU。

### 11.3 中等风险：构建时强制依赖OpenCL

位置：

```text
CMakeLists.txt:37
```

当前：

```cmake
find_package(OpenCL REQUIRED)
```

影响：

没有OpenCL开发包的普通PC，即使只想运行CPU版本，也无法编译。

建议：

```cmake
option(ORB_SLAM3_ENABLE_OPENCL "Enable OpenCL FAST backend" ON)
find_package(OpenCL QUIET)
```

找到OpenCL时定义编译宏并加入源文件，否则只编译CPU路径。

### 11.4 中等风险：每层固定20000候选上限

位置：

```text
OpenCLFastSparse.h
OpenCLFastSparse.cc:173-180
```

计数器会继续增长，但只保存前20000个候选。GPU work-item 的执行次序不保证，
超限时保留哪些点可能不确定。

当前画面未触发，但以下情况可能触发：

1. 强纹理地毯或栅格。
2. 图像噪声。
3. 更高分辨率。
4. 降低高阈值。

建议至少记录：

```text
raw_candidate_count
stored_candidate_count
overflow_count
```

更稳妥的方案是按图像尺寸动态分配，或先生成bit mask再执行压缩。

### 11.5 中等风险：缺少轨迹精度回归

GPU全图NMS与原CPU逐网格、带重叠区域的NMS不完全等价。当前吞吐更快，不代表
轨迹精度一定完全相同。

还应在 TUM RGB-D 数据集上比较：

1. ATE RMSE。
2. RPE translation。
3. RPE rotation。
4. 跟踪丢失次数。
5. 重定位时间。
6. 关键帧数量。
7. 地图点数量。

性能优化必须同时满足“速度提升”和“精度没有不可接受退化”。

### 11.6 中等风险：GPU/CPU同步点过多

当前每帧大致有：

1. 一次atlas上传。
2. 一次候选计数器阻塞回读。
3. 一次NMS输出计数器阻塞回读。
4. 最多8次逐层输出阻塞回读。

第一个计数器回读是为了知道NMS要启动多少work-item，这会切断GPU流水。
逐层 `CL_TRUE` 回读也增加API和同步开销。

这是当前最值得优先优化的性能点。

### 11.7 低风险：默认选择第一个GPU

`Initialize()` 选择枚举到的第一个 `CL_DEVICE_TYPE_GPU`。当前设备只有
Mali-G610，因此没有问题。如果未来同时存在多个OpenCL设备，应按vendor、
设备名或环境变量选择。

### 11.8 低风险：错误后不自动恢复

任意运行时OpenCL错误都会将 `mAvailable=false`，本进程永久走CPU。
这很安全，但瞬时驱动错误恢复后也不会自动回到GPU。

建议增加有限次数重试，或发布诊断状态。

### 11.9 低风险：统计是累计平均

当前平均值从进程启动一直累积，不容易发现近期热降频。建议同时输出最近
100或1000帧的平均值、P50、P95和最大值。

### 11.10 工程合规：补全第三方来源说明

kernel 注释说明FAST掩码、score和NMS参考 OpenCV BSD-3-Clause 实现。
发布或对外分发前，建议在仓库第三方声明中补齐对应版权和许可证文本，而
不只是保留一行来源注释。

## 12. 后续优化路线

### 12.1 第一优先级：减少同步和回读

目标：

1. 不在 find 和 NMS 之间回读候选计数。
2. NMS 固定启动最多20000个work-item。
3. NMS kernel 直接读取设备端候选计数并自行越界退出。
4. 最后一次性回读所有层的计数和连续输出。

当前：

```text
find -> read counters -> NMS -> read counters -> read level 0...7
```

优化后：

```text
find -> NMS -> one counters read -> one output read
```

这通常比继续微调FAST算术更有价值。

### 12.2 启用OpenCL profiling

创建queue时加入：

```cpp
CL_QUEUE_PROFILING_ENABLE
```

为write、find、NMS和read保存event，分别统计：

```text
host atlas packing
host-to-device
fast_find
fast_nms
device-to-host
cv::KeyPoint conversion
```

没有分阶段数据时，很容易优化错地方。

### 12.3 将低阈值补点也放到GPU

可以让GPU同时生成：

```text
threshold 20 candidates
threshold 7 candidates
```

CPU只决定哪些网格需要使用低阈值结果，不再对每个空网格调用CPU FAST。

需要注意不要让低阈值候选数量冲垮固定缓冲区。

### 12.4 合并多层kernel调度

当前每层分别提交 `fast_find` 和 `fast_nms`。

可以使用三维NDRange：

```text
x, y, pyramid_level
```

或按层表驱动单次kernel，减少16次左右的提交开销。

### 12.5 使用映射或共享内存减少复制

RK3588为统一内存架构，CPU和GPU共享物理内存。可以评估：

1. `CL_MEM_ALLOC_HOST_PTR`。
2. `clEnqueueMapBuffer()`。
3. `CL_MEM_USE_HOST_PTR`。
4. 驱动支持下的零拷贝路径。

必须实测，因为“统一内存”不保证OpenCL运行时一定零拷贝。

### 12.6 GPU生成图像金字塔

当前 `ComputePyramid()` 和atlas打包都在CPU上。

可将以下操作合并：

1. RGB转灰度。
2. 多层resize。
3. 边界填充。
4. FAST。

这样原始图像只上传一次，不必先在CPU产生8层再重新打包。

### 12.7 GPU计算方向和ORB描述子

下一块明显的CPU工作是：

```text
computeOrientation
GaussianBlur
computeDescriptors
```

这些可以GPU化，但实现复杂度明显高于FAST：

1. 关键点数量不固定。
2. BRIEF采样依赖关键点方向。
3. 需要保证描述子与CPU版本兼容。
4. 精度回归测试要求更高。

建议在同步优化和低阈值GPU化之后再做。

### 12.8 双缓冲和异步流水

理想流水：

```text
GPU处理frame N FAST
CPU处理frame N-1 descriptor/tracking
camera接收frame N+1
```

ORB-SLAM3当前前端存在严格帧状态依赖，不能简单让完整跟踪并行，但可以尝试
让下一帧的灰度/金字塔/FAST与上一帧部分后处理重叠。

### 12.9 共享context和program

RGB-D通常只有一个 `ORBextractor`，当前影响不大。双目模式可能创建左右两个
extractor，每个对象会独立创建context并编译program。

可使用共享后端：

```text
one context
one compiled program
separate queues or synchronized use
```

减少启动耗时和驱动资源。

### 12.10 目标应是稳定接近30 Hz

Astra输入上限约30 Hz。当前ORB通常约25 Hz，所以实际可见的短期目标应是：

```text
稳定接近相机30 Hz
降低P95延迟
保持轨迹精度
```

达到30 Hz以后，再提高单帧计算速度不会增加相机输入帧率，但仍可能降低延迟、
功耗或为底盘导航和建图留出CPU预算。

## 13. 建议的优化实施顺序

| 顺序 | 工作 | 风险 | 预期价值 |
|---:|---|---|---|
| 1 | OpenCL分阶段profiling | 低 | 找到真实瓶颈 |
| 2 | 合并计数和输出回读 | 中 | 减少同步 |
| 3 | 候选溢出监控与动态容量 | 低 | 提高可靠性 |
| 4 | 构建时OpenCL可选 | 低 | 提高可移植性 |
| 5 | TUM ATE/RPE回归 | 低 | 确认算法质量 |
| 6 | GPU低阈值补点 | 中 | 减少剩余CPU FAST |
| 7 | 多层单次调度 | 中 | 减少提交开销 |
| 8 | pinned/zero-copy atlas | 中 | 减少传输 |
| 9 | GPU金字塔 | 高 | 扩大加速范围 |
| 10 | GPU方向和描述子 | 高 | 进一步释放CPU |

## 14. CPU/GPU对比操作

### GPU模式

```bash
/home/moki/orbslam_docker.sh restart
```

### CPU模式

```bash
/home/moki/orbslam_docker.sh stop

docker exec -d wheeltec_noetic bash -lc \
  'exec /home/start_camera_orbslam.sh orb_use_opencl:=false \
   > /tmp/camera_orbslam.log 2>&1'
```

CPU模式日志应包含：

```text
[OpenCLFast] disabled by ORB_SLAM3_OPENCL
```

完成对比后恢复GPU：

```bash
/home/moki/orbslam_docker.sh stop
/home/moki/orbslam_docker.sh start
```

## 15. 常用诊断命令

查看状态：

```bash
/home/moki/orbslam_docker.sh status
/home/moki/orbslam_docker.sh health
```

查看OpenCL日志：

```bash
docker exec wheeltec_noetic \
  grep OpenCLFast /tmp/camera_orbslam.log | tail -20
```

查看ORB输出频率：

```bash
rostopic hz /orb_slam3/all_points
rostopic hz /orb_slam3/tracked_points
rostopic hz /orb_slam3/camera_pose
```

查看Astra稠密点云频率：

```bash
rostopic hz /camera/depth_registered/points
```

查看CPU亲和性：

```bash
docker exec wheeltec_noetic bash -lc '
  p=$(pgrep -f "/orb_slam3_ros/ros_rgbd" | head -1)
  grep Cpus_allowed_list /proc/$p/status
'
```

检查共享库时应先加载ROS环境，否则 `ldd` 会把ROS库误报为not found：

```bash
docker exec wheeltec_noetic bash -lc '
  source /opt/ros/noetic/setup.bash
  export LD_LIBRARY_PATH=/home/orbslam3_ws/devel/lib:/home/wheeltec_robot/devel/lib:/opt/ros/noetic/lib:${LD_LIBRARY_PATH:-}
  ldd /home/orbslam3_ws/devel/.private/orb_slam3_ros/lib/orb_slam3_ros/ros_rgbd
'
```

## 16. 点云与OpenCL的关系

### `/orb_slam3/all_points`

发布代码：

```text
src/common.cc:222-227
```

数据来源：

```cpp
pSLAM->GetAllMapPoints()
```

这是ORB-SLAM3维护的全部有效稀疏地图点，坐标系为 `world`，再通过静态TF
显示到 `orb_map`。

### `/orb_slam3/tracked_points`

发布代码：

```text
src/common.cc:214-220
```

这是当前帧成功关联的地图点。

### `/camera/depth_registered/points`

发布节点：

```text
/camera/camera_nodelet_manager
```

它由 `depth_image_proc/point_cloud_xyzrgb` 根据注册深度和彩色图生成，与
ORB-SLAM3 OpenCL FAST没有直接关系。

因此：

```text
OpenCL FAST -> 更快完成跟踪 -> 更快发布ORB稀疏点云
```

不是：

```text
OpenCL FAST -> GPU直接生成Astra稠密点云
```

## 17. 推荐阅读顺序

第一次读代码，建议按以下顺序：

1. `config/AstraS_RGBD.yaml`
2. `launch/camera_orbslam.launch`
3. `src/ros_rgbd.cc`
4. `orb_slam3/src/Tracking.cc:1556-1598`
5. `orb_slam3/src/Frame.cc:418-425`
6. `orb_slam3/src/ORBextractor.cc:1133-1240`
7. `orb_slam3/src/ORBextractor.cc:785-940`
8. `orb_slam3/include/OpenCLFastSparse.h`
9. `orb_slam3/src/OpenCLFastSparse.cc:236-450`
10. `orb_slam3/src/OpenCLFastSparse.cc:452-717`
11. `src/common.cc:63-105`
12. `src/common.cc:214-363`

学习时先追踪“一帧图像如何流动”，再研究FAST kernel中的位掩码。

## 18. 建议练习

### 练习1：确认回退

关闭OpenCL运行，确认：

1. 日志出现disabled。
2. `/dev/mali0` 不再被ORB进程打开。
3. 点云仍然发布。
4. 频率回到CPU区间。

### 练习2：修改FAST阈值

分别测试：

```text
iniThFAST = 15, 20, 25
```

记录候选数、NMS输出、最终点云频率和跟踪稳定性。

### 练习3：增加overflow统计

不要直接扩大20000。先输出每层原始计数，确认什么场景会超限。

### 练习4：加入event profiling

分别测量上传、find、NMS和回读，画出每帧耗时构成。

### 练习5：TUM精度回归

用同一条TUM RGB-D序列分别运行CPU和GPU，比较ATE/RPE。这个练习能把
“跑得快”提升为“跑得快且结果可信”。

## 19. 当前代码管理

容器内权威仓库：

```text
/home/orbslam3_ws/src/orb_slam3_ros
```

查看状态：

```bash
/home/moki/orbslam_code.sh status
```

提交修改后建立宿主机Git bundle备份：

```bash
/home/moki/orbslam_code.sh backup
```

备份目录：

```text
/home/moki/orbslam_git_backups/
```

## 20. 最后的工程判断

当前实现是一个合适的第一阶段版本：

1. 加速范围有限但真实有效。
2. 对SLAM主体侵入小。
3. 能自动回退。
4. 已在实际RK3588和Astra S上稳定运行。
5. 端到端吞吐提升约20%。

下一步不应立刻重写全部ORB，而应先完成：

```text
profiling
减少同步
溢出监控
TUM精度回归
```

这四项完成后，才有足够数据决定继续GPU化低阈值FAST、图像金字塔还是
ORB描述子。

# RK3588 Mali OpenCL Acceleration

This branch adds an optional Mali-G610 OpenCL frontend to the existing
ORB-SLAM3 RGB-D pipeline. The SLAM backend, DBoW2 descriptors, octree
distribution, tracking, local mapping and loop closing remain unchanged.

## Branch

```bash
git switch feature/rk3588-opencl
```

## Accelerated Work

The GPU backend processes the FAST high-threshold path:

1. Pack all eight image-pyramid levels into one upload.
2. Detect FAST-9 candidates on Mali-G610.
3. Compute FAST scores and non-maximum suppression only for candidates.
4. Return sparse `(x, y, score)` keypoints to the CPU.
5. Run the original low-threshold CPU FAST only for empty grid cells.
6. Continue with the original octree, orientation and BRIEF descriptor code.

Set `orb_use_opencl:=false` to use the original CPU implementation.
Initialization failure also falls back to CPU automatically.

## Container Runtime

Run this on the RK3588 host after creating or recreating the container:

```bash
cd /home/moki/orbslam3_ws_from_docker/src/orb_slam3_ros
./tools/setup_rk3588_opencl.sh wheeltec_noetic
```

The script copies the host's ABI-compatible `libmali.so` into an isolated
container directory and installs an OpenCL ICD file. It intentionally avoids
the Ubuntu 24.04 `libmali-hook`, which requires a newer glibc than the ROS
Noetic Ubuntu 20.04 container.

Install build headers inside the container:

```bash
apt-get update
apt-get install -y ocl-icd-opencl-dev opencl-headers
```

## Build

```bash
docker exec -it wheeltec_noetic bash
source /opt/ros/noetic/setup.bash
cd /home/orbslam3_ws
catkin build orb_slam3_ros --jobs 2
```

## Run

GPU mode is the default:

```bash
/home/moki/orbslam_docker.sh restart
```

CPU comparison mode:

```bash
/home/moki/orbslam_docker.sh stop
docker exec -d wheeltec_noetic bash -lc \
  'exec /home/start_camera_orbslam.sh orb_use_opencl:=false \
   > /tmp/camera_orbslam.log 2>&1'
```

Confirm GPU execution:

```bash
docker exec wheeltec_noetic grep OpenCLFast /tmp/camera_orbslam.log
docker exec wheeltec_noetic bash -lc \
  'p=$(pgrep -f "/ros_rgbd " | head -n1); ls -l /proc/$p/fd | grep mali'
```

Expected evidence includes:

```text
[OpenCLFast] enabled sparse FAST on Mali-G610 r0p0
/dev/mali0
```

## Measured Result

Tested with Astra S RGB-D at 640x480 and ORB-SLAM3 pinned to RK3588 CPU
cores 4-7:

| Mode | ORB output | Pose delay | ORB process CPU |
|---|---:|---:|---:|
| CPU FAST | 18.9-19.6 Hz | about 0.114 s | about 105% |
| Mali OpenCL FAST | 22.2-24.3 Hz | about 0.110 s | about 102% |

The measured output-rate improvement was approximately 18-24%. Results vary
with scene texture, map size, motion and thermal state.

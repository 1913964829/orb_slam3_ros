#ifndef OPENCL_FAST_SPARSE_H
#define OPENCL_FAST_SPARSE_H

#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>

#include <opencv2/core.hpp>

#include <cstddef>
#include <string>
#include <vector>

namespace ORB_SLAM3
{

class OpenCLFast
{
public:
    OpenCLFast();
    ~OpenCLFast();

    bool IsAvailable() const;
    bool DetectPyramid(const std::vector<cv::Mat> &images,
                       int minThreshold,
                       std::vector<std::vector<cv::KeyPoint>> &keypoints);
    const std::string &DeviceName() const;

private:
    bool Initialize();
    bool EnsureBuffers(std::size_t imageBytes, std::size_t levelCount);
    bool Check(cl_int error, const char *operation);
    void Release();

    static constexpr int kMaxCandidatesPerLevel = 20000;

    bool mAvailable;
    cl_platform_id mPlatform;
    cl_device_id mDevice;
    cl_context mContext;
    cl_command_queue mQueue;
    cl_program mProgram;
    cl_kernel mFindKernel;
    cl_kernel mNmsKernel;
    cl_mem mImageBuffer;
    cl_mem mCandidateCountersBuffer;
    cl_mem mCandidatesBuffer;
    cl_mem mOutputCountersBuffer;
    cl_mem mOutputBuffer;
    std::size_t mImageCapacity;
    std::size_t mLevelCapacity;
    std::string mDeviceName;
    unsigned long mCalls;
    double mTotalMilliseconds;
    std::vector<unsigned char> mHostImage;
    std::vector<int> mCandidateCounters;
    std::vector<int> mOutputCounters;
    std::vector<int> mHostOutput;
};

} // namespace ORB_SLAM3

#endif

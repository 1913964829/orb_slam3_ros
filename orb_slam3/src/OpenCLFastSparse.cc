#include "OpenCLFastSparse.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>


namespace ORB_SLAM3
{

constexpr int OpenCLFast::kMaxCandidatesPerLevel;

namespace
{

// FAST masks, score and non-maximum suppression follow OpenCV's
// modules/features2d/src/opencl/fast.cl implementation (BSD-3-Clause).
const char *kFastKernelSource = R"CLC(
inline int corner_score(__global const uchar *image, int step)
{
    int offset;
    const int center = image[0];
    int dark_score = 0;
    int bright_score;
    int difference[16];

#define LOAD_PAIR(index, value) \
    offset = value; \
    difference[index] = (short)(center - image[offset]); \
    difference[index + 8] = (short)(center - image[-offset])

    LOAD_PAIR(0, 3);
    LOAD_PAIR(1, -step + 3);
    LOAD_PAIR(2, -step * 2 + 2);
    LOAD_PAIR(3, -step * 3 + 1);
    LOAD_PAIR(4, -step * 3);
    LOAD_PAIR(5, -step * 3 - 1);
    LOAD_PAIR(6, -step * 2 - 2);
    LOAD_PAIR(7, -step - 3);

#undef LOAD_PAIR

#pragma unroll
    for (int start = 0; start < 16; start += 2)
    {
        int value = min(
            difference[(start + 1) & 15],
            difference[(start + 2) & 15]);
        value = min(value, difference[(start + 3) & 15]);
        value = min(value, difference[(start + 4) & 15]);
        value = min(value, difference[(start + 5) & 15]);
        value = min(value, difference[(start + 6) & 15]);
        value = min(value, difference[(start + 7) & 15]);
        value = min(value, difference[(start + 8) & 15]);
        dark_score = max(
            dark_score,
            min(value, difference[start & 15]));
        dark_score = max(
            dark_score,
            min(value, difference[(start + 9) & 15]));
    }

    bright_score = -dark_score;
#pragma unroll
    for (int start = 0; start < 16; start += 2)
    {
        int value = max(
            difference[(start + 1) & 15],
            difference[(start + 2) & 15]);
        value = max(value, difference[(start + 3) & 15]);
        value = max(value, difference[(start + 4) & 15]);
        value = max(value, difference[(start + 5) & 15]);
        value = max(value, difference[(start + 6) & 15]);
        value = max(value, difference[(start + 7) & 15]);
        value = max(value, difference[(start + 8) & 15]);
        bright_score = min(
            bright_score,
            max(value, difference[start & 15]));
        bright_score = min(
            bright_score,
            max(value, difference[(start + 9) & 15]));
    }

    return -bright_score - 1;
}

__kernel void fast_find(
    __global const uchar *atlas,
    const int step,
    const int row_offset,
    const int rows,
    const int cols,
    const int level,
    const int threshold,
    const int max_candidates,
    volatile __global int *counters,
    __global int *candidates)
{
    const int x = get_global_id(0) + 3;
    const int y = get_global_id(1) + 3;
    if (x >= cols - 3 || y >= rows - 3)
        return;

    __global const uchar *image =
        atlas + (row_offset + y) * step + x;
    const int center = image[0];
    const int low = center - threshold;
    const int high = center + threshold;
    int offset;
    int first;
    int opposite;
    int dark_mask = 0;
    int bright_mask = 0;

#define UPDATE_MASK(index, value) \
    offset = value; \
    first = image[offset]; \
    opposite = image[-offset]; \
    dark_mask |= ((first < low) << index) | \
                 ((opposite < low) << (8 + index)); \
    bright_mask |= ((first > high) << index) | \
                   ((opposite > high) << (8 + index))

    UPDATE_MASK(0, 3);
    if ((dark_mask | bright_mask) == 0)
        return;
    UPDATE_MASK(2, -step * 2 + 2);
    UPDATE_MASK(4, -step * 3);
    UPDATE_MASK(6, -step * 2 - 2);

#define EVEN_MASK (1 + 4 + 16 + 64)
    if ((((dark_mask | (dark_mask >> 8)) & EVEN_MASK) != EVEN_MASK) &&
        (((bright_mask | (bright_mask >> 8)) & EVEN_MASK) != EVEN_MASK))
        return;

    UPDATE_MASK(1, -step + 3);
    UPDATE_MASK(3, -step * 3 + 1);
    UPDATE_MASK(5, -step * 3 - 1);
    UPDATE_MASK(7, -step - 3);

#undef UPDATE_MASK

    if ((((dark_mask | (dark_mask >> 8)) & 255) != 255) &&
        (((bright_mask | (bright_mask >> 8)) & 255) != 255))
        return;

    dark_mask |= dark_mask << 16;
    bright_mask |= bright_mask << 16;

#define DARK_RUN(index) \
    ((dark_mask & (511 << index)) == (511 << index))
#define BRIGHT_RUN(index) \
    ((bright_mask & (511 << index)) == (511 << index))

    if (DARK_RUN(0) + DARK_RUN(1) + DARK_RUN(2) + DARK_RUN(3) +
        DARK_RUN(4) + DARK_RUN(5) + DARK_RUN(6) + DARK_RUN(7) +
        DARK_RUN(8) + DARK_RUN(9) + DARK_RUN(10) + DARK_RUN(11) +
        DARK_RUN(12) + DARK_RUN(13) + DARK_RUN(14) + DARK_RUN(15) +
        BRIGHT_RUN(0) + BRIGHT_RUN(1) + BRIGHT_RUN(2) + BRIGHT_RUN(3) +
        BRIGHT_RUN(4) + BRIGHT_RUN(5) + BRIGHT_RUN(6) + BRIGHT_RUN(7) +
        BRIGHT_RUN(8) + BRIGHT_RUN(9) + BRIGHT_RUN(10) + BRIGHT_RUN(11) +
        BRIGHT_RUN(12) + BRIGHT_RUN(13) + BRIGHT_RUN(14) +
        BRIGHT_RUN(15) == 0)
        return;

#undef DARK_RUN
#undef BRIGHT_RUN

    const int index = atomic_inc(&counters[level]);
    if (index < max_candidates)
    {
        const int base =
            (level * max_candidates + index) * 2;
        candidates[base] = x;
        candidates[base + 1] = y;
    }
}

__kernel void fast_nms(
    __global const uchar *atlas,
    const int step,
    const int row_offset,
    const int rows,
    const int cols,
    const int level,
    const int candidate_count,
    const int max_candidates,
    __global const int *candidates,
    volatile __global int *output_counters,
    __global int *output)
{
    const int index = get_global_id(0);
    if (index >= candidate_count)
        return;

    const int candidate_base =
        (level * max_candidates + index) * 2;
    const int x = candidates[candidate_base];
    const int y = candidates[candidate_base + 1];
    __global const uchar *image =
        atlas + (row_offset + y) * step + x;
    const int score = corner_score(image, step);

    if ((x < 4 || score > corner_score(image - 1, step)) +
            (y < 4 || score > corner_score(image - step, step)) != 2)
        return;

    if ((x >= cols - 4 || score > corner_score(image + 1, step)) +
            (y >= rows - 4 || score > corner_score(image + step, step)) +
            (x < 4 || y < 4 ||
             score > corner_score(image - step - 1, step)) +
            (x >= cols - 4 || y < 4 ||
             score > corner_score(image - step + 1, step)) +
            (x < 4 || y >= rows - 4 ||
             score > corner_score(image + step - 1, step)) +
            (x >= cols - 4 || y >= rows - 4 ||
             score > corner_score(image + step + 1, step)) != 6)
        return;

    const int output_index = atomic_inc(&output_counters[level]);
    if (output_index < max_candidates)
    {
        const int output_base =
            (level * max_candidates + output_index) * 3;
        output[output_base] = x;
        output[output_base + 1] = y;
        output[output_base + 2] = score;
    }
}
)CLC";

bool EnvironmentDisablesOpenCL()
{
    const char *value = std::getenv("ORB_SLAM3_OPENCL");
    if (!value)
        return false;

    std::string setting(value);
    std::transform(
        setting.begin(), setting.end(), setting.begin(),
        [](unsigned char character) { return std::tolower(character); });
    return setting == "0" || setting == "false" ||
           setting == "off" || setting == "no";
}

std::size_t RoundUp(std::size_t value, std::size_t groupSize)
{
    return ((value + groupSize - 1) / groupSize) * groupSize;
}

} // namespace

OpenCLFast::OpenCLFast()
    : mAvailable(false),
      mPlatform(nullptr),
      mDevice(nullptr),
      mContext(nullptr),
      mQueue(nullptr),
      mProgram(nullptr),
      mFindKernel(nullptr),
      mNmsKernel(nullptr),
      mImageBuffer(nullptr),
      mCandidateCountersBuffer(nullptr),
      mCandidatesBuffer(nullptr),
      mOutputCountersBuffer(nullptr),
      mOutputBuffer(nullptr),
      mImageCapacity(0),
      mLevelCapacity(0),
      mCalls(0),
      mTotalMilliseconds(0.0)
{
    if (EnvironmentDisablesOpenCL())
    {
        std::cout << "[OpenCLFast] disabled by ORB_SLAM3_OPENCL" << std::endl;
        return;
    }
    mAvailable = Initialize();
}

OpenCLFast::~OpenCLFast()
{
    Release();
}

bool OpenCLFast::IsAvailable() const
{
    return mAvailable;
}

const std::string &OpenCLFast::DeviceName() const
{
    return mDeviceName;
}

bool OpenCLFast::Initialize()
{
    cl_uint platformCount = 0;
    cl_int error = clGetPlatformIDs(0, nullptr, &platformCount);
    if (error != CL_SUCCESS || platformCount == 0)
    {
        std::cerr << "[OpenCLFast] no OpenCL platform available ("
                  << error << ")" << std::endl;
        return false;
    }

    std::vector<cl_platform_id> platforms(platformCount);
    if (!Check(clGetPlatformIDs(
                   platformCount, platforms.data(), nullptr),
               "clGetPlatformIDs"))
        return false;

    for (cl_platform_id platform : platforms)
    {
        cl_uint deviceCount = 0;
        error = clGetDeviceIDs(
            platform, CL_DEVICE_TYPE_GPU, 0, nullptr, &deviceCount);
        if (error != CL_SUCCESS || deviceCount == 0)
            continue;

        std::vector<cl_device_id> devices(deviceCount);
        if (clGetDeviceIDs(
                platform, CL_DEVICE_TYPE_GPU, deviceCount,
                devices.data(), nullptr) == CL_SUCCESS)
        {
            mPlatform = platform;
            mDevice = devices.front();
            break;
        }
    }

    if (!mDevice)
    {
        std::cerr << "[OpenCLFast] no GPU OpenCL device available" << std::endl;
        return false;
    }

    std::size_t nameSize = 0;
    clGetDeviceInfo(mDevice, CL_DEVICE_NAME, 0, nullptr, &nameSize);
    if (nameSize > 1)
    {
        std::vector<char> name(nameSize);
        if (clGetDeviceInfo(
                mDevice, CL_DEVICE_NAME, name.size(), name.data(),
                nullptr) == CL_SUCCESS)
            mDeviceName.assign(name.data());
    }

    mContext = clCreateContext(
        nullptr, 1, &mDevice, nullptr, nullptr, &error);
    if (!Check(error, "clCreateContext"))
        return false;

    mQueue = clCreateCommandQueue(mContext, mDevice, 0, &error);
    if (!Check(error, "clCreateCommandQueue"))
        return false;

    const std::size_t sourceLength = std::strlen(kFastKernelSource);
    mProgram = clCreateProgramWithSource(
        mContext, 1, &kFastKernelSource, &sourceLength, &error);
    if (!Check(error, "clCreateProgramWithSource"))
        return false;

    error = clBuildProgram(
        mProgram, 1, &mDevice, "-cl-std=CL1.2", nullptr, nullptr);
    if (error != CL_SUCCESS)
    {
        std::size_t logSize = 0;
        clGetProgramBuildInfo(
            mProgram, mDevice, CL_PROGRAM_BUILD_LOG,
            0, nullptr, &logSize);
        std::vector<char> log(logSize + 1, '\0');
        clGetProgramBuildInfo(
            mProgram, mDevice, CL_PROGRAM_BUILD_LOG,
            logSize, log.data(), nullptr);
        std::cerr << "[OpenCLFast] kernel build failed: " << error
                  << "\n" << log.data() << std::endl;
        return false;
    }

    mFindKernel = clCreateKernel(mProgram, "fast_find", &error);
    if (!Check(error, "clCreateKernel(fast_find)"))
        return false;
    mNmsKernel = clCreateKernel(mProgram, "fast_nms", &error);
    if (!Check(error, "clCreateKernel(fast_nms)"))
        return false;

    std::cout << "[OpenCLFast] enabled sparse FAST on "
              << (mDeviceName.empty() ? "OpenCL GPU" : mDeviceName)
              << std::endl;
    return true;
}

bool OpenCLFast::EnsureBuffers(
    std::size_t imageBytes, std::size_t levelCount)
{
    cl_int error = CL_SUCCESS;
    if (imageBytes > mImageCapacity)
    {
        if (mImageBuffer)
            clReleaseMemObject(mImageBuffer);
        mImageBuffer = clCreateBuffer(
            mContext, CL_MEM_READ_ONLY, imageBytes, nullptr, &error);
        if (!Check(error, "clCreateBuffer(image)"))
            return false;
        mImageCapacity = imageBytes;
    }

    if (levelCount > mLevelCapacity)
    {
        if (mCandidateCountersBuffer)
            clReleaseMemObject(mCandidateCountersBuffer);
        if (mCandidatesBuffer)
            clReleaseMemObject(mCandidatesBuffer);
        if (mOutputCountersBuffer)
            clReleaseMemObject(mOutputCountersBuffer);
        if (mOutputBuffer)
            clReleaseMemObject(mOutputBuffer);

        const std::size_t counterBytes =
            levelCount * sizeof(cl_int);
        const std::size_t candidateBytes =
            levelCount * kMaxCandidatesPerLevel * 2 * sizeof(cl_int);
        const std::size_t outputBytes =
            levelCount * kMaxCandidatesPerLevel * 3 * sizeof(cl_int);

        mCandidateCountersBuffer = clCreateBuffer(
            mContext, CL_MEM_READ_WRITE, counterBytes, nullptr, &error);
        if (!Check(error, "clCreateBuffer(candidate counters)"))
            return false;
        mCandidatesBuffer = clCreateBuffer(
            mContext, CL_MEM_READ_WRITE, candidateBytes, nullptr, &error);
        if (!Check(error, "clCreateBuffer(candidates)"))
            return false;
        mOutputCountersBuffer = clCreateBuffer(
            mContext, CL_MEM_READ_WRITE, counterBytes, nullptr, &error);
        if (!Check(error, "clCreateBuffer(output counters)"))
            return false;
        mOutputBuffer = clCreateBuffer(
            mContext, CL_MEM_WRITE_ONLY, outputBytes, nullptr, &error);
        if (!Check(error, "clCreateBuffer(output)"))
            return false;
        mLevelCapacity = levelCount;
    }

    return true;
}

bool OpenCLFast::DetectPyramid(
    const std::vector<cv::Mat> &images,
    int minThreshold,
    std::vector<std::vector<cv::KeyPoint>> &keypoints)
{
    keypoints.clear();
    if (!mAvailable || images.empty())
        return false;

    const auto start = std::chrono::steady_clock::now();
    constexpr int levelGap = 8;
    int atlasWidth = 0;
    int atlasHeight = 0;
    std::vector<int> rowOffsets;
    rowOffsets.reserve(images.size());
    for (const cv::Mat &image : images)
    {
        if (image.empty() || image.type() != CV_8UC1)
            return false;
        atlasWidth = std::max(atlasWidth, image.cols);
        rowOffsets.push_back(atlasHeight);
        atlasHeight += image.rows + levelGap;
    }

    const std::size_t imageBytes =
        static_cast<std::size_t>(atlasWidth) * atlasHeight;
    mHostImage.resize(imageBytes);
    std::fill(mHostImage.begin(), mHostImage.end(), 0);
    for (std::size_t level = 0; level < images.size(); ++level)
    {
        const cv::Mat &image = images[level];
        unsigned char *destination =
            mHostImage.data() +
            static_cast<std::size_t>(rowOffsets[level]) * atlasWidth;
        for (int row = 0; row < image.rows; ++row)
        {
            std::memcpy(
                destination +
                    static_cast<std::size_t>(row) * atlasWidth,
                image.ptr(row),
                static_cast<std::size_t>(image.cols));
        }
    }

    if (!EnsureBuffers(imageBytes, images.size()))
    {
        mAvailable = false;
        return false;
    }

    mCandidateCounters.assign(images.size(), 0);
    mOutputCounters.assign(images.size(), 0);
    const std::size_t counterBytes =
        images.size() * sizeof(cl_int);

    if (!Check(clEnqueueWriteBuffer(
                   mQueue, mImageBuffer, CL_FALSE, 0, imageBytes,
                   mHostImage.data(), 0, nullptr, nullptr),
               "clEnqueueWriteBuffer(image)") ||
        !Check(clEnqueueWriteBuffer(
                   mQueue, mCandidateCountersBuffer, CL_FALSE,
                   0, counterBytes, mCandidateCounters.data(),
                   0, nullptr, nullptr),
               "clEnqueueWriteBuffer(candidate counters)") ||
        !Check(clEnqueueWriteBuffer(
                   mQueue, mOutputCountersBuffer, CL_FALSE,
                   0, counterBytes, mOutputCounters.data(),
                   0, nullptr, nullptr),
               "clEnqueueWriteBuffer(output counters)"))
    {
        mAvailable = false;
        return false;
    }

    const std::size_t localFind[2] = {16, 16};
    for (std::size_t level = 0; level < images.size(); ++level)
    {
        const int rows = images[level].rows;
        const int cols = images[level].cols;
        const int levelIndex = static_cast<int>(level);
        cl_int error = CL_SUCCESS;
        error |= clSetKernelArg(
            mFindKernel, 0, sizeof(cl_mem), &mImageBuffer);
        error |= clSetKernelArg(
            mFindKernel, 1, sizeof(int), &atlasWidth);
        error |= clSetKernelArg(
            mFindKernel, 2, sizeof(int), &rowOffsets[level]);
        error |= clSetKernelArg(
            mFindKernel, 3, sizeof(int), &rows);
        error |= clSetKernelArg(
            mFindKernel, 4, sizeof(int), &cols);
        error |= clSetKernelArg(
            mFindKernel, 5, sizeof(int), &levelIndex);
        error |= clSetKernelArg(
            mFindKernel, 6, sizeof(int), &minThreshold);
        error |= clSetKernelArg(
            mFindKernel, 7, sizeof(int), &kMaxCandidatesPerLevel);
        error |= clSetKernelArg(
            mFindKernel, 8, sizeof(cl_mem),
            &mCandidateCountersBuffer);
        error |= clSetKernelArg(
            mFindKernel, 9, sizeof(cl_mem), &mCandidatesBuffer);
        if (!Check(error, "clSetKernelArg(fast_find)"))
        {
            mAvailable = false;
            return false;
        }

        const std::size_t globalFind[2] = {
            RoundUp(
                static_cast<std::size_t>(std::max(cols - 6, 1)),
                localFind[0]),
            RoundUp(
                static_cast<std::size_t>(std::max(rows - 6, 1)),
                localFind[1])};
        if (!Check(clEnqueueNDRangeKernel(
                       mQueue, mFindKernel, 2, nullptr,
                       globalFind, localFind, 0, nullptr, nullptr),
                   "clEnqueueNDRangeKernel(fast_find)"))
        {
            mAvailable = false;
            return false;
        }
    }

    if (!Check(clEnqueueReadBuffer(
                   mQueue, mCandidateCountersBuffer, CL_TRUE,
                   0, counterBytes, mCandidateCounters.data(),
                   0, nullptr, nullptr),
               "clEnqueueReadBuffer(candidate counters)"))
    {
        mAvailable = false;
        return false;
    }

    constexpr std::size_t localNms = 64;
    for (std::size_t level = 0; level < images.size(); ++level)
    {
        const int candidateCount = std::min(
            mCandidateCounters[level], kMaxCandidatesPerLevel);
        if (candidateCount <= 0)
            continue;

        const int rows = images[level].rows;
        const int cols = images[level].cols;
        const int levelIndex = static_cast<int>(level);
        cl_int error = CL_SUCCESS;
        error |= clSetKernelArg(
            mNmsKernel, 0, sizeof(cl_mem), &mImageBuffer);
        error |= clSetKernelArg(
            mNmsKernel, 1, sizeof(int), &atlasWidth);
        error |= clSetKernelArg(
            mNmsKernel, 2, sizeof(int), &rowOffsets[level]);
        error |= clSetKernelArg(
            mNmsKernel, 3, sizeof(int), &rows);
        error |= clSetKernelArg(
            mNmsKernel, 4, sizeof(int), &cols);
        error |= clSetKernelArg(
            mNmsKernel, 5, sizeof(int), &levelIndex);
        error |= clSetKernelArg(
            mNmsKernel, 6, sizeof(int), &candidateCount);
        error |= clSetKernelArg(
            mNmsKernel, 7, sizeof(int), &kMaxCandidatesPerLevel);
        error |= clSetKernelArg(
            mNmsKernel, 8, sizeof(cl_mem), &mCandidatesBuffer);
        error |= clSetKernelArg(
            mNmsKernel, 9, sizeof(cl_mem), &mOutputCountersBuffer);
        error |= clSetKernelArg(
            mNmsKernel, 10, sizeof(cl_mem), &mOutputBuffer);
        if (!Check(error, "clSetKernelArg(fast_nms)"))
        {
            mAvailable = false;
            return false;
        }

        const std::size_t globalNms =
            RoundUp(static_cast<std::size_t>(candidateCount), localNms);
        if (!Check(clEnqueueNDRangeKernel(
                       mQueue, mNmsKernel, 1, nullptr,
                       &globalNms, &localNms, 0, nullptr, nullptr),
                   "clEnqueueNDRangeKernel(fast_nms)"))
        {
            mAvailable = false;
            return false;
        }
    }

    if (!Check(clEnqueueReadBuffer(
                   mQueue, mOutputCountersBuffer, CL_TRUE,
                   0, counterBytes, mOutputCounters.data(),
                   0, nullptr, nullptr),
               "clEnqueueReadBuffer(output counters)"))
    {
        mAvailable = false;
        return false;
    }

    keypoints.resize(images.size());
    for (std::size_t level = 0; level < images.size(); ++level)
    {
        const int outputCount = std::min(
            mOutputCounters[level], kMaxCandidatesPerLevel);
        std::vector<cv::KeyPoint> &levelKeypoints = keypoints[level];
        levelKeypoints.reserve(outputCount);
        if (outputCount <= 0)
            continue;

        mHostOutput.resize(
            static_cast<std::size_t>(outputCount) * 3);
        const std::size_t offset =
            static_cast<std::size_t>(level) *
            kMaxCandidatesPerLevel * 3 * sizeof(cl_int);
        const std::size_t bytes =
            static_cast<std::size_t>(outputCount) *
            3 * sizeof(cl_int);
        if (!Check(clEnqueueReadBuffer(
                       mQueue, mOutputBuffer, CL_TRUE,
                       offset, bytes, mHostOutput.data(),
                       0, nullptr, nullptr),
                   "clEnqueueReadBuffer(output)"))
        {
            mAvailable = false;
            return false;
        }

        for (int index = 0; index < outputCount; ++index)
        {
            const int x = mHostOutput[index * 3];
            const int y = mHostOutput[index * 3 + 1];
            const int score = mHostOutput[index * 3 + 2];
            if (x >= 0 && x < images[level].cols &&
                y >= 0 && y < images[level].rows)
            {
                levelKeypoints.emplace_back(
                    cv::Point2f(x, y), 7.0f, -1.0f,
                    static_cast<float>(score),
                    static_cast<int>(level));
            }
        }
    }
    const auto end = std::chrono::steady_clock::now();
    mTotalMilliseconds +=
        std::chrono::duration<double, std::milli>(
            end - start).count();
    ++mCalls;
    if (mCalls % 100 == 0)
    {
        int candidates = 0;
        int outputs = 0;
        for (std::size_t level = 0; level < images.size(); ++level)
        {
            candidates += std::min(
                mCandidateCounters[level], kMaxCandidatesPerLevel);
            outputs += std::min(
                mOutputCounters[level], kMaxCandidatesPerLevel);
        }
        std::cout
            << "[OpenCLFast] average sparse pyramid: "
            << (mTotalMilliseconds / static_cast<double>(mCalls))
            << " ms/frame, candidates=" << candidates
            << ", nms=" << outputs
            << " over " << mCalls << " frames" << std::endl;
    }

    return true;
}

bool OpenCLFast::Check(cl_int error, const char *operation)
{
    if (error == CL_SUCCESS)
        return true;
    std::cerr << "[OpenCLFast] " << operation
              << " failed with OpenCL error " << error << std::endl;
    return false;
}

void OpenCLFast::Release()
{
    if (mImageBuffer)
        clReleaseMemObject(mImageBuffer);
    if (mCandidateCountersBuffer)
        clReleaseMemObject(mCandidateCountersBuffer);
    if (mCandidatesBuffer)
        clReleaseMemObject(mCandidatesBuffer);
    if (mOutputCountersBuffer)
        clReleaseMemObject(mOutputCountersBuffer);
    if (mOutputBuffer)
        clReleaseMemObject(mOutputBuffer);
    if (mFindKernel)
        clReleaseKernel(mFindKernel);
    if (mNmsKernel)
        clReleaseKernel(mNmsKernel);
    if (mProgram)
        clReleaseProgram(mProgram);
    if (mQueue)
        clReleaseCommandQueue(mQueue);
    if (mContext)
        clReleaseContext(mContext);

    mImageBuffer = nullptr;
    mCandidateCountersBuffer = nullptr;
    mCandidatesBuffer = nullptr;
    mOutputCountersBuffer = nullptr;
    mOutputBuffer = nullptr;
    mFindKernel = nullptr;
    mNmsKernel = nullptr;
    mProgram = nullptr;
    mQueue = nullptr;
    mContext = nullptr;
    mAvailable = false;
}

} // namespace ORB_SLAM3

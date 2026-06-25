#include <System.h>

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{

bool LoadImages(
    const std::string &associationFile,
    std::vector<std::string> &rgbFiles,
    std::vector<std::string> &depthFiles,
    std::vector<double> &timestamps)
{
    std::ifstream input(associationFile);
    if (!input)
        return false;

    std::string line;
    while (std::getline(input, line))
    {
        if (line.empty() || line.front() == '#')
            continue;

        std::istringstream stream(line);
        double rgbTimestamp = 0.0;
        double depthTimestamp = 0.0;
        std::string rgbFile;
        std::string depthFile;
        if (!(stream >> rgbTimestamp >> rgbFile >>
              depthTimestamp >> depthFile))
            continue;

        timestamps.push_back(rgbTimestamp);
        rgbFiles.push_back(rgbFile);
        depthFiles.push_back(depthFile);
    }

    return !rgbFiles.empty() &&
           rgbFiles.size() == depthFiles.size() &&
           rgbFiles.size() == timestamps.size();
}

double Percentile(std::vector<double> values, double percentile)
{
    if (values.empty())
        return 0.0;

    std::sort(values.begin(), values.end());
    const double position =
        percentile * static_cast<double>(values.size() - 1);
    const std::size_t lower =
        static_cast<std::size_t>(std::floor(position));
    const std::size_t upper =
        static_cast<std::size_t>(std::ceil(position));
    const double fraction = position - static_cast<double>(lower);
    return values[lower] * (1.0 - fraction) +
           values[upper] * fraction;
}

const char *TrackingStateName(int state)
{
    switch (state)
    {
    case -1:
        return "SYSTEM_NOT_READY";
    case 0:
        return "NO_IMAGES_YET";
    case 1:
        return "NOT_INITIALIZED";
    case 2:
        return "OK";
    case 3:
        return "RECENTLY_LOST";
    case 4:
        return "LOST";
    case 5:
        return "OK_KLT";
    default:
        return "UNKNOWN";
    }
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 6)
    {
        std::cerr
            << "Usage: rgbd_tum_regression "
            << "vocabulary settings sequence association output_dir"
            << std::endl;
        return 2;
    }

    const std::string vocabulary = argv[1];
    const std::string settings = argv[2];
    const std::string sequence = argv[3];
    const std::string association = argv[4];
    const std::string outputDirectory = argv[5];

    std::vector<std::string> rgbFiles;
    std::vector<std::string> depthFiles;
    std::vector<double> timestamps;
    if (!LoadImages(
            association, rgbFiles, depthFiles, timestamps))
    {
        std::cerr << "Unable to load association file: "
                  << association << std::endl;
        return 3;
    }

    std::ofstream frameMetrics(
        outputDirectory + "/frame_metrics.csv");
    if (!frameMetrics)
    {
        std::cerr << "Unable to create frame metrics file" << std::endl;
        return 4;
    }
    frameMetrics
        << "index,timestamp,state,state_name,tracking_ms,"
        << "tracked_map_points\n";

    ORB_SLAM3::System slam(
        vocabulary,
        settings,
        ORB_SLAM3::System::RGBD,
        false);
    const float imageScale = slam.GetImageScale();

    std::vector<double> trackingMilliseconds;
    trackingMilliseconds.reserve(rgbFiles.size());
    std::map<int, std::size_t> stateCounts;

    const auto runStart = std::chrono::steady_clock::now();
    for (std::size_t index = 0; index < rgbFiles.size(); ++index)
    {
        cv::Mat rgb = cv::imread(
            sequence + "/" + rgbFiles[index],
            cv::IMREAD_UNCHANGED);
        cv::Mat depth = cv::imread(
            sequence + "/" + depthFiles[index],
            cv::IMREAD_UNCHANGED);
        if (rgb.empty() || depth.empty())
        {
            std::cerr << "Unable to load frame " << index << std::endl;
            slam.Shutdown();
            return 5;
        }

        if (imageScale != 1.0f)
        {
            const cv::Size size(
                cvRound(rgb.cols * imageScale),
                cvRound(rgb.rows * imageScale));
            cv::resize(rgb, rgb, size);
            cv::resize(depth, depth, size);
        }

        const auto frameStart = std::chrono::steady_clock::now();
        slam.TrackRGBD(rgb, depth, timestamps[index]);
        const auto frameEnd = std::chrono::steady_clock::now();
        const double trackingMs =
            std::chrono::duration<double, std::milli>(
                frameEnd - frameStart).count();
        trackingMilliseconds.push_back(trackingMs);

        const int state = slam.GetTrackingState();
        ++stateCounts[state];
        const std::size_t trackedPoints =
            slam.GetTrackedMapPoints().size();
        frameMetrics
            << index << ","
            << std::setprecision(17) << timestamps[index] << ","
            << state << ","
            << TrackingStateName(state) << ","
            << std::fixed << std::setprecision(6) << trackingMs << ","
            << trackedPoints << "\n";

        double frameInterval = 0.0;
        if (index + 1 < timestamps.size())
            frameInterval = timestamps[index + 1] - timestamps[index];
        else if (index > 0)
            frameInterval = timestamps[index] - timestamps[index - 1];

        const double trackingSeconds = trackingMs / 1000.0;
        if (frameInterval > trackingSeconds)
        {
            std::this_thread::sleep_for(
                std::chrono::duration<double>(
                    frameInterval - trackingSeconds));
        }
    }

    slam.Shutdown();
    const auto runEnd = std::chrono::steady_clock::now();

    slam.SaveTrajectoryTUM(
        outputDirectory + "/CameraTrajectory.txt");
    slam.SaveKeyFrameTrajectoryTUM(
        outputDirectory + "/KeyFrameTrajectory.txt");

    const double meanTrackingMs =
        std::accumulate(
            trackingMilliseconds.begin(),
            trackingMilliseconds.end(),
            0.0) /
        static_cast<double>(trackingMilliseconds.size());
    const double medianTrackingMs =
        Percentile(trackingMilliseconds, 0.5);
    const double p95TrackingMs =
        Percentile(trackingMilliseconds, 0.95);
    const double wallSeconds =
        std::chrono::duration<double>(runEnd - runStart).count();

    std::ofstream summary(outputDirectory + "/runner_summary.json");
    if (!summary)
    {
        std::cerr << "Unable to create runner summary" << std::endl;
        return 6;
    }

    summary << std::fixed << std::setprecision(9);
    summary << "{\n";
    summary << "  \"input_frames\": " << rgbFiles.size() << ",\n";
    summary << "  \"wall_seconds\": " << wallSeconds << ",\n";
    summary << "  \"tracking_ms_mean\": " << meanTrackingMs << ",\n";
    summary << "  \"tracking_ms_median\": " << medianTrackingMs << ",\n";
    summary << "  \"tracking_ms_p95\": " << p95TrackingMs << ",\n";
    summary << "  \"state_counts\": {\n";
    bool first = true;
    for (const auto &entry : stateCounts)
    {
        if (!first)
            summary << ",\n";
        summary << "    \"" << TrackingStateName(entry.first)
                << "\": " << entry.second;
        first = false;
    }
    summary << "\n  }\n";
    summary << "}\n";

    std::cout
        << "Regression run complete: frames=" << rgbFiles.size()
        << " median_tracking_ms=" << medianTrackingMs
        << " p95_tracking_ms=" << p95TrackingMs
        << " wall_seconds=" << wallSeconds
        << std::endl;
    return 0;
}

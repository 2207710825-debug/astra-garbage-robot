#include "vision6d/camera/config_io.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace {

using vision6d::readCameraConfig;

double percentile(std::vector<double> values, double probability) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const std::size_t index = static_cast<std::size_t>(std::ceil(
        probability * static_cast<double>(values.size()))) - 1;
    return values[std::min(index, values.size() - 1)];
}

std::string depthFormatName(openni::PixelFormat format) {
    if (format == openni::PIXEL_FORMAT_DEPTH_1_MM) {
        return "DEPTH_1_MM";
    }
    return "UNKNOWN(" + std::to_string(static_cast<int>(format)) + ")";
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc > 2) {
        std::cerr << "Usage: " << argv[0] << " [config.yaml]\n";
        return 64;
    }

    const std::string config_path =
        argc == 2 ? argv[1] : "config/astra.yaml";

    try {
        const vision6d::AstraConfig config = readCameraConfig(YAML::LoadFile(config_path));
        std::cout << "config.path=" << config_path << '\n'
                  << "config.color_device=" << config.color_device << '\n'
                  << "config.color=" << config.color_width << 'x'
                  << config.color_height << " @ " << config.fps << " FPS "
                  << config.color_fourcc << '\n'
                  << "config.depth=" << config.depth_width << 'x'
                  << config.depth_height << " @ " << config.fps
                  << " FPS DEPTH_1_MM\n"
                  << "config.depth_mirror=" << std::boolalpha
                  << config.depth_mirror << '\n'
                  << "config.enable_registration="
                  << config.enable_registration << '\n'
                  << "config.warmup_frames=" << config.warmup_frames << '\n'
                  << "config.capture_frames=" << config.capture_frames << '\n';

        vision6d::AstraCamera camera(config);
        camera.start();
        const vision6d::CameraActualMode& mode = camera.actualMode();
        const vision6d::CameraCalibration& calibration = camera.calibration();
        std::cout << "actual.color=" << mode.color_width << 'x'
                  << mode.color_height << " @ " << mode.color_fps << " FPS "
                  << mode.color_fourcc << '\n'
                  << "actual.depth=" << mode.depth_width << 'x'
                  << mode.depth_height << " @ " << mode.depth_fps << " FPS "
                  << depthFormatName(mode.depth_format) << '\n'
                  << "actual.registration_supported=" << std::boolalpha
                  << calibration.registration_supported << '\n'
                  << "actual.registration_enabled="
                  << calibration.registration_enabled << '\n'
                  << "actual.intrinsics_source="
                  << calibration.intrinsics_source << '\n'
                  << "actual.depth_output_intrinsics="
                  << "fx=" << calibration.depth_output.fx
                  << " fy=" << calibration.depth_output.fy
                  << " cx=" << calibration.depth_output.cx
                  << " cy=" << calibration.depth_output.cy << '\n';

        std::vector<double> valid_ratios;
        std::vector<double> host_deltas_ms;
        int successful_frames = 0;
        int failed_frames = 0;
        const auto capture_start = std::chrono::steady_clock::now();

        for (int attempt = 0; attempt < config.capture_frames; ++attempt) {
            vision6d::FrameBundle frame;
            std::string error;
            if (!camera.read(frame, error)) {
                ++failed_frames;
                std::cerr << "frame[" << attempt << "].error=" << error << '\n';
                continue;
            }

            if (frame.color_bgr.type() != CV_8UC3 ||
                frame.depth_mm.type() != CV_16UC1) {
                throw std::runtime_error("RGB-D frame types are invalid");
            }

            const cv::Mat valid_mask = frame.depth_mm > 0;
            const int valid_pixels = cv::countNonZero(valid_mask);
            const double valid_ratio = static_cast<double>(valid_pixels) /
                static_cast<double>(frame.depth_mm.total());
            valid_ratios.push_back(valid_ratio);

            double minimum_depth = 0.0;
            double maximum_depth = 0.0;
            if (valid_pixels > 0) {
                cv::minMaxLoc(
                    frame.depth_mm,
                    &minimum_depth,
                    &maximum_depth,
                    nullptr,
                    nullptr,
                    valid_mask);
            }

            const double host_delta_ms = std::abs(
                static_cast<double>(frame.depth_host_timestamp_ns -
                                    frame.color_host_timestamp_ns) /
                1'000'000.0);
            host_deltas_ms.push_back(host_delta_ms);
            ++successful_frames;

            if ((successful_frames % config.fps) == 0 ||
                successful_frames == 1) {
                std::cout << "frame.sequence=" << frame.sequence
                          << " color=" << frame.color_bgr.cols << 'x'
                          << frame.color_bgr.rows
                          << " depth=" << frame.depth_mm.cols << 'x'
                          << frame.depth_mm.rows
                          << " depth_device_us="
                          << frame.depth_device_timestamp_us
                          << " host_delta_ms=" << std::fixed
                          << std::setprecision(3) << host_delta_ms
                          << " valid_ratio=" << std::setprecision(4)
                          << valid_ratio
                          << " depth_min_mm=" << minimum_depth
                          << " depth_max_mm=" << maximum_depth << '\n';
            }
        }

        const double elapsed_seconds =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - capture_start)
                .count();
        camera.stop();

        const double mean_valid_ratio = valid_ratios.empty()
            ? 0.0
            : std::accumulate(valid_ratios.begin(), valid_ratios.end(), 0.0) /
                static_cast<double>(valid_ratios.size());
        const double mean_host_delta = host_deltas_ms.empty()
            ? 0.0
            : std::accumulate(
                  host_deltas_ms.begin(), host_deltas_ms.end(), 0.0) /
                static_cast<double>(host_deltas_ms.size());

        std::cout << "summary.frames.requested=" << config.capture_frames << '\n'
                  << "summary.frames.successful=" << successful_frames << '\n'
                  << "summary.frames.failed=" << failed_frames << '\n'
                  << "summary.elapsed_s=" << std::fixed << std::setprecision(3)
                  << elapsed_seconds << '\n'
                  << "summary.effective_fps="
                  << (elapsed_seconds > 0.0
                          ? static_cast<double>(successful_frames) /
                              elapsed_seconds
                          : 0.0)
                  << '\n'
                  << "summary.depth_valid_ratio.mean=" << std::setprecision(4)
                  << mean_valid_ratio << '\n'
                  << "summary.host_delta_ms.mean=" << std::setprecision(3)
                  << mean_host_delta << '\n'
                  << "summary.host_delta_ms.p50="
                  << percentile(host_deltas_ms, 0.50) << '\n'
                  << "summary.host_delta_ms.p95="
                  << percentile(host_deltas_ms, 0.95) << '\n'
                  << "summary.host_delta_ms.max="
                  << (host_deltas_ms.empty()
                          ? 0.0
                          : *std::max_element(
                                host_deltas_ms.begin(), host_deltas_ms.end()))
                  << '\n';

        return failed_frames == 0 && successful_frames == config.capture_frames
            ? 0
            : 2;
    } catch (const std::exception& error) {
        std::cerr << "fatal=" << error.what() << '\n';
        return 1;
    }
}

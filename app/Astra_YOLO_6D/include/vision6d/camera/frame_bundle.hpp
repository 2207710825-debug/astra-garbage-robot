#pragma once

#include <cstdint>

#include <opencv2/core/mat.hpp>

namespace vision6d {

struct FrameBundle {
    std::uint64_t sequence = 0;
    std::int64_t color_host_timestamp_ns = 0;
    std::uint64_t depth_device_timestamp_us = 0;
    std::int64_t depth_host_timestamp_ns = 0;
    cv::Mat color_bgr;
    cv::Mat depth_mm;
};

}  // namespace vision6d

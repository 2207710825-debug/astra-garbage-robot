#pragma once
#include "vision6d/camera/astra_camera.hpp"
#include <yaml-cpp/yaml.h>
namespace vision6d {
template <typename T>
T readValue(const YAML::Node& node, const char* key, const T& fallback) {
    const YAML::Node value = node[key];
    return value ? value.as<T>() : fallback;
}

inline AstraConfig readCameraConfig(const YAML::Node& node) {
    vision6d::AstraConfig config;
    config.color_device = readValue(node, "color_device", config.color_device);
    config.color_fourcc = readValue(node, "color_fourcc", config.color_fourcc);
    config.color_width = readValue(node, "color_width", config.color_width);
    config.color_height = readValue(node, "color_height", config.color_height);
    config.depth_width = readValue(node, "depth_width", config.depth_width);
    config.depth_height = readValue(node, "depth_height", config.depth_height);
    config.fps = readValue(node, "fps", config.fps);
    config.warmup_frames = readValue(node, "warmup_frames", config.warmup_frames);
    config.capture_frames = readValue(node, "capture_frames", config.capture_frames);
    config.depth_timeout_ms =
        readValue(node, "depth_timeout_ms", config.depth_timeout_ms);
    config.depth_mirror = readValue(node, "depth_mirror", config.depth_mirror);
    config.enable_registration =
        readValue(node, "enable_registration", config.enable_registration);
    return config;
}
} // namespace vision6d

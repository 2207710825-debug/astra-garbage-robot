#include "vision6d/camera/astra_camera.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {

template <typename T>
T readValue(const YAML::Node& node, const char* key, const T& fallback) {
    const YAML::Node value = node[key];
    return value ? value.as<T>() : fallback;
}

vision6d::AstraConfig loadCameraConfig(const YAML::Node& node) {
    vision6d::AstraConfig config;
    config.color_device = readValue(node, "color_device", config.color_device);
    config.color_fourcc = readValue(node, "color_fourcc", config.color_fourcc);
    config.color_width = readValue(node, "color_width", config.color_width);
    config.color_height = readValue(node, "color_height", config.color_height);
    config.depth_width = readValue(node, "depth_width", config.depth_width);
    config.depth_height = readValue(node, "depth_height", config.depth_height);
    config.fps = readValue(node, "fps", config.fps);
    config.warmup_frames = readValue(node, "warmup_frames", config.warmup_frames);
    config.depth_timeout_ms =
        readValue(node, "depth_timeout_ms", config.depth_timeout_ms);
    config.depth_mirror = readValue(node, "depth_mirror", config.depth_mirror);
    config.enable_registration =
        readValue(node, "enable_registration", config.enable_registration);
    return config;
}

struct SnapshotOptions {
    std::filesystem::path output_dir = "output/a4_snapshot";
    int selection_frames = 30;
    int preview_min_mm = 600;
    int preview_max_mm = 2000;
};

SnapshotOptions loadSnapshotOptions(const YAML::Node& node) {
    SnapshotOptions options;
    options.output_dir = readValue(
        node,
        "snapshot_output_dir",
        options.output_dir.string());
    options.selection_frames = readValue(
        node,
        "snapshot_selection_frames",
        options.selection_frames);
    options.preview_min_mm = readValue(
        node,
        "depth_preview_min_mm",
        options.preview_min_mm);
    options.preview_max_mm = readValue(
        node,
        "depth_preview_max_mm",
        options.preview_max_mm);

    if (options.selection_frames <= 0) {
        throw std::invalid_argument("snapshot_selection_frames must be positive");
    }
    if (options.preview_min_mm < 0 ||
        options.preview_max_mm <= options.preview_min_mm) {
        throw std::invalid_argument("Depth preview range is invalid");
    }
    return options;
}

cv::Mat makeDepthPreview(
    const cv::Mat& depth_mm,
    int minimum_mm,
    int maximum_mm) {
    cv::Mat normalized(depth_mm.size(), CV_8UC1, cv::Scalar(0));
    const double scale = 255.0 /
        static_cast<double>(maximum_mm - minimum_mm);

    for (int row = 0; row < depth_mm.rows; ++row) {
        const std::uint16_t* source = depth_mm.ptr<std::uint16_t>(row);
        std::uint8_t* destination = normalized.ptr<std::uint8_t>(row);
        for (int column = 0; column < depth_mm.cols; ++column) {
            const int depth = source[column];
            if (depth == 0) {
                continue;
            }
            const int clamped = std::clamp(depth, minimum_mm, maximum_mm);
            destination[column] = static_cast<std::uint8_t>(std::lround(
                static_cast<double>(clamped - minimum_mm) * scale));
        }
    }

    cv::Mat preview;
    cv::applyColorMap(normalized, preview, cv::COLORMAP_TURBO);
    preview.setTo(cv::Scalar(0, 0, 0), depth_mm == 0);
    return preview;
}

void requireImageWrite(
    const std::filesystem::path& path,
    const cv::Mat& image) {
    if (!cv::imwrite(path.string(), image)) {
        throw std::runtime_error("Failed to write image: " + path.string());
    }
}

void writeIntrinsics(
    cv::FileStorage& metadata,
    const std::string& key,
    const vision6d::CameraIntrinsics& intrinsics) {
    metadata << key << "{";
    metadata << "fx" << intrinsics.fx;
    metadata << "fy" << intrinsics.fy;
    metadata << "cx" << intrinsics.cx;
    metadata << "cy" << intrinsics.cy;
    metadata << "K_row_major" << "["
             << intrinsics.fx << 0.0 << intrinsics.cx
             << 0.0 << intrinsics.fy << intrinsics.cy
             << 0.0 << 0.0 << 1.0 << "]";
    metadata << "distortion_opencv_k1_k2_p1_p2_k3" << "[";
    for (double coefficient : intrinsics.distortion) {
        metadata << coefficient;
    }
    metadata << "]";
    metadata << "}";
}

void writeMetadata(
    const std::filesystem::path& path,
    const vision6d::FrameBundle& frame,
    const vision6d::CameraActualMode& mode,
    const vision6d::CameraCalibration& calibration,
    double valid_ratio,
    const SnapshotOptions& options) {
    cv::FileStorage metadata(path.string(), cv::FileStorage::WRITE);
    if (!metadata.isOpened()) {
        throw std::runtime_error("Failed to write metadata: " + path.string());
    }

    metadata << "stage" << "A4_rgbd_alignment_snapshot";
    metadata << "sequence" << std::to_string(frame.sequence);
    metadata << "depth_device_timestamp_us"
             << std::to_string(frame.depth_device_timestamp_us);
    metadata << "depth_unit_mm" << 1.0;
    metadata << "depth_valid_ratio" << valid_ratio;
    metadata << "color_resolution" << "["
             << mode.color_width << mode.color_height << "]";
    metadata << "depth_resolution" << "["
             << mode.depth_width << mode.depth_height << "]";
    metadata << "registration_supported" << calibration.registration_supported;
    metadata << "registration_enabled" << calibration.registration_enabled;
    metadata << "factory_parameters_valid"
             << calibration.factory_parameters_valid;
    metadata << "intrinsics_source" << calibration.intrinsics_source;
    metadata << "color_to_depth_extrinsics_valid"
             << calibration.color_to_depth_extrinsics_valid;
    metadata << "depth_output_frame"
             << (calibration.registration_enabled
                     ? "color_optical_frame"
                     : "depth_optical_frame");
    metadata << "preview_range_mm" << "["
             << options.preview_min_mm << options.preview_max_mm << "]";

    writeIntrinsics(metadata, "depth_raw_intrinsics", calibration.depth_raw);
    writeIntrinsics(metadata, "color_intrinsics", calibration.color);
    writeIntrinsics(metadata, "depth_output_intrinsics", calibration.depth_output);

    metadata << "color_to_depth_extrinsics" << "{";
    metadata << "rotation_row_major" << "[";
    for (double value : calibration.color_to_depth_rotation) {
        metadata << value;
    }
    metadata << "]";
    metadata << "translation_mm" << "[";
    for (double value : calibration.color_to_depth_translation_mm) {
        metadata << value;
    }
    metadata << "]";
    metadata << "}";
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc > 3) {
        std::cerr << "Usage: " << argv[0] << " [config.yaml [new_output_dir]]\n";
        return 64;
    }

    const std::string config_path =
        argc >= 2 ? argv[1] : "config/astra.yaml";

    try {
        const YAML::Node node = YAML::LoadFile(config_path);
        const vision6d::AstraConfig camera_config = loadCameraConfig(node);
        SnapshotOptions options = loadSnapshotOptions(node);
        if (argc == 3) {
            options.output_dir = argv[2];
            if (std::filesystem::exists(options.output_dir))
                throw std::runtime_error("Choose a new output directory for this view");
        }

        vision6d::AstraCamera camera(camera_config);
        camera.start();

        vision6d::FrameBundle best_frame;
        double best_valid_ratio = -1.0;
        for (int index = 0; index < options.selection_frames; ++index) {
            vision6d::FrameBundle frame;
            std::string error;
            if (!camera.read(frame, error)) {
                throw std::runtime_error(
                    "Snapshot frame " + std::to_string(index) +
                    " failed: " + error);
            }
            if (frame.color_bgr.type() != CV_8UC3 ||
                frame.depth_mm.type() != CV_16UC1) {
                throw std::runtime_error("RGB-D frame types are invalid");
            }

            const double valid_ratio =
                static_cast<double>(cv::countNonZero(frame.depth_mm > 0)) /
                static_cast<double>(frame.depth_mm.total());
            if (valid_ratio > best_valid_ratio) {
                best_valid_ratio = valid_ratio;
                best_frame = std::move(frame);
            }
        }

        const vision6d::CameraActualMode mode = camera.actualMode();
        const vision6d::CameraCalibration calibration = camera.calibration();
        camera.stop();

        if (best_valid_ratio <= 0) throw std::runtime_error("All depth samples are invalid");
        std::filesystem::create_directories(options.output_dir);
        const std::filesystem::path color_path = options.output_dir / "color.png";
        const std::filesystem::path depth_path =
            options.output_dir / "depth_raw_mm.png";
        const std::filesystem::path preview_path =
            options.output_dir / "depth_preview.png";
        const std::filesystem::path overlay_path =
            options.output_dir / "alignment_overlay.png";
        const std::filesystem::path metadata_path =
            options.output_dir / "metadata.yaml";

        const cv::Mat preview = makeDepthPreview(
            best_frame.depth_mm,
            options.preview_min_mm,
            options.preview_max_mm);
        cv::Mat blended;
        cv::addWeighted(best_frame.color_bgr, 0.60, preview, 0.40, 0.0, blended);
        cv::Mat overlay = best_frame.color_bgr.clone();
        blended.copyTo(overlay, best_frame.depth_mm > 0);

        requireImageWrite(color_path, best_frame.color_bgr);
        requireImageWrite(depth_path, best_frame.depth_mm);
        requireImageWrite(preview_path, preview);
        requireImageWrite(overlay_path, overlay);
        writeMetadata(
            metadata_path,
            best_frame,
            mode,
            calibration,
            best_valid_ratio,
            options);

        const cv::Mat saved_depth =
            cv::imread(depth_path.string(), cv::IMREAD_UNCHANGED);
        if (saved_depth.type() != CV_16UC1 ||
            saved_depth.size() != best_frame.depth_mm.size() ||
            cv::countNonZero(saved_depth != best_frame.depth_mm) != 0) {
            throw std::runtime_error(
                "Saved depth PNG did not preserve the original uint16 millimeters");
        }

        std::cout << std::fixed << std::setprecision(4)
                  << "snapshot.selection_frames=" << options.selection_frames << '\n'
                  << "snapshot.best_valid_ratio=" << best_valid_ratio << '\n'
                  << "snapshot.registration_supported=" << std::boolalpha
                  << calibration.registration_supported << '\n'
                  << "snapshot.registration_enabled="
                  << calibration.registration_enabled << '\n'
                  << "snapshot.factory_parameters_valid="
                  << calibration.factory_parameters_valid << '\n'
                  << "snapshot.intrinsics_source="
                  << calibration.intrinsics_source << '\n'
                  << "snapshot.depth_output_intrinsics="
                  << "fx=" << calibration.depth_output.fx
                  << " fy=" << calibration.depth_output.fy
                  << " cx=" << calibration.depth_output.cx
                  << " cy=" << calibration.depth_output.cy << '\n'
                  << "snapshot.output_dir="
                  << std::filesystem::absolute(options.output_dir).string() << '\n'
                  << "snapshot.depth_png_verified=CV_16UC1_exact\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "fatal=" << error.what() << '\n';
        return 1;
    }
}

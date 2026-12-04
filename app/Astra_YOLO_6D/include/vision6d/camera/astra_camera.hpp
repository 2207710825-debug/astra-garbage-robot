#pragma once

#include "vision6d/camera/frame_bundle.hpp"

#include <OpenNI.h>

#include <array>
#include <cstdint>
#include <string>

#include <opencv2/videoio.hpp>

namespace vision6d {

struct AstraConfig {
    std::string color_device = "/dev/video0";
    std::string color_fourcc = "MJPG";
    int color_width = 640;
    int color_height = 480;
    int depth_width = 640;
    int depth_height = 480;
    int fps = 30;
    int warmup_frames = 30;
    int capture_frames = 300;
    int depth_timeout_ms = 2000;
    bool depth_mirror = false;
    bool enable_registration = true;
};

struct CameraIntrinsics {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::array<double, 5> distortion{};
};

struct CameraCalibration {
    bool factory_parameters_valid = false;
    bool color_to_depth_extrinsics_valid = false;
    bool registration_supported = false;
    bool registration_enabled = false;
    std::string intrinsics_source;
    CameraIntrinsics depth_raw;
    CameraIntrinsics color;
    CameraIntrinsics depth_output;
    std::array<double, 9> color_to_depth_rotation{};
    std::array<double, 3> color_to_depth_translation_mm{};
};

struct CameraActualMode {
    int color_width = 0;
    int color_height = 0;
    double color_fps = 0.0;
    std::string color_fourcc;
    int depth_width = 0;
    int depth_height = 0;
    int depth_fps = 0;
    openni::PixelFormat depth_format = openni::PIXEL_FORMAT_DEPTH_1_MM;
};

class AstraCamera {
public:
    explicit AstraCamera(AstraConfig config);
    ~AstraCamera();

    AstraCamera(const AstraCamera&) = delete;
    AstraCamera& operator=(const AstraCamera&) = delete;

    void start();
    bool read(FrameBundle& bundle, std::string& error);
    void stop() noexcept;

    const CameraActualMode& actualMode() const noexcept;
    const CameraCalibration& calibration() const noexcept;

private:
    bool readOnce(FrameBundle& bundle, std::string& error);
    void loadCalibration();
    void startDepth();
    void startColor();

    AstraConfig config_;
    CameraActualMode actual_mode_;
    CameraCalibration calibration_;
    cv::VideoCapture color_capture_;
    openni::Device device_;
    openni::VideoStream depth_stream_;
    bool openni_initialized_ = false;
    bool device_opened_ = false;
    bool depth_started_ = false;
    bool started_ = false;
    std::uint64_t sequence_ = 0;
};

}  // namespace vision6d

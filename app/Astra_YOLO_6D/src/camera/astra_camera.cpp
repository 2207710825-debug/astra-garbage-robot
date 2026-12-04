#include "vision6d/camera/astra_camera.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace vision6d {
namespace {

std::int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string fourccString(int value) {
    std::string result(4, ' ');
    result[0] = static_cast<char>(value & 0xff);
    result[1] = static_cast<char>((value >> 8) & 0xff);
    result[2] = static_cast<char>((value >> 16) & 0xff);
    result[3] = static_cast<char>((value >> 24) & 0xff);
    return result;
}

int fourccValue(const std::string& value) {
    if (value.size() != 4) {
        throw std::invalid_argument("color_fourcc must contain exactly four characters");
    }
    return cv::VideoWriter::fourcc(value[0], value[1], value[2], value[3]);
}

void requireOpenNi(openni::Status status, const std::string& operation) {
    if (status != openni::STATUS_OK) {
        throw std::runtime_error(
            operation + ": " + openni::OpenNI::getExtendedError());
    }
}

CameraIntrinsics makeIntrinsics(
    const float intrinsics[4],
    const float distortion[5],
    double scale) {
    CameraIntrinsics result;
    result.fx = intrinsics[0] * scale;
    result.fy = intrinsics[1] * scale;
    result.cx = intrinsics[2] * scale;
    result.cy = intrinsics[3] * scale;

    // Orbbec stores [k1, k2, k3, p1, p2]. OpenCV uses
    // [k1, k2, p1, p2, k3].
    result.distortion = {
        distortion[0],
        distortion[1],
        distortion[3],
        distortion[4],
        distortion[2],
    };
    return result;
}

bool intrinsicsAreValid(const CameraIntrinsics& intrinsics) {
    return std::isfinite(intrinsics.fx) && intrinsics.fx > 0.0 &&
        std::isfinite(intrinsics.fy) && intrinsics.fy > 0.0 &&
        std::isfinite(intrinsics.cx) && std::isfinite(intrinsics.cy);
}

CameraIntrinsics makeFovIntrinsics(
    const openni::VideoStream& stream,
    int width,
    int height) {
    const double horizontal_fov = stream.getHorizontalFieldOfView();
    const double vertical_fov = stream.getVerticalFieldOfView();
    if (!std::isfinite(horizontal_fov) || horizontal_fov <= 0.0 ||
        !std::isfinite(vertical_fov) || vertical_fov <= 0.0) {
        throw std::runtime_error("OpenNI returned invalid camera field of view");
    }

    CameraIntrinsics result;
    result.fx = static_cast<double>(width) /
        (2.0 * std::tan(horizontal_fov / 2.0));
    result.fy = static_cast<double>(height) /
        (2.0 * std::tan(vertical_fov / 2.0));
    result.cx = (static_cast<double>(width) - 1.0) / 2.0;
    result.cy = (static_cast<double>(height) - 1.0) / 2.0;
    return result;
}

}  // namespace

AstraCamera::AstraCamera(AstraConfig config) : config_(std::move(config)) {}

AstraCamera::~AstraCamera() {
    stop();
}

void AstraCamera::start() {
    if (started_) {
        throw std::logic_error("AstraCamera is already started");
    }

    try {
        requireOpenNi(openni::OpenNI::initialize(), "OpenNI2 initialization failed");
        openni_initialized_ = true;
        startDepth();
        startColor();

        FrameBundle warmup;
        std::string error;
        for (int index = 0; index < config_.warmup_frames; ++index) {
            if (!readOnce(warmup, error)) {
                throw std::runtime_error(
                    "RGB-D warmup failed at frame " + std::to_string(index) +
                    ": " + error);
            }
        }

        sequence_ = 0;
        started_ = true;
    } catch (...) {
        stop();
        throw;
    }
}

void AstraCamera::startDepth() {
    requireOpenNi(device_.open(openni::ANY_DEVICE), "OpenNI2 device open failed");
    device_opened_ = true;

    const openni::SensorInfo* sensor_info =
        device_.getSensorInfo(openni::SENSOR_DEPTH);
    if (sensor_info == nullptr) {
        throw std::runtime_error("Astra device has no depth sensor");
    }

    openni::VideoMode selected_mode;
    bool mode_found = false;
    const openni::Array<openni::VideoMode>& modes =
        sensor_info->getSupportedVideoModes();
    for (int index = 0; index < modes.getSize(); ++index) {
        const openni::VideoMode& mode = modes[index];
        if (mode.getResolutionX() == config_.depth_width &&
            mode.getResolutionY() == config_.depth_height &&
            mode.getFps() == config_.fps &&
            mode.getPixelFormat() == openni::PIXEL_FORMAT_DEPTH_1_MM) {
            selected_mode = mode;
            mode_found = true;
            break;
        }
    }

    if (!mode_found) {
        throw std::runtime_error("Requested DEPTH_1_MM mode is not supported");
    }

    requireOpenNi(
        depth_stream_.create(device_, openni::SENSOR_DEPTH),
        "Depth stream creation failed");
    requireOpenNi(
        depth_stream_.setVideoMode(selected_mode),
        "Depth mode configuration failed");
    requireOpenNi(
        depth_stream_.setMirroringEnabled(config_.depth_mirror),
        "Depth mirroring configuration failed");

    calibration_.registration_supported =
        device_.isImageRegistrationModeSupported(
            openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR);
    if (config_.enable_registration && !calibration_.registration_supported) {
        throw std::runtime_error(
            "Depth-to-color registration was requested but is not supported");
    }

    const openni::ImageRegistrationMode requested_registration =
        config_.enable_registration
        ? openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR
        : openni::IMAGE_REGISTRATION_OFF;
    requireOpenNi(
        device_.setImageRegistrationMode(requested_registration),
        "Depth-to-color registration configuration failed");
    calibration_.registration_enabled =
        device_.getImageRegistrationMode() ==
        openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR;
    if (calibration_.registration_enabled != config_.enable_registration) {
        throw std::runtime_error(
            "Depth-to-color registration state does not match the configuration");
    }

    loadCalibration();
    requireOpenNi(depth_stream_.start(), "Depth stream start failed");
    depth_started_ = true;

    const openni::VideoMode actual = depth_stream_.getVideoMode();
    actual_mode_.depth_width = actual.getResolutionX();
    actual_mode_.depth_height = actual.getResolutionY();
    actual_mode_.depth_fps = actual.getFps();
    actual_mode_.depth_format = actual.getPixelFormat();
}

void AstraCamera::loadCalibration() {
    if (config_.depth_width * 3 != config_.depth_height * 4 ||
        config_.color_width * 3 != config_.color_height * 4) {
        throw std::runtime_error(
            "Factory calibration scaling currently requires 4:3 RGB and depth modes");
    }

    OBCameraParams parameters{};
    int data_size = static_cast<int>(sizeof(parameters));
    const openni::Status calibration_status = device_.getProperty(
        openni::OBEXTENSION_ID_CAM_PARAMS,
        &parameters,
        &data_size);

    const double depth_scale =
        static_cast<double>(config_.depth_width) / 640.0;
    const double color_scale =
        static_cast<double>(config_.color_width) / 640.0;
    const CameraIntrinsics factory_depth =
        makeIntrinsics(parameters.l_intr_p, parameters.l_k, depth_scale);
    const CameraIntrinsics factory_color =
        makeIntrinsics(parameters.r_intr_p, parameters.r_k, color_scale);
    calibration_.factory_parameters_valid =
        calibration_status == openni::STATUS_OK &&
        data_size == static_cast<int>(sizeof(parameters)) &&
        intrinsicsAreValid(factory_depth) &&
        intrinsicsAreValid(factory_color);

    if (calibration_.factory_parameters_valid) {
        calibration_.depth_raw = factory_depth;
        calibration_.color = factory_color;
        calibration_.intrinsics_source = "factory_device_property";
    } else {
        calibration_.depth_raw = makeFovIntrinsics(
            depth_stream_,
            config_.depth_width,
            config_.depth_height);

        const openni::SensorInfo* color_sensor_info =
            device_.getSensorInfo(openni::SENSOR_COLOR);
        if (color_sensor_info == nullptr) {
            throw std::runtime_error(
                "Factory calibration is invalid and no OpenNI color sensor is available");
        }

        openni::VideoMode color_mode;
        bool color_mode_found = false;
        const openni::Array<openni::VideoMode>& color_modes =
            color_sensor_info->getSupportedVideoModes();
        for (int index = 0; index < color_modes.getSize(); ++index) {
            const openni::VideoMode& mode = color_modes[index];
            if (mode.getResolutionX() == config_.color_width &&
                mode.getResolutionY() == config_.color_height &&
                mode.getFps() == config_.fps &&
                mode.getPixelFormat() == openni::PIXEL_FORMAT_RGB888) {
                color_mode = mode;
                color_mode_found = true;
                break;
            }
        }
        if (!color_mode_found) {
            throw std::runtime_error(
                "No matching OpenNI RGB888 mode is available for FOV calibration");
        }

        openni::VideoStream color_geometry_stream;
        requireOpenNi(
            color_geometry_stream.create(device_, openni::SENSOR_COLOR),
            "Color geometry stream creation failed");
        requireOpenNi(
            color_geometry_stream.setVideoMode(color_mode),
            "Color geometry mode configuration failed");
        calibration_.color = makeFovIntrinsics(
            color_geometry_stream,
            config_.color_width,
            config_.color_height);
        color_geometry_stream.destroy();
        calibration_.intrinsics_source = "openni_fov_approximation";
    }

    calibration_.depth_output = calibration_.registration_enabled
        ? calibration_.color
        : calibration_.depth_raw;

    for (std::size_t index = 0;
         index < calibration_.color_to_depth_rotation.size();
         ++index) {
        calibration_.color_to_depth_rotation[index] = parameters.r2l_r[index];
    }
    for (std::size_t index = 0;
         index < calibration_.color_to_depth_translation_mm.size();
         ++index) {
        calibration_.color_to_depth_translation_mm[index] =
            parameters.r2l_t[index];
    }

    calibration_.color_to_depth_extrinsics_valid = true;
    for (double value : calibration_.color_to_depth_rotation) {
        calibration_.color_to_depth_extrinsics_valid =
            calibration_.color_to_depth_extrinsics_valid &&
            std::isfinite(value);
    }
    for (double value : calibration_.color_to_depth_translation_mm) {
        calibration_.color_to_depth_extrinsics_valid =
            calibration_.color_to_depth_extrinsics_valid &&
            std::isfinite(value);
    }
}

void AstraCamera::startColor() {
    if (!color_capture_.open(config_.color_device, cv::CAP_V4L2)) {
        throw std::runtime_error(
            "Cannot open color device " + config_.color_device);
    }

    color_capture_.set(cv::CAP_PROP_FOURCC, fourccValue(config_.color_fourcc));
    color_capture_.set(cv::CAP_PROP_FRAME_WIDTH, config_.color_width);
    color_capture_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.color_height);
    color_capture_.set(cv::CAP_PROP_FPS, config_.fps);

    actual_mode_.color_width =
        static_cast<int>(std::lround(color_capture_.get(cv::CAP_PROP_FRAME_WIDTH)));
    actual_mode_.color_height =
        static_cast<int>(std::lround(color_capture_.get(cv::CAP_PROP_FRAME_HEIGHT)));
    actual_mode_.color_fps = color_capture_.get(cv::CAP_PROP_FPS);
    actual_mode_.color_fourcc = fourccString(
        static_cast<int>(color_capture_.get(cv::CAP_PROP_FOURCC)));

    if (actual_mode_.color_width != config_.color_width ||
        actual_mode_.color_height != config_.color_height) {
        throw std::runtime_error(
            "Color device rejected the requested resolution: actual=" +
            std::to_string(actual_mode_.color_width) + "x" +
            std::to_string(actual_mode_.color_height));
    }
}

bool AstraCamera::read(FrameBundle& bundle, std::string& error) {
    if (!started_) {
        error = "AstraCamera is not started";
        return false;
    }
    return readOnce(bundle, error);
}

bool AstraCamera::readOnce(FrameBundle& bundle, std::string& error) {
    cv::Mat color;
    if (!color_capture_.read(color) || color.empty()) {
        error = "Color frame read failed";
        return false;
    }
    const std::int64_t color_timestamp_ns = steadyNowNs();

    openni::VideoStream* streams[] = {&depth_stream_};
    int ready_index = -1;
    const openni::Status wait_status = openni::OpenNI::waitForAnyStream(
        streams, 1, &ready_index, config_.depth_timeout_ms);
    if (wait_status != openni::STATUS_OK || ready_index != 0) {
        error = "Depth frame wait timed out";
        return false;
    }

    openni::VideoFrameRef depth_frame;
    if (depth_stream_.readFrame(&depth_frame) != openni::STATUS_OK ||
        !depth_frame.isValid()) {
        error = "Depth frame read failed";
        return false;
    }
    const std::int64_t depth_timestamp_ns = steadyNowNs();

    if (depth_frame.getWidth() != config_.depth_width ||
        depth_frame.getHeight() != config_.depth_height) {
        error = "Depth frame resolution changed unexpectedly";
        return false;
    }

    const int expected_bytes =
        config_.depth_width * config_.depth_height *
        static_cast<int>(sizeof(std::uint16_t));
    if (depth_frame.getDataSize() != expected_bytes) {
        error = "Depth frame byte count is invalid";
        return false;
    }

    bundle.sequence = sequence_++;
    bundle.color_host_timestamp_ns = color_timestamp_ns;
    bundle.depth_device_timestamp_us = depth_frame.getTimestamp();
    bundle.depth_host_timestamp_ns = depth_timestamp_ns;
    bundle.color_bgr = std::move(color);
    bundle.depth_mm = cv::Mat(
                          config_.depth_height,
                          config_.depth_width,
                          CV_16UC1,
                          const_cast<void*>(depth_frame.getData()))
                          .clone();
    error.clear();
    return true;
}

void AstraCamera::stop() noexcept {
    started_ = false;
    color_capture_.release();

    if (depth_started_) {
        depth_stream_.stop();
        depth_started_ = false;
    }
    if (depth_stream_.isValid()) {
        depth_stream_.destroy();
    }
    if (device_opened_) {
        device_.close();
        device_opened_ = false;
    }
    if (openni_initialized_) {
        openni::OpenNI::shutdown();
        openni_initialized_ = false;
    }
}

const CameraActualMode& AstraCamera::actualMode() const noexcept {
    return actual_mode_;
}

const CameraCalibration& AstraCamera::calibration() const noexcept {
    return calibration_;
}

}  // namespace vision6d

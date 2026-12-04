#include "vision6d/camera/config_io.hpp"
#include <opencv2/imgcodecs.hpp>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <csignal>
#include <cstdint>

namespace fs = std::filesystem;
using Json = nlohmann::json;

static volatile std::sig_atomic_t stopRequested = 0;

static void requestStop(int) {
    stopRequested = 1;
}

static std::ofstream openOutput(const fs::path& path) {
    std::ofstream file(path);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    return file;
}

int main(int argc, char** argv) {
    try {
        if (argc != 4) throw std::runtime_error("Usage: vision6d_slam_record CONFIG NEW_SEQUENCE FRAME_COUNT");
        const auto config = vision6d::readCameraConfig(YAML::LoadFile(argv[1]));
        const fs::path root = argv[2];
        const int count = std::stoi(argv[3]);
        if ((count != 0 && count < 2) || !config.enable_registration || config.depth_mirror ||
            config.depth_width != config.color_width || config.depth_height != config.color_height)
            throw std::runtime_error("Need 0 (continuous) or >=2 frames and equal-size unmirrored D2C streams");
        if (count == 0 && std::signal(SIGINT, requestStop) == SIG_ERR)
            throw std::runtime_error("Could not register stop signal");
        if (fs::exists(root)) throw std::runtime_error("Choose a new sequence directory");
        vision6d::AstraCamera camera(config);
        camera.start();
        const auto cal = camera.calibration();
        const auto k = cal.depth_output;
        if (!cal.registration_enabled) throw std::runtime_error("D2C inactive");
        if (!fs::create_directories(root)) throw std::runtime_error("Sequence already exists");
        fs::create_directory(root/"rgb");
        fs::create_directory(root/"depth");
        Json info = {{"resolution",{config.color_width,config.color_height}},
                     {"K",{{k.fx,0,k.cx},{0,k.fy,k.cy},{0,0,1}}},
                     {"distortion",k.distortion},{"depth_unit_m",0.001},
                     {"registration_enabled",true},{"intrinsics_source",cal.intrinsics_source},
                     {"pairing","sequential_host_arrival"},{"frame","color_optical_frame"}};
        openOutput(root/"camera.json") << info.dump(2) << std::endl;
        auto manifest = openOutput(root/"frames.jsonl");
        auto associations = openOutput(root/"associations.txt");
        std::uint64_t i = 0;
        for (; !stopRequested && (count == 0 || i < static_cast<std::uint64_t>(count)); ++i) {
            vision6d::FrameBundle frame;
            std::string error;
            if (!camera.read(frame,error)) {
                if (stopRequested) break;
                throw std::runtime_error(error);
            }
            std::ostringstream name;
            name << std::setfill('0') << std::setw(6) << i << ".png";
            const std::string rgb="rgb/"+name.str(), depth="depth/"+name.str();
            if (frame.color_bgr.type()!=CV_8UC3 || frame.depth_mm.type()!=CV_16UC1 ||
                frame.color_bgr.size()!=frame.depth_mm.size()) throw std::runtime_error("Invalid frame layout");
            const std::vector<int> options={cv::IMWRITE_PNG_COMPRESSION,1};
            if (!cv::imwrite((root/rgb).string(),frame.color_bgr,options) ||
                !cv::imwrite((root/depth).string(),frame.depth_mm,options)) throw std::runtime_error("PNG write failed");
            Json record={{"id",i},{"rgb",rgb},{"depth",depth},{"color_ns",frame.color_host_timestamp_ns},
                {"depth_ns",frame.depth_host_timestamp_ns},{"depth_device_us",frame.depth_device_timestamp_us}};
            manifest << record.dump() << std::endl;
            associations << std::fixed << std::setprecision(9) << frame.color_host_timestamp_ns*1e-9 << " "
                         << rgb << " " << frame.depth_host_timestamp_ns*1e-9 << " " << depth << std::endl;
            std::cout << "@frame " << record.dump() << std::endl;
        }
        camera.stop();
        openOutput(root/"complete.json") << Json{{"frames",i}}.dump() << std::endl;
    } catch (const std::exception& e) { std::cerr << "recorder: " << e.what() << '\n'; return 1; }
}

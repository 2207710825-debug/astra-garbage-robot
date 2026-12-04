#include <OpenNI.h>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <string>

int main() {
    const Eigen::Vector3f point(1.0F, 2.0F, 2.0F);
    const YAML::Node config = YAML::Load("pipeline: astra_yolo_seg\n");
    const nlohmann::json report = {
        {"pipeline", config["pipeline"].as<std::string>()},
        {"opencv", CV_VERSION},
        {"point_norm", point.norm()},
    };

    if (std::abs(point.norm() - 3.0F) > 1e-6F) {
        spdlog::error("Eigen smoke check failed");
        return 1;
    }

    const openni::Status status = openni::OpenNI::initialize();
    if (status != openni::STATUS_OK) {
        spdlog::error("OpenNI2 initialization failed: {}", openni::OpenNI::getExtendedError());
        return 2;
    }

    spdlog::info("Environment smoke check passed: {}", report.dump());
    openni::OpenNI::shutdown();
    return 0;
}


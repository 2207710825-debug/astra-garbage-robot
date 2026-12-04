#pragma once
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <vector>

namespace pose {
using Vec = Eigen::Vector3d;
using Cloud = std::vector<Vec>;
using Json = nlohmann::json;
struct Basis {
    Vec center, eigenvalues;
    Eigen::Matrix3d axes;
};
Basis principalAxes(const Cloud& points);
Json matrixRows(const Eigen::MatrixXd& matrix);
Json registerTemplate(const Cloud& model, const Cloud& observed, double gate,
                      double min_overlap, double max_rmse);
} // namespace pose

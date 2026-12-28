#pragma once

#include <array>
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

namespace odin_ros_driver {

// T_AB maps points from frame B to frame A. All translations are in metres.
struct OdinExtrinsics {
    Eigen::Matrix4d T_il = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_cl;
    Eigen::Matrix4d T_lc;
    Eigen::Matrix4d T_ic;

    explicit OdinExtrinsics(const YAML::Node& calibration) {
        // Odin1 fixed IMU-LiDAR offset and per-device camera calibration.
        T_il.block<3, 1>(0, 3) << -0.02663, 0.03447, 0.02174;
        const auto values = calibration["Tcl_0"].as<std::array<double, 16>>();
        T_cl = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(values.data());
        T_lc = T_cl.inverse();
        T_ic = T_il * T_lc;
    }
};

}  // namespace odin_ros_driver

#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <string>

namespace odin_ros_driver {

// Preserve editable workspace defaults. Installed-only deployments use package share.
inline std::string DefaultConfigFile() {
    const auto source = std::filesystem::path(__FILE__).parent_path().parent_path()
                      / "config/control_command.yaml";
    if (std::filesystem::exists(source)) return source.string();
    return ament_index_cpp::get_package_share_directory("odin_ros_driver")
        + "/config/control_command.yaml";
}

}

#pragma once

#include <cstdlib>
#include <iostream>
#include <string>

namespace carla {
namespace ros2 {

inline int GetRosDomainId() {
    int domain_id = 0;
    const char* env = std::getenv("ROS_DOMAIN_ID");
    if (env != nullptr) {
        try {
            domain_id = std::stoi(env);
        } catch (const std::exception& e) {
            std::cerr << "[ROS2] Invalid ROS_DOMAIN_ID '" << env
                      << "', falling back to 0" << std::endl;
        }
    }
    return domain_id;
}

} // namespace ros2
} // namespace carla
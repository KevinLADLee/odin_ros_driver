#pragma once

#include <stdexcept>
#include <string>
#include <utility>

namespace odin_ros_driver {

// Frame IDs are message data; a ROS node namespace does not prefix them.
class FrameNames {
public:
    explicit FrameNames(std::string prefix = "") : prefix_(std::move(prefix)) {
        if (prefix_.find_first_not_of(
                "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")
            != std::string::npos) {
            throw std::invalid_argument("frame_prefix must use only letters, digits and underscores");
        }
    }

    std::string get(const char* name) const { return prefix_ + name; }

private:
    std::string prefix_;
};

}  // namespace odin_ros_driver

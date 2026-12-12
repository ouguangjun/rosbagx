#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>

namespace rosbagx {

class Error : public std::runtime_error {
public:
    explicit Error(std::string message, std::uint64_t offset = 0)
        : std::runtime_error(offset == 0 ? std::move(message)
                                         : std::move(message) + " (offset " +
                                               std::to_string(offset) + ")"),
          offset_(offset) {}

    std::uint64_t offset() const noexcept { return offset_; }

private:
    std::uint64_t offset_;
};

}  // namespace rosbagx

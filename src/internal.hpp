#pragma once

#include "rosbagx/bag_reader.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rosbagx::detail {

inline std::string short_type(std::string name) {
    const auto pos = name.find("/msg/");
    if (pos != std::string::npos) name.erase(pos, 4);
    return name;
}

void open_sqlite(BagInfo& info, std::vector<ConnectionInfo>& connections);
void sqlite_statistics(BagInfo& info, std::vector<ConnectionInfo>& connections);
void read_sqlite(const BagInfo& info, const std::vector<ConnectionInfo>& connections,
                 const MessageFilter& filter,
                 const std::function<bool(const ConnectionInfo&, Timestamp, const std::uint8_t*, std::size_t)>& visit);

void decompress_chunk(const std::string& compression, const std::vector<std::uint8_t>& input,
                      std::vector<std::uint8_t>& output);

}  // namespace rosbagx::detail

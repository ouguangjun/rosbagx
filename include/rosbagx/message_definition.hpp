#pragma once

#include "rosbagx/bag_reader.hpp"
#include "rosbagx/dynamic_value.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace rosbagx {

enum class PrimitiveType {
    None,
    Bool,
    Int8,
    UInt8,
    Int16,
    UInt16,
    Int32,
    UInt32,
    Int64,
    UInt64,
    Float32,
    Float64,
    String,
    Time,
    Duration
};

struct FieldSchema {
    std::string name;
    std::string type_name;
    PrimitiveType primitive = PrimitiveType::None;
    bool is_array = false;
    bool is_fixed_array = false;
    std::size_t array_size = 0;
    std::string declared_type;  // Original .msg spelling, including array dimensions and bounds.
};

struct MessageSchema {
    std::string type_name;
    std::vector<FieldSchema> fields;
};

class MessageDecoder {
public:
    explicit MessageDecoder(const ConnectionInfo& connection);
    ~MessageDecoder();
    MessageDecoder(MessageDecoder&&) noexcept;
    MessageDecoder& operator=(MessageDecoder&&) noexcept;
    MessageDecoder(const MessageDecoder&) = delete;
    MessageDecoder& operator=(const MessageDecoder&) = delete;

    const MessageSchema& root_schema() const;
    const MessageSchema& schema(const std::string& type_name) const;
    DynamicValue decode(const std::uint8_t* data, std::size_t size) const;
    DynamicValue decode(const MessageView& message) const {
        return decode(message.data(), message.size());
    }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace rosbagx

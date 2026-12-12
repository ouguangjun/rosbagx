#pragma once

#include "rosbagx/dynamic_value.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace rosbagx {

namespace detail { struct DecoderCache; }

enum class Storage { Ros1, Sqlite3 };

struct ConnectionInfo {
    std::uint32_t id = 0;
    std::string topic;
    std::string datatype;
    std::string md5sum;
    std::string message_definition;
    std::uint64_t message_count = 0;
    std::string serialization_format = "ros1";
};

struct BagInfo {
    std::string path;
    int major_version = 0;
    int minor_version = 0;
    std::uint64_t file_size = 0;
    std::uint64_t message_count = 0;
    std::uint32_t chunk_count = 0;
    bool indexed = false;
    Timestamp start_time{};
    Timestamp end_time{};
    std::vector<std::string> compression_types;
    Storage storage = Storage::Ros1;
};

struct MessageFilter {
    std::vector<std::string> topics;
    std::uint64_t start_time_ns = 0;
    std::uint64_t end_time_ns = std::numeric_limits<std::uint64_t>::max();
};

class MessageView {
public:
    const ConnectionInfo& connection() const noexcept { return *connection_; }
    const std::string& topic() const noexcept { return connection_->topic; }
    const std::string& datatype() const noexcept { return connection_->datatype; }
    Timestamp timestamp() const noexcept { return timestamp_; }
    const std::uint8_t* data() const noexcept { return data_; }
    std::size_t size() const noexcept { return size_; }

    DynamicValue decode() const;

    std::vector<std::uint8_t> copy_data() const {
        return std::vector<std::uint8_t>(data_, data_ + size_);
    }

private:
    friend class BagReader;
    MessageView(const ConnectionInfo& connection, Timestamp timestamp,
                const std::uint8_t* data, std::size_t size, detail::DecoderCache& cache)
        : cache_(&cache), connection_(&connection), timestamp_(timestamp), data_(data), size_(size) {}

    detail::DecoderCache* cache_;
    const ConnectionInfo* connection_;
    Timestamp timestamp_;
    const std::uint8_t* data_;
    std::size_t size_;
};

class BagReader {
public:
    using MessageCallback = std::function<bool(const MessageView&)>;

    explicit BagReader(std::string path);
    ~BagReader();
    BagReader(BagReader&&) noexcept;
    BagReader& operator=(BagReader&&) noexcept;
    BagReader(const BagReader&) = delete;
    BagReader& operator=(const BagReader&) = delete;

    // Unindexed ROS 1 files can introduce topics during iteration.
    bool topics_known() const noexcept;
    bool has_topic(const std::string& topic) const;
    const BagInfo& info() const;
    // Pass false to inspect definitions without scanning SQLite for message counts.
    const std::vector<ConnectionInfo>& connections(bool with_counts = true) const;

    // The MessageView and its data are valid only until the callback returns.
    // Return false from the callback to stop iteration.
    void for_each_message(const MessageFilter& filter,
                          const MessageCallback& callback) const;
    void for_each_message(const MessageCallback& callback) const {
        for_each_message(MessageFilter{}, callback);
    }

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace rosbagx

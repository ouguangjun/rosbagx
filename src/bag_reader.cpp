#include "rosbagx/bag_reader.hpp"

#include "internal.hpp"
#include "rosbagx/error.hpp"
#include "rosbagx/message_definition.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace rosbagx {

struct detail::DecoderCache {
    std::map<std::uint32_t, MessageDecoder> decoders;
};

namespace {

constexpr std::uint8_t kOpMessageData = 0x02;
constexpr std::uint8_t kOpFileHeader = 0x03;
constexpr std::uint8_t kOpChunk = 0x05;
constexpr std::uint8_t kOpChunkInfo = 0x06;
constexpr std::uint8_t kOpConnection = 0x07;
constexpr std::uint64_t kMaxHeaderSize = 64ULL * 1024ULL * 1024ULL;
constexpr std::uint64_t kMaxChunkSize = 1024ULL * 1024ULL * 1024ULL;

using Bytes = std::vector<std::uint8_t>;
using Fields = std::unordered_map<std::string, Bytes>;

std::uint32_t load_u32(const std::uint8_t* data) {
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) |
           (static_cast<std::uint32_t>(data[3]) << 24U);
}

std::uint64_t load_u64(const std::uint8_t* data) {
    return static_cast<std::uint64_t>(load_u32(data)) |
           (static_cast<std::uint64_t>(load_u32(data + 4)) << 32U);
}

void read_exact(std::istream& stream, void* destination, std::size_t size,
                std::uint64_t offset, const char* description) {
    if (size == 0) {
        return;
    }
    stream.read(static_cast<char*>(destination), static_cast<std::streamsize>(size));
    if (!stream || static_cast<std::size_t>(stream.gcount()) != size) {
        throw Error(std::string("unexpected end of file while reading ") + description,
                    offset);
    }
}

std::uint32_t read_u32(std::istream& stream, std::uint64_t offset,
                       const char* description) {
    std::array<std::uint8_t, 4> bytes{};
    read_exact(stream, bytes.data(), bytes.size(), offset, description);
    return load_u32(bytes.data());
}

Fields parse_fields(const std::uint8_t* data, std::size_t size,
                    std::uint64_t base_offset) {
    Fields fields;
    std::size_t position = 0;
    while (position < size) {
        if (size - position < 4) {
            throw Error("truncated rosbag header field length", base_offset + position);
        }
        const std::uint32_t field_size = load_u32(data + position);
        position += 4;
        if (field_size == 0 || field_size > size - position) {
            throw Error("invalid rosbag header field size", base_offset + position - 4);
        }

        const std::uint8_t* begin = data + position;
        const std::uint8_t* end = begin + field_size;
        const auto equals = std::find(begin, end, static_cast<std::uint8_t>('='));
        if (equals == end || equals == begin) {
            throw Error("invalid rosbag header field", base_offset + position);
        }

        std::string name(reinterpret_cast<const char*>(begin),
                         static_cast<std::size_t>(equals - begin));
        Bytes value(equals + 1, end);
        fields[std::move(name)] = std::move(value);
        position += field_size;
    }
    return fields;
}

const Bytes& require_field(const Fields& fields, const std::string& name) {
    const auto it = fields.find(name);
    if (it == fields.end()) {
        throw Error("required rosbag field is missing: " + name);
    }
    return it->second;
}

std::uint8_t field_u8(const Fields& fields, const std::string& name) {
    const Bytes& value = require_field(fields, name);
    if (value.size() != 1) {
        throw Error("rosbag field has invalid uint8 size: " + name);
    }
    return value[0];
}

std::uint32_t field_u32(const Fields& fields, const std::string& name) {
    const Bytes& value = require_field(fields, name);
    if (value.size() != 4) {
        throw Error("rosbag field has invalid uint32 size: " + name);
    }
    return load_u32(value.data());
}

std::uint64_t field_u64(const Fields& fields, const std::string& name) {
    const Bytes& value = require_field(fields, name);
    if (value.size() != 8) {
        throw Error("rosbag field has invalid uint64 size: " + name);
    }
    return load_u64(value.data());
}

Timestamp field_time(const Fields& fields, const std::string& name) {
    const Bytes& value = require_field(fields, name);
    if (value.size() != 8) {
        throw Error("rosbag field has invalid time size: " + name);
    }
    return Timestamp{load_u32(value.data()), load_u32(value.data() + 4)};
}

std::string field_string(const Fields& fields, const std::string& name,
                         bool required = true) {
    const auto it = fields.find(name);
    if (it == fields.end()) {
        if (required) {
            throw Error("required rosbag field is missing: " + name);
        }
        return {};
    }
    return std::string(reinterpret_cast<const char*>(it->second.data()),
                       it->second.size());
}

struct RecordLocation {
    Fields header;
    std::uint64_t data_offset = 0;
    std::uint32_t data_size = 0;
    std::uint64_t next_offset = 0;
};

RecordLocation read_record_location(std::ifstream& stream, std::uint64_t offset,
                                    std::uint64_t file_size) {
    if (offset > file_size || file_size - offset < 8) {
        throw Error("truncated rosbag record", offset);
    }
    if (stream.tellg() != static_cast<std::streamoff>(offset)) {
        stream.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
        if (!stream) throw Error("failed to seek rosbag", offset);
    }

    const std::uint32_t header_size = read_u32(stream, offset, "record header size");
    if (header_size > kMaxHeaderSize ||
        static_cast<std::uint64_t>(header_size) + 8 > file_size - offset) {
        throw Error("invalid rosbag record header size", offset);
    }

    Bytes header_bytes(header_size);
    read_exact(stream, header_bytes.data(), header_bytes.size(), offset + 4,
               "record header");
    const std::uint64_t data_size_offset = offset + 4 + header_size;
    const std::uint32_t data_size =
        read_u32(stream, data_size_offset, "record data size");
    const std::uint64_t data_offset = data_size_offset + 4;
    if (data_size > file_size - data_offset) {
        throw Error("rosbag record extends past end of file", offset);
    }

    return RecordLocation{parse_fields(header_bytes.data(), header_bytes.size(),
                                       offset + 4),
                          data_offset, data_size, data_offset + data_size};
}

Bytes read_record_data(std::ifstream& stream, const RecordLocation& record) {
    Bytes data(record.data_size);
    read_exact(stream, data.data(), data.size(), record.data_offset, "record data");
    return data;
}

ConnectionInfo parse_connection(const Fields& header, const Bytes& data) {
    const Fields connection_header = parse_fields(data.data(), data.size(), 0);
    ConnectionInfo connection;
    connection.id = field_u32(header, "conn");
    connection.topic = field_string(header, "topic", false);
    if (connection.topic.empty()) {
        connection.topic = field_string(connection_header, "topic", false);
    }
    connection.datatype = field_string(connection_header, "type");
    connection.md5sum = field_string(connection_header, "md5sum");
    connection.message_definition =
        field_string(connection_header, "message_definition", false);
    return connection;
}

bool time_less(Timestamp left, Timestamp right) {
    return left.sec < right.sec || (left.sec == right.sec && left.nsec < right.nsec);
}

}  // namespace

struct BagReader::Impl {
    struct Chunk {
        std::uint64_t offset = 0;
        std::uint64_t start_ns = 0;
        std::uint64_t end_ns = std::numeric_limits<std::uint64_t>::max();
        std::vector<std::uint32_t> connection_ids;
    };

    explicit Impl(std::string bag_path) : path(std::move(bag_path)) {
        const auto file = std::filesystem::u8path(path);
        if (file.extension() == ".db3" || std::filesystem::is_directory(file)) {
            info.path = path;
            detail::open_sqlite(info, connections);
        } else {
            scan();
        }
    }

    // SQLite topic counts require scanning the messages table, even for a one-message read.
    void load_statistics() {
        if (info.storage == Storage::Sqlite3 && !statistics_loaded) {
            detail::sqlite_statistics(info, connections);
            statistics_loaded = true;
        }
    }

    bool statistics_loaded = false;

    RecordLocation chunk_header(std::ifstream& stream, const Chunk& chunk) const {
        auto record = read_record_location(stream, chunk.offset, info.file_size);
        if (field_u8(record.header, "op") != kOpChunk)
            throw Error("expected a CHUNK record", chunk.offset);
        if (record.data_size > kMaxChunkSize || field_u32(record.header, "size") > kMaxChunkSize)
            throw Error("chunk exceeds the 1 GiB safety limit", chunk.offset);
        return record;
    }

    // CHUNK_INFO has no compression field. Only info() needs every chunk header.
    void load_compression_types() {
        if (chunks.empty() || !info.compression_types.empty()) return;
        std::ifstream stream(path, std::ios::binary);
        std::set<std::string> types;
        for (const auto& chunk : chunks) {
            types.insert(field_string(chunk_header(stream, chunk).header, "compression"));
        }
        info.compression_types.assign(types.begin(), types.end());
    }

    void scan() {
        std::ifstream stream(path, std::ios::binary);
        if (!stream) {
            throw Error("failed to open bag: " + path);
        }
        stream.seekg(0, std::ios::end);
        const auto end = stream.tellg();
        if (end < 0) {
            throw Error("failed to determine bag size: " + path);
        }
        info.file_size = static_cast<std::uint64_t>(end);
        info.path = path;
        stream.seekg(0, std::ios::beg);

        std::string version_line;
        std::getline(stream, version_line);
        if (version_line.rfind("#ROSBAG V", 0) != 0) {
            throw Error("not a ROS bag file");
        }
        const std::string version = version_line.substr(9);
        const auto dot = version.find('.');
        if (dot == std::string::npos) {
            throw Error("invalid ROS bag version: " + version);
        }
        info.major_version = std::stoi(version.substr(0, dot));
        info.minor_version = std::stoi(version.substr(dot + 1));
        if (info.major_version != 2 || info.minor_version != 0) {
            throw Error("unsupported ROS bag version: " + version);
        }

        std::uint64_t offset = static_cast<std::uint64_t>(stream.tellg());
        std::map<std::uint32_t, ConnectionInfo> found_connections;
        std::unordered_map<std::uint32_t, std::uint64_t> counts;
        bool have_time_range = false;

        while (offset < info.file_size) {
            const RecordLocation record =
                read_record_location(stream, offset, info.file_size);
            const std::uint8_t op = field_u8(record.header, "op");

            if (op == kOpFileHeader) {
                const auto index_position = field_u64(record.header, "index_pos");
                info.chunk_count = field_u32(record.header, "chunk_count");
                if (index_position != 0) {
                    // Jump over chunk payloads and per-message indexes to the compact footer.
                    if (index_position < record.next_offset || index_position > info.file_size)
                        throw Error("invalid rosbag index position", offset);
                    info.indexed = true;
                    offset = index_position;
                    continue;
                }
            } else if (op == kOpChunk) {
                // Unindexed files can declare connections inside earlier chunks.
                chunks.emplace_back().offset = offset;
            } else if (op == kOpConnection) {
                const Bytes data = read_record_data(stream, record);
                ConnectionInfo connection = parse_connection(record.header, data);
                found_connections[connection.id] = std::move(connection);
            } else if (op == kOpChunkInfo) {
                const Timestamp start = field_time(record.header, "start_time");
                const Timestamp finish = field_time(record.header, "end_time");
                if (!have_time_range || time_less(start, info.start_time)) {
                    info.start_time = start;
                }
                if (!have_time_range || time_less(info.end_time, finish)) {
                    info.end_time = finish;
                }
                have_time_range = true;

                const std::uint32_t count = field_u32(record.header, "count");
                const Bytes data = read_record_data(stream, record);
                if (data.size() != static_cast<std::size_t>(count) * 8) {
                    throw Error("invalid CHUNK_INFO connection count data", offset);
                }
                Chunk chunk;
                if (info.indexed) {
                    chunk.offset = field_u64(record.header, "chunk_pos");
                    chunk.start_ns = start.nanoseconds();
                    chunk.end_ns = finish.nanoseconds();
                    chunk.connection_ids.reserve(count);
                }
                for (std::uint32_t i = 0; i < count; ++i) {
                    const std::uint32_t connection_id = load_u32(data.data() + i * 8);
                    const std::uint32_t message_count = load_u32(data.data() + i * 8 + 4);
                    if (info.indexed) chunk.connection_ids.push_back(connection_id);
                    counts[connection_id] += message_count;
                    info.message_count += message_count;
                }
                if (info.indexed) chunks.push_back(std::move(chunk));
            }
            offset = record.next_offset;
        }

        for (auto& item : found_connections) {
            item.second.message_count = counts[item.first];
            connection_index[item.first] = connections.size();
            connections.push_back(std::move(item.second));
        }
        if (info.indexed) {
            if (chunks.size() != info.chunk_count) throw Error("incomplete rosbag chunk index");
            // Keep the same callback order as a sequential scan, even for overlapping times.
            std::sort(chunks.begin(), chunks.end(),
                      [](const Chunk& a, const Chunk& b) { return a.offset < b.offset; });
        } else {
            info.chunk_count = static_cast<std::uint32_t>(chunks.size());
        }
    }

    const ConnectionInfo* find_connection(std::uint32_t id) const {
        const auto found = connection_index.find(id);
        if (found == connection_index.end()) {
            return nullptr;
        }
        return &connections[found->second];
    }

    void add_inner_connection(ConnectionInfo connection) const {
        const auto found = connection_index.find(connection.id);
        if (found != connection_index.end()) {
            return;
        }
        connection_index[connection.id] = connections.size();
        connections.push_back(std::move(connection));
    }

    std::string path;
    BagInfo info;
    std::vector<Chunk> chunks;
    mutable std::vector<ConnectionInfo> connections;
    mutable std::unordered_map<std::uint32_t, std::size_t> connection_index;
};

BagReader::BagReader(std::string path) : impl_(new Impl(std::move(path))) {}

BagReader::~BagReader() { delete impl_; }

BagReader::BagReader(BagReader&& other) noexcept : impl_(other.impl_) {
    other.impl_ = nullptr;
}

BagReader& BagReader::operator=(BagReader&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

DynamicValue MessageView::decode() const {
    auto it = cache_->decoders.try_emplace(connection_->id, *connection_).first;
    return it->second.decode(*this);
}

bool BagReader::topics_known() const noexcept {
    return impl_->info.storage == Storage::Sqlite3 || (impl_->info.indexed && !impl_->connections.empty());
}

bool BagReader::has_topic(const std::string& topic) const {
    return std::any_of(impl_->connections.begin(), impl_->connections.end(),
                       [&](const auto& c) { return c.topic == topic; });
}

const BagInfo& BagReader::info() const {
    impl_->load_statistics();
    impl_->load_compression_types();
    return impl_->info;
}

const std::vector<ConnectionInfo>& BagReader::connections(bool with_counts) const {
    if (with_counts) impl_->load_statistics();
    return impl_->connections;
}

void BagReader::for_each_message(const MessageFilter& filter,
                                 const MessageCallback& callback) const {
    if (!callback) {
        throw Error("message callback is empty");
    }

    detail::DecoderCache cache;
    if (impl_->info.storage == Storage::Sqlite3) {
        detail::read_sqlite(impl_->info, impl_->connections, filter,
            [&](const ConnectionInfo& connection, Timestamp time, const std::uint8_t* data, std::size_t size) {
                return callback(MessageView(connection, time, data, size, cache));
            });
        return;
    }

    std::unordered_set<std::string> topics(filter.topics.begin(), filter.topics.end());
    std::ifstream stream(impl_->path, std::ios::binary);
    if (!stream) {
        throw Error("failed to reopen bag: " + impl_->path);
    }

    const auto matches_topic = [&](std::uint32_t id) {
        const auto* connection = impl_->find_connection(id);
        return !connection || topics.count(connection->topic) != 0;
    };

    Bytes compressed, data;
    for (const auto& chunk : impl_->chunks) {
        if (chunk.end_ns < filter.start_time_ns || chunk.start_ns > filter.end_time_ns) continue;
        const auto& ids = chunk.connection_ids;
        if (!topics.empty() && !ids.empty() && std::none_of(ids.begin(), ids.end(), matches_topic)) continue;

        const auto record = impl_->chunk_header(stream, chunk);
        const auto compression = field_string(record.header, "compression");
        data.resize(field_u32(record.header, "size"));
        if (compression == "none") {
            if (record.data_size != data.size()) throw Error("uncompressed chunk size mismatch", chunk.offset);
            read_exact(stream, data.data(), data.size(), record.data_offset, "chunk data");
        } else {
            compressed.resize(record.data_size);
            read_exact(stream, compressed.data(), compressed.size(), record.data_offset, "compressed chunk");
            detail::decompress_chunk(compression, compressed, data);
        }

        std::size_t position = 0;
        while (position < data.size()) {
            const std::size_t record_offset = position;
            if (data.size() - position < 4) {
                throw Error("truncated record inside chunk", record.data_offset + position);
            }
            const std::uint32_t header_size = load_u32(data.data() + position);
            position += 4;
            if (header_size > kMaxHeaderSize || header_size > data.size() - position) {
                throw Error("invalid record header inside chunk",
                            record.data_offset + record_offset);
            }
            const Fields header = parse_fields(data.data() + position, header_size,
                                               record.data_offset + position);
            position += header_size;
            if (data.size() - position < 4) {
                throw Error("missing record data length inside chunk",
                            record.data_offset + position);
            }
            const std::uint32_t payload_size = load_u32(data.data() + position);
            position += 4;
            if (payload_size > data.size() - position) {
                throw Error("record data extends past chunk",
                            record.data_offset + record_offset);
            }

            const std::uint8_t op = field_u8(header, "op");
            if (op == kOpConnection) {
                Bytes connection_data(data.begin() + static_cast<std::ptrdiff_t>(position),
                                      data.begin() + static_cast<std::ptrdiff_t>(position + payload_size));
                impl_->add_inner_connection(parse_connection(header, connection_data));
            } else if (op == kOpMessageData) {
                const std::uint32_t connection_id = field_u32(header, "conn");
                const ConnectionInfo* connection = impl_->find_connection(connection_id);
                if (!connection) {
                    throw Error("message references unknown connection " +
                                    std::to_string(connection_id),
                                record.data_offset + record_offset);
                }
                const Timestamp timestamp = field_time(header, "time");
                const std::uint64_t timestamp_ns = timestamp.nanoseconds();
                const bool topic_matches = topics.empty() || topics.count(connection->topic) != 0;
                const bool time_matches = timestamp_ns >= filter.start_time_ns &&
                                          timestamp_ns <= filter.end_time_ns;
                if (topic_matches && time_matches) {
                    const MessageView message(*connection, timestamp,
                                              data.data() + position, payload_size, cache);
                    if (!callback(message)) {
                        return;
                    }
                }
            }
            position += payload_size;
        }
    }
}

}  // namespace rosbagx

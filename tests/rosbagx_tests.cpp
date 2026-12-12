#include "rosbagx/dynamic_value.hpp"
#include "rosbagx/message_definition.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <sqlite3.h>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void append_u32(std::vector<std::uint8_t>& bytes, std::uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        bytes.push_back(static_cast<std::uint8_t>((value >> (8U * i)) & 0xffU));
    }
}

void append_i32(std::vector<std::uint8_t>& bytes, std::int32_t value) {
    std::uint32_t raw = 0;
    std::memcpy(&raw, &value, sizeof(raw));
    append_u32(bytes, raw);
}

void append_f64(std::vector<std::uint8_t>& bytes, double value) {
    std::uint64_t raw = 0;
    std::memcpy(&raw, &value, sizeof(raw));
    for (unsigned i = 0; i < 8; ++i) {
        bytes.push_back(static_cast<std::uint8_t>((raw >> (8U * i)) & 0xffU));
    }
}

void append_string(std::vector<std::uint8_t>& bytes, const std::string& value) {
    append_u32(bytes, static_cast<std::uint32_t>(value.size()));
    bytes.insert(bytes.end(), value.begin(), value.end());
}

std::vector<std::uint8_t> u32_bytes(std::uint32_t value) {
    std::vector<std::uint8_t> result;
    append_u32(result, value);
    return result;
}

std::vector<std::uint8_t> u64_bytes(std::uint64_t value) {
    std::vector<std::uint8_t> result;
    for (unsigned i = 0; i < 8; ++i) {
        result.push_back(static_cast<std::uint8_t>((value >> (8U * i)) & 0xffU));
    }
    return result;
}

std::vector<std::uint8_t> string_bytes(const std::string& value) {
    return std::vector<std::uint8_t>(value.begin(), value.end());
}

using TestField = std::pair<std::string, std::vector<std::uint8_t>>;

std::vector<std::uint8_t> make_header(std::initializer_list<TestField> fields) {
    std::vector<std::uint8_t> result;
    for (const auto& field : fields) {
        const std::uint32_t size = static_cast<std::uint32_t>(
            field.first.size() + 1 + field.second.size());
        append_u32(result, size);
        result.insert(result.end(), field.first.begin(), field.first.end());
        result.push_back('=');
        result.insert(result.end(), field.second.begin(), field.second.end());
    }
    return result;
}

void append_record(std::vector<std::uint8_t>& output,
                   const std::vector<std::uint8_t>& header,
                   const std::vector<std::uint8_t>& data) {
    append_u32(output, static_cast<std::uint32_t>(header.size()));
    output.insert(output.end(), header.begin(), header.end());
    append_u32(output, static_cast<std::uint32_t>(data.size()));
    output.insert(output.end(), data.begin(), data.end());
}

void test_dynamic_decoder() {
    rosbagx::ConnectionInfo connection;
    connection.datatype = "example_msgs/Sample";
    connection.message_definition = R"MSG(int32 id
string label
float64[2] position
uint8[] data
example_msgs/Child child
int32 ANSWER=42
================================================================================
MSG: example_msgs/Child
bool valid
time stamp
)MSG";

    std::vector<std::uint8_t> payload;
    append_i32(payload, -7);
    append_string(payload, "hello");
    append_f64(payload, 1.5);
    append_f64(payload, -2.25);
    append_u32(payload, 3);
    payload.insert(payload.end(), {1, 2, 255});
    payload.push_back(1);
    append_u32(payload, 123);
    append_u32(payload, 456);

    rosbagx::MessageDecoder decoder(connection);
    const auto& root = decoder.root_schema();
    require(root.fields.size() == 5, "constants must not appear as fields");
    require(root.fields[2].declared_type == "float64[2]" && root.fields[3].declared_type == "uint8[]",
            "array declarations");
    const auto& child = decoder.schema(root.fields[4].type_name);
    require(child.fields.size() == 2 && child.fields[1].name == "stamp", "nested field lookup");
    const rosbagx::DynamicValue value = decoder.decode(payload.data(), payload.size());
    require(value.at("id").as<std::int64_t>() == -7, "int32 decode failed");
    require(value.at("id").number<std::int32_t>() == -7,
            "numeric conversion failed");
    require(value.at("label").as<std::string>() == "hello", "string decode failed");
    const auto& position = value.at("position").as<rosbagx::DynamicValue::Array>();
    require(position.size() == 2, "fixed array size failed");
    require(std::abs(position[0].as<double>() - 1.5) < 1e-12,
            "float64 decode failed");
    const auto& bytes = value.at("data").as<rosbagx::DynamicValue::Bytes>();
    require(bytes.size() == 3 && bytes[2] == 255, "byte array decode failed");
    require(value.at_path("child.valid").as<bool>(), "nested bool decode failed");
    require(value.at_path("child.stamp").as<rosbagx::Timestamp>().nsec == 456,
            "nested time decode failed");

    const std::string json = rosbagx::to_json(value);
    require(json.find("\"label\":\"hello\"") != std::string::npos,
            "JSON serialization failed");
}

void test_truncated_message() {
    rosbagx::ConnectionInfo connection;
    connection.datatype = "std_msgs/String";
    connection.message_definition = "string data\n";
    const std::vector<std::uint8_t> payload = {10, 0, 0, 0, 'a'};
    rosbagx::MessageDecoder decoder(connection);
    bool failed = false;
    try {
        (void)decoder.decode(payload.data(), payload.size());
    } catch (const rosbagx::Error&) {
        failed = true;
    }
    require(failed, "truncated string was accepted");
}

void test_minimal_bag() {
    const auto connection_data = make_header({
        {"type", string_bytes("std_msgs/String")},
        {"md5sum", string_bytes("992ce8a1687cec8c8bd883ec73ca41d1")},
        {"message_definition", string_bytes("string data\n")},
    });
    const auto connection_header = make_header({
        {"op", {0x07}}, {"conn", u32_bytes(0)}, {"topic", string_bytes("/text")},
    });

    std::vector<std::uint8_t> serialized_message;
    append_string(serialized_message, "hello bag");
    std::vector<std::uint8_t> time;
    append_u32(time, 10);
    append_u32(time, 20);
    const auto message_header = make_header({
        {"op", {0x02}}, {"conn", u32_bytes(0)}, {"time", time},
    });

    std::vector<std::uint8_t> chunk_data;
    append_record(chunk_data, connection_header, connection_data);
    append_record(chunk_data, message_header, serialized_message);

    std::vector<std::uint8_t> bag;
    const std::string magic = "#ROSBAG V2.0\n";
    bag.insert(bag.end(), magic.begin(), magic.end());
    append_record(bag,
                  make_header({{"op", {0x03}},
                               {"index_pos", u64_bytes(0)},
                               {"conn_count", u32_bytes(1)},
                               {"chunk_count", u32_bytes(1)}}),
                  {});
    append_record(bag,
                  make_header({{"op", {0x05}},
                               {"compression", string_bytes("none")},
                               {"size", u32_bytes(static_cast<std::uint32_t>(chunk_data.size()))}}),
                  chunk_data);
    append_record(bag, connection_header, connection_data);

    std::vector<std::uint8_t> range_start;
    append_u32(range_start, 10);
    append_u32(range_start, 20);
    std::vector<std::uint8_t> range_end = range_start;
    std::vector<std::uint8_t> chunk_counts;
    append_u32(chunk_counts, 0);
    append_u32(chunk_counts, 1);
    append_record(bag,
                  make_header({{"op", {0x06}},
                               {"ver", u32_bytes(1)},
                               {"chunk_pos", u64_bytes(0)},
                               {"start_time", range_start},
                               {"end_time", range_end},
                               {"count", u32_bytes(1)}}),
                  chunk_counts);

    const auto unique = std::chrono::high_resolution_clock::now()
                            .time_since_epoch()
                            .count();
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        ("rosbagx_minimal_" + std::to_string(unique) + ".bag");
    {
        std::ofstream output(path, std::ios::binary);
        output.write(reinterpret_cast<const char*>(bag.data()),
                     static_cast<std::streamsize>(bag.size()));
        require(static_cast<bool>(output), "failed to write temporary bag");
    }

    try {
        const rosbagx::BagReader reader(path.string());
        require(reader.info().message_count == 1, "bag message count failed");
        require(reader.connections().size() == 1, "bag connection parsing failed");
        std::size_t seen = 0;
        reader.for_each_message([&](const rosbagx::MessageView& message) {
            require(message.topic() == "/text", "bag topic parsing failed");
            require(message.timestamp().sec == 10 && message.timestamp().nsec == 20,
                    "bag timestamp parsing failed");
            rosbagx::MessageDecoder decoder(message.connection());
            const auto value = decoder.decode(message);
            require(value.at("data").as<std::string>() == "hello bag",
                    "bag payload decoding failed");
            ++seen;
            return true;
        });
        require(seen == 1, "bag iteration failed");
    } catch (...) {
        std::filesystem::remove(path);
        throw;
    }
    std::filesystem::remove(path);
}

void test_chunk_filter() {
    using Bytes = std::vector<std::uint8_t>;
    Bytes bag = string_bytes("#ROSBAG V2.0\n");
    const auto file_header = [](std::uint64_t index) {
        return make_header({{"op", {3}}, {"index_pos", u64_bytes(index)},
                            {"conn_count", u32_bytes(2)}, {"chunk_count", u32_bytes(3)}});
    };
    const auto index_field = bag.size() + 4;
    append_record(bag, file_header(0), {});

    const auto message = [](std::uint32_t sec) {
        return make_header({{"op", {2}}, {"conn", u32_bytes(0)}, {"time", u64_bytes(sec)}});
    };
    Bytes payload;
    append_record(payload, message(20), {1});
    append_record(payload, message(21), {2});
    const auto chunk = [&](const Bytes& data) {
        const auto offset = bag.size();
        append_record(bag, make_header({{"op", {5}}, {"compression", string_bytes("none")},
                                        {"size", u32_bytes(data.size())}}), data);
        return offset;
    };
    // Invalid payloads make the test fail if either excluded chunk is scanned.
    const auto old = chunk({0xff});
    const auto wanted = chunk(payload);
    const auto other = chunk({0xff});
    const auto header = file_header(bag.size());
    std::copy(header.begin(), header.end(), bag.begin() + index_field);

    for (std::uint32_t id : {0u, 1u}) {
        append_record(bag, make_header({{"op", {7}}, {"conn", u32_bytes(id)},
                                       {"topic", string_bytes(id ? "/other" : "/imu")}}),
                      make_header({{"type", string_bytes("std_msgs/UInt8")},
                                   {"md5sum", string_bytes("*")}}));
    }
    const auto index = [&](std::uint64_t offset, std::uint32_t id, std::uint32_t start, std::uint32_t end) {
        Bytes counts = u32_bytes(id);
        append_u32(counts, end - start + 1);
        append_record(bag, make_header({{"op", {6}}, {"ver", u32_bytes(1)}, {"chunk_pos", u64_bytes(offset)},
                                       {"start_time", u64_bytes(start)}, {"end_time", u64_bytes(end)},
                                       {"count", u32_bytes(1)}}), counts);
    };
    index(old, 0, 10, 10);
    index(wanted, 0, 20, 21);
    index(other, 1, 21, 21);

    const auto id = std::chrono::high_resolution_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() / ("rosbagx_filter_" + std::to_string(id) + ".bag");
    try {
        std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(bag.data()), bag.size());
        const rosbagx::BagReader reader(path.string());
        require(reader.info().indexed && reader.info().message_count == 4, "chunk index metadata");
        for (std::uint64_t sec : {20, 21}) {
            auto ns = sec * 1000000000ULL;
            std::size_t seen = 0;
            reader.for_each_message({{"/imu"}, ns, ns}, [&](const rosbagx::MessageView& msg) {
                require(msg.timestamp().sec == sec && msg.data()[0] == sec - 19, "chunk boundary filter");
                ++seen;
                return true;
            });
            require(seen == 1, "expected one indexed message");
        }
    } catch (...) {
        std::filesystem::remove(path);
        throw;
    }
    std::filesystem::remove(path);
}

void test_cdr() {
    rosbagx::ConnectionInfo connection;
    connection.datatype = "test/msg/Sample";
    connection.serialization_format = "cdr";
    connection.message_definition = "uint8 id\nfloat64 x\nstring<=8 label\nuint8[<=4] bytes";
    const rosbagx::MessageDecoder decoder(connection);
    const auto& fields = decoder.root_schema().fields;
    require(fields[2].declared_type == "string<=8" && fields[3].declared_type == "uint8[<=4]",
            "bounded ROS 2 declarations");

    std::vector<std::uint8_t> data{0, 1, 0, 0, 7};
    data.resize(4 + 8);  // float64 aligns relative to the end of the CDR header.
    append_f64(data, 1.25);
    append_string(data, std::string("ok\0", 3));
    data.push_back(0);
    append_u32(data, 2);
    data.insert(data.end(), {3, 4});
    const auto value = decoder.decode(data.data(), data.size());
    require(value.at("x").number<double>() == 1.25, "CDR alignment");
    require(value.at("label").as<std::string>() == "ok", "CDR string");
    require(value.at("bytes").as<rosbagx::DynamicValue::Bytes>().at(1) == 4, "CDR sequence");

    for (std::size_t size = 0; size < data.size(); ++size) {
        try {
            decoder.decode(data.data(), size);
            throw std::runtime_error("truncated CDR accepted");
        } catch (const rosbagx::Error&) {}
    }

    connection.datatype = "std_msgs/msg/Header";
    connection.message_definition.clear();
    const std::uint8_t header[] = {0,0,0,0, 0,0,0,3, 0,0,0,9, 0,0,0,2, 'a',0};
    const auto decoded = rosbagx::MessageDecoder(connection).decode(header, sizeof(header));
    require(decoded.at("stamp").as<rosbagx::Timestamp>().nanoseconds() == 3000000009ULL, "big-endian stamp");
    require(decoded.at("frame_id").as<std::string>() == "a", "ROS 2 header without seq");
}

void test_sqlite() {
    const auto id = std::chrono::high_resolution_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::temp_directory_path() / ("rosbagx-" + std::to_string(id));
    require(std::filesystem::create_directory(dir), "create temporary bag directory");
    const auto path = dir / "sample.db3";
    try {
        sqlite3* raw = nullptr;
        const int rc = sqlite3_open(path.u8string().c_str(), &raw);
        std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db(raw, sqlite3_close);
        require(rc == SQLITE_OK, "create test database");
        const char* sql = R"SQL(
            CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
            CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
            INSERT INTO topics VALUES (4,'/test','custom/msg/Test','cdr'), (5,'/str','std_msgs/msg/String','cdr');
            INSERT INTO messages VALUES (1,4,30,x'0001000003'), (2,4,10,x'0001000001'),
                                        (3,4,30,x'0001000004'), (4,5,20,x'00010000020000004100');
        )SQL";
        require(sqlite3_exec(raw, sql, nullptr, nullptr, nullptr) == SQLITE_OK, "write test bag");
        const rosbagx::BagReader old_bag(dir.u8string());
        const auto& topics = old_bag.connections(false);
        require(topics.size() == 2 && topics[0].message_count == 0, "schema lookup scanned message counts");
        require(old_bag.info().message_count == 4 && old_bag.connections()[0].message_count == 3, "topic counts");
        require(old_bag.info().start_time.nsec == 10 && old_bag.info().end_time.nsec == 30, "time range");
        std::size_t seen = 0;
        old_bag.for_each_message({{"/str"}, 20, 20}, [&](const rosbagx::MessageView& msg) {
            ++seen;
            require(msg.datatype() == "std_msgs/String", "normalized type");
            require(msg.decode().at("data").as<std::string>() == "A", "standard definition fallback");
            return true;
        });
        require(seen == 1, "inclusive filter");
        old_bag.for_each_message([&](const rosbagx::MessageView& msg) {
            ++seen;
            require(msg.copy_data().back() == 1, "raw message without schema");
            try {
                msg.decode();
                throw std::runtime_error("unknown type decoded");
            } catch (const rosbagx::Error&) {}
            return false;
        });
        require(seen == 2, "early stop");

        sql = R"SQL(
            CREATE TABLE message_definitions(topic_type TEXT, encoding TEXT, encoded_message_definition TEXT);
            INSERT INTO message_definitions VALUES ('custom/msg/Test','ros2msg','custom/msg/Child child
MSG: custom/Child
uint8 id');
        )SQL";
        require(sqlite3_exec(raw, sql, nullptr, nullptr, nullptr) == SQLITE_OK, "write custom type");
        db.reset();
        const rosbagx::BagReader bag(path.u8string());
        const rosbagx::MessageDecoder decoder(bag.connections(false).front());
        require(decoder.schema("custom/Child").fields.at(0).name == "id", "nested ROS 2 schema");
        std::vector<int> ids;
        bag.for_each_message({{"/test"}}, [&](const rosbagx::MessageView& msg) {
            ids.push_back(msg.decode().at_path("child.id").number<int>());
            return true;
        });
        require(ids == std::vector<int>({1, 3, 4}), "timestamp and row order");
    } catch (...) {
        std::filesystem::remove_all(dir);
        throw;
    }
    std::filesystem::remove_all(dir);
}

}  // namespace

int main() {
    try {
        test_dynamic_decoder();
        test_truncated_message();
        test_minimal_bag();
        test_chunk_filter();
        test_cdr();
        test_sqlite();
        std::cout << "all tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "test failed: " << error.what() << '\n';
        return 1;
    }
}

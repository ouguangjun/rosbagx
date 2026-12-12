#include "rosbagx/bag_reader.hpp"
#include "rosbagx/message_definition.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

namespace {

void print_summary(const rosbagx::BagInfo& info) {
    const bool sqlite = info.storage == rosbagx::Storage::Sqlite3;
    std::cout << "path:        " << info.path << '\n'
              << "format:      " << (sqlite ? "ROS 2 SQLite3" : "ROS 1 bag v2.0") << '\n'
              << std::fixed << std::setprecision(6)
              << "duration:    " << info.end_time.seconds() - info.start_time.seconds() << " s\n"
              << "start:       " << info.start_time.seconds() << '\n'
              << "end:         " << info.end_time.seconds() << '\n'
              << "size:        " << info.file_size << " bytes\n"
              << "messages:    " << info.message_count << '\n'
              << "indexed:     " << (info.indexed ? "true" : "false") << '\n';
    if (!sqlite) {
        std::cout << "chunks:      " << info.chunk_count << "\ncompression: ";
        for (std::size_t i = 0; i < info.compression_types.size(); ++i)
            std::cout << (i ? ", " : "") << info.compression_types[i];
        std::cout << '\n';
    }
    std::cout << "topics:\n";
}

void print_fields(const rosbagx::MessageDecoder& decoder, const rosbagx::MessageSchema& schema,
                  std::vector<std::string>& path) {
    if (path.size() > 128) throw rosbagx::Error("message nesting exceeds safety limit");
    const std::string indent(path.size() * 2, ' ');
    path.push_back(schema.type_name);
    for (const auto& field : schema.fields) {
        std::cout << indent << field.declared_type << ' ' << field.name << '\n';
        if (field.primitive == rosbagx::PrimitiveType::None &&
            std::find(path.begin(), path.end(), field.type_name) == path.end()) {
            print_fields(decoder, decoder.schema(field.type_name), path);
        }
    }
    path.pop_back();
}

std::string point_type(unsigned code) {
    static const char* names[] = {"", "int8", "uint8", "int16", "uint16",
                                  "int32", "uint32", "float32", "float64"};
    if (code > 0 && code < std::size(names)) return names[code];
    return "unknown(" + std::to_string(code) + ")";
}

void print_cloud_layout(const rosbagx::BagReader& bag, const rosbagx::ConnectionInfo& connection,
                        const rosbagx::MessageDecoder& decoder) {
    bool found = false;
    bag.for_each_message({{connection.topic}}, [&](const rosbagx::MessageView& msg) {
        if (msg.connection().id != connection.id) return true;
        const auto cloud = decoder.decode(msg);
        const auto& fields = cloud.at("fields").as<rosbagx::DynamicValue::Array>();
        std::cout << "\nPoint layout (first message)\n"
                  << "  point_step: " << cloud.at("point_step").number<unsigned>() << " bytes\n"
                  << "  offset  type      count  name\n";
        for (const auto& field : fields) {
            std::cout << "  " << std::left << std::setw(8) << field.at("offset").number<unsigned>()
                      << std::setw(10) << point_type(field.at("datatype").number<unsigned>())
                      << std::setw(7) << field.at("count").number<unsigned>()
                      << field.at("name").as<std::string>() << '\n';
        }
        found = true;
        return false;
    });
    if (!found) std::cout << "\nPoint layout unavailable (no messages)\n";
}

void inspect(const rosbagx::BagReader& bag, const std::string& topic, bool all) {
    const bool summary = !all && topic.empty();
    if (summary) {
        print_summary(bag.info());
    } else if (!bag.topics_known()) {
        // Unindexed ROS 1 bags may declare their connections inside chunks.
        bag.for_each_message([](const auto&) { return true; });
    }

    std::vector<const rosbagx::ConnectionInfo*> connections;
    for (const auto& connection : bag.connections(summary)) {
        if (topic.empty() || connection.topic == topic) connections.push_back(&connection);
    }
    if (!topic.empty() && connections.empty()) throw rosbagx::Error("topic not found: " + topic);
    std::sort(connections.begin(), connections.end(), [](const auto* a, const auto* b) {
        return a->topic < b->topic;
    });

    for (const auto* connection : connections) {
        if (summary) {
            std::cout << "  " << connection->topic << " [" << connection->datatype
                      << "] " << connection->message_count << " messages\n";
            continue;
        }
        if (connection != connections.front()) std::cout << '\n';
        std::cout << "Topic: " << connection->topic << "\nType:  " << connection->datatype << "\n\n";
        try {
            const rosbagx::MessageDecoder decoder(*connection);
            std::vector<std::string> path;
            print_fields(decoder, decoder.root_schema(), path);
            if (connection->datatype == "sensor_msgs/PointCloud2")
                print_cloud_layout(bag, *connection, decoder);
        } catch (const rosbagx::Error& error) {
            if (!all) throw;
            std::cout << "Unavailable: " << error.what() << '\n';
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    const char* usage = "usage: rosbagx_info <bag> [--topic TOPIC | --all]\n";
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout << usage
                  << "  --topic TOPIC  Show nested fields and the first PointCloud2 layout if applicable.\n"
                  << "  --all          Show fields for every topic.\n";
        return 0;
    }
    const bool all = argc == 3 && std::string(argv[2]) == "--all";
    const bool single = argc == 4 && std::string(argv[2]) == "--topic" && argv[3][0] != '\0';
    if (argc != 2 && !all && !single) {
        std::cerr << usage;
        return 2;
    }

    try {
        inspect(rosbagx::BagReader(argv[1]), single ? argv[3] : "", all);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "rosbagx_info: " << error.what() << '\n';
        return 1;
    }
}

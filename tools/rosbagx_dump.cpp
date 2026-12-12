#include "rosbagx/bag_reader.hpp"
#include "rosbagx/error.hpp"

#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

void usage() {
    std::cerr << "usage: rosbagx_dump <bag> [--topic TOPIC] [--limit N] "
                 "[--decode] [--field PATH] [--validate]\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 2;
    }

    std::string path = argv[1];
    std::string topic;
    std::string field;
    std::uint64_t limit = 10;
    bool decode = false;
    bool validate_only = false;

    for (int i = 2; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--topic" && i + 1 < argc) {
            topic = argv[++i];
        } else if (argument == "--limit" && i + 1 < argc) {
            limit = std::stoull(argv[++i]);
        } else if (argument == "--decode") {
            decode = true;
        } else if (argument == "--validate") {
            decode = true;
            validate_only = true;
        } else if (argument == "--field" && i + 1 < argc) {
            field = argv[++i];
            decode = true;
        } else {
            usage();
            return 2;
        }
    }

    try {
        const rosbagx::BagReader bag(path);
        if (limit == 0) return 0;
        rosbagx::MessageFilter filter;
        if (!topic.empty()) filter.topics.push_back(topic);

        std::uint64_t count = 0;
        bag.for_each_message(filter, [&](const rosbagx::MessageView& message) {
            std::cout << message.topic() << " @ " << message.timestamp().sec << '.';
            std::cout.width(9);
            std::cout.fill('0');
            std::cout << message.timestamp().nsec << std::setfill(' ')
                      << " [" << message.datatype() << "] " << message.size()
                      << " bytes";

            if (decode) {
                const auto value = message.decode();
                if (!validate_only) {
                    const rosbagx::DynamicValue& selected =
                        field.empty() ? value : value.at_path(field);
                    std::cout << '\n' << rosbagx::to_json(selected, true);
                }
            }
            std::cout << '\n';
            ++count;
            return count < limit;
        });
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "rosbagx_dump: " << error.what() << '\n';
        return 1;
    }
}

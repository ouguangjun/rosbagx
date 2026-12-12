#include <rosbagx/bag_reader.hpp>

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::cerr << "usage: example_read_imu <bag> [topic=/imu_raw] [limit=3]\n";
        return 2;
    }

    const std::string bag_path = argv[1];
    const std::string topic = argc >= 3 ? argv[2] : "/imu_raw";
    const std::uint64_t limit = argc >= 4 ? std::stoull(argv[3]) : 3;
    if (limit == 0) return 0;

    try {
        rosbagx::BagReader bag(bag_path);
        rosbagx::MessageFilter filter;
        filter.topics = {topic};

        std::uint64_t count = 0;
        bag.for_each_message(filter, [&](const rosbagx::MessageView& message) {
            if (message.datatype() != "sensor_msgs/Imu") {
                throw rosbagx::Error("topic is not sensor_msgs/Imu: " +
                                     message.datatype());
            }

            const auto value = message.decode();

            const auto& header_stamp =
                value.at_path("header.stamp").as<rosbagx::Timestamp>();
            const auto& frame_id = value.at_path("header.frame_id").as<std::string>();

            std::cout << std::fixed << std::setprecision(6)
                      << "bag_time=" << message.timestamp().seconds()
                      << " header_stamp=" << header_stamp.seconds()
                      << " frame_id=\"" << frame_id << "\"\n"
                      << "  orientation xyzw = ["
                      << value.at_path("orientation.x").number<double>() << ", "
                      << value.at_path("orientation.y").number<double>() << ", "
                      << value.at_path("orientation.z").number<double>() << ", "
                      << value.at_path("orientation.w").number<double>() << "]\n"
                      << "  angular_velocity xyz = ["
                      << value.at_path("angular_velocity.x").number<double>() << ", "
                      << value.at_path("angular_velocity.y").number<double>() << ", "
                      << value.at_path("angular_velocity.z").number<double>() << "]\n"
                      << "  linear_acceleration xyz = ["
                      << value.at_path("linear_acceleration.x").number<double>() << ", "
                      << value.at_path("linear_acceleration.y").number<double>() << ", "
                      << value.at_path("linear_acceleration.z").number<double>() << "]\n";

            ++count;
            return count < limit;
        });

        if (count == 0) {
            std::cerr << "no messages found on topic " << topic << '\n';
            return 1;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "example_read_imu: " << error.what() << '\n';
        return 1;
    }
}

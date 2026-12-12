#include <rosbagx/bag_reader.hpp>

#include <cstdint>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

void print_number_array(const rosbagx::DynamicValue& value) {
    const auto& array = value.as<rosbagx::DynamicValue::Array>();
    std::cout << '[';
    for (std::size_t i = 0; i < array.size(); ++i) {
        if (i != 0) std::cout << ", ";
        std::cout << array[i].number<double>();
    }
    std::cout << ']';
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::cerr << "usage: example_read_high_state <bag> "
                     "[topic=/high_state] [limit=1]\n";
        return 2;
    }

    const std::string bag_path = argv[1];
    const std::string topic = argc >= 3 ? argv[2] : "/high_state";
    const std::uint64_t limit = argc >= 4 ? std::stoull(argv[3]) : 1;
    if (limit == 0) return 0;

    try {
        rosbagx::BagReader bag(bag_path);
        rosbagx::MessageFilter filter;
        filter.topics = {topic};

        std::uint64_t count = 0;
        bag.for_each_message(filter, [&](const rosbagx::MessageView& message) {
            if (message.datatype() != "unitree_legged_msgs/HighState") {
                throw rosbagx::Error(
                    "topic is not unitree_legged_msgs/HighState: " +
                    message.datatype());
            }

            const auto value = message.decode();

            std::cout << std::fixed << std::setprecision(6)
                      << "bag_time=" << message.timestamp().seconds()
                      << " mode=" << value.at("mode").number<unsigned>()
                      << " gaitType=" << value.at("gaitType").number<unsigned>()
                      << " bodyHeight=" << value.at("bodyHeight").number<double>()
                      << '\n';

            std::cout << "  imu.quaternion = ";
            print_number_array(value.at_path("imu.quaternion"));
            std::cout << "\n  imu.gyroscope = ";
            print_number_array(value.at_path("imu.gyroscope"));
            std::cout << "\n  imu.accelerometer = ";
            print_number_array(value.at_path("imu.accelerometer"));
            std::cout << "\n  footForce = ";
            print_number_array(value.at("footForce"));
            std::cout << '\n';

            const auto& motors =
                value.at("motorState").as<rosbagx::DynamicValue::Array>();
            const std::size_t leg_motor_count = std::min<std::size_t>(12, motors.size());
            std::cout << "  first " << leg_motor_count
                      << " leg motors (q, dq, tauEst, temperature):\n";
            for (std::size_t i = 0; i < leg_motor_count; ++i) {
                std::cout << "    [" << i << "] "
                          << motors[i].at("q").number<double>() << ", "
                          << motors[i].at("dq").number<double>() << ", "
                          << motors[i].at("tauEst").number<double>() << ", "
                          << motors[i].at("temperature").number<unsigned>() << '\n';
            }

            ++count;
            return count < limit;
        });

        if (count == 0) {
            std::cerr << "no messages found on topic " << topic << '\n';
            return 1;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "example_read_high_state: " << error.what() << '\n';
        return 1;
    }
}

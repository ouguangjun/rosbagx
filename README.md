<h1 align="center">rosbagx</h1>

<p align="center">Read ROS 1 and ROS 2 bags in C++17 without installing ROS.</p>

rosbagx reads raw messages and decodes standard and custom types without generated
message headers. Use the same API to filter recordings by topic and time.

| Format | Supported input |
| --- | --- |
| ROS 1 | `.bag` v2.0 with uncompressed, BZip2 or LZ4 chunks |
| ROS 2 | SQLite3 `.db3` with plain CDR1 and embedded `ros2msg` definitions or [built-in types](src/ros2_types.hpp) |

For ROS 2, pass a file or a directory containing one `.db3`. Open split files individually.
MCAP, compressed ROS 2 bags, IDL parsing and XCDR2 decoding are unsupported.

## Build

Install CMake 3.15+, a C++17 compiler and the development libraries for SQLite3, BZip2 and LZ4.

```sh
git clone https://github.com/ouguangjun/rosbagx.git
cd rosbagx
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . --config Release -j6
```

## Install and Uninstall

Installation is optional. For a standalone Makefile build, run these commands
from `build/` to install the library, headers, command-line tools and documentation
under `~/.local`.

```sh
cmake .. -DCMAKE_INSTALL_PREFIX="$HOME/.local"
make install
```

To uninstall, keep the same build directory and its `install_manifest.txt`.

```sh
make uninstall
```

Only files listed in the last installation manifest are removed. If you staged
the installation with `DESTDIR`, pass the same value when uninstalling.

## Example Recordings

The examples use topic names from two public datasets. You can follow along with
either dataset or use your own recordings.

| Dataset | Sequence | ROS 1 | ROS 2 | Example topics |
| --- | --- | --- | --- | --- |
| [Leg-KILO](https://github.com/ouguangjun/legkilo-dataset#rosbag-download) | Slope | `slope.bag` | `slope_ros2/ros2.db3` | `/imu_raw`, `/points_raw`, `/high_state` |
| [Hilti SLAM Challenge 2022](https://hilti-challenge.com/dataset-2022) | Exp09 Cupola | `exp09_cupola.bag` | Converted excerpt | `/alphasense/cam0/image_raw` |

For Slope, rosbagx accepts either the `slope_ros2/` directory or the `.db3` file inside it.
The recordings are not bundled with rosbagx.

## Inspect a Recording

Run these commands from the build directory. Replace `recording.bag` or
`recording.db3` with your file path. Both formats support the same options.

```sh
./rosbagx_info recording.bag                         # List topics, types and message counts
./rosbagx_info recording.db3 --topic /imu_raw        # Expand one message definition
./rosbagx_info recording.bag --all                   # Expand every topic
./rosbagx_dump recording.db3 --topic /imu_raw --limit 1 --field angular_velocity.x
```

`rosbagx_info` shows field names, types and array sizes. Use `rosbagx_dump` to
inspect values. If a definition is missing, `--all` reports it and continues
with the remaining topics.

For `PointCloud2`, the field layout can vary by sensor. Inspect the first scan
to find the byte offsets and types before reading the point buffer.

```sh
./rosbagx_info recording.bag --topic /points_raw
```

The Slope recording produces this layout.

```text
Point layout (first message)
  point_step: 22 bytes
  offset  type      count  name
  0       float32   1      x
  4       float32   1      y
  8       float32   1      z
  12      float32   1      intensity
  16      uint16    1      ring
  18      float32   1      time
```

## C++ Quick Start

Choose one of the following CMake options. Both provide the `rosbagx::rosbagx` target.

### Option 1 · Installed package

After [installing rosbagx](#install-and-uninstall), use `find_package` in your application's `CMakeLists.txt`.

```cmake
find_package(rosbagx CONFIG REQUIRED)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE rosbagx::rosbagx)
```

If you installed to `~/.local`, configure your application with
`cmake -S . -B build -DCMAKE_PREFIX_PATH="$HOME/.local"`.

### Option 2 · Build from source

Place the rosbagx source tree in `thirdparty/rosbagx` inside your project. No installation is required.

```cmake
add_subdirectory(thirdparty/rosbagx EXCLUDE_FROM_ALL)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE rosbagx::rosbagx)
```

### Read IMU samples

Save the following example as `main.cpp` to read five IMU samples from a ROS 1 bag
or a ROS 2 database. Only the input path changes.

```cpp
#include <iostream>

#include <rosbagx/bag_reader.hpp>

int main() {
    rosbagx::BagReader bag("recording.bag");  // ROS 2: "recording.db3"
    rosbagx::MessageFilter filter;
    filter.topics = {"/imu_raw"};

    int count = 0;
    bag.for_each_message(filter, [&](const rosbagx::MessageView& msg) {
        const auto imu = msg.decode();
        std::cout << imu.at_path("angular_velocity.x").number<double>() << '\n';
        return ++count < 5;
    });
}
```

See [read_imu.cpp](examples/read_imu.cpp) for orientation, angular velocity and linear acceleration.

## Reading Sensor Data

Each C++ snippet below replaces the body of `main()` above. Returning `false` stops
after the first matching message.

### Point clouds · `sensor_msgs/PointCloud2`

Print the first five XYZ coordinates from the first scan.

```sh
./example_read_pointcloud2 recording.bag /points_raw 5  # ROS 1
./example_read_pointcloud2 recording.db3 /points_raw 5  # ROS 2
```

Inspect the point layout before reading coordinates. Each field has its own byte
offset within a point.

```cpp
rosbagx::BagReader bag("recording.db3");
bag.for_each_message({{"/points_raw"}}, [](const rosbagx::MessageView& msg) {
    const auto cloud = msg.decode();
    const auto& fields = cloud.at("fields").as<rosbagx::DynamicValue::Array>();
    const auto& bytes = cloud.at("data").as<rosbagx::DynamicValue::Bytes>();

    std::cout << bytes.size() << " bytes per scan\n";
    for (const auto& field : fields) {
        std::cout << field.at("name").as<std::string>() << " @ "
                  << field.at("offset").number<unsigned>() << '\n';
    }
    return false;
});
```

The [XYZ example](examples/read_pointcloud2.cpp) handles field types, byte order,
`point_step` and `row_step` without PCL.

### Raw images · `sensor_msgs/Image`

Check the pixel encoding without printing the entire image buffer.

```sh
./rosbagx_dump recording.bag --topic /alphasense/cam0/image_raw --limit 1 --field encoding  # ROS 1
./rosbagx_dump recording.db3 --topic /alphasense/cam0/image_raw --limit 1 --field encoding  # ROS 2
```

Read the center pixel of a grayscale image. The `step` field includes any padding at the end of each row.

```cpp
rosbagx::BagReader bag("recording.bag");
bag.for_each_message({{"/alphasense/cam0/image_raw"}}, [](const rosbagx::MessageView& msg) {
    const auto image = msg.decode();
    const auto width = image.at("width").number<std::size_t>();
    const auto height = image.at("height").number<std::size_t>();
    const auto step = image.at("step").number<std::size_t>();
    const auto& encoding = image.at("encoding").as<std::string>();
    const auto& pixels = image.at("data").as<rosbagx::DynamicValue::Bytes>();

    std::cout << width << " x " << height << " " << encoding << '\n';
    if (encoding == "mono8" && width && height) {
        const auto center = (height / 2) * step + width / 2;
        std::cout << "Center intensity = " << static_cast<unsigned>(pixels.at(center)) << '\n';
    }
    return false;
});
```

### Custom messages · `unitree_legged_msgs/HighState`

Read foot forces, IMU measurements and motor states without installing the Unitree message package.

```sh
./rosbagx_info recording.db3 --topic /high_state
./example_read_high_state recording.bag /high_state 1  # ROS 1
./example_read_high_state recording.db3 /high_state 1  # ROS 2
```

Use `at_path()` for nested fields and `DynamicValue::Array` for arrays of messages.

```cpp
rosbagx::BagReader bag("recording.db3");
bag.for_each_message({{"/high_state"}}, [](const rosbagx::MessageView& msg) {
    const auto state = msg.decode();
    const auto& gyro = state.at_path("imu.gyroscope").as<rosbagx::DynamicValue::Array>();
    const auto& motors = state.at("motorState").as<rosbagx::DynamicValue::Array>();

    std::cout << "Gyro X = " << gyro.at(0).number<double>() << '\n';
    std::cout << "Motor 0 position = " << motors.at(0).at("q").number<double>() << '\n';
    return false;
});
```

The [HighState example](examples/read_high_state.cpp) uses the definition embedded in the recording.
If a ROS 2 bag lacks a custom definition, you can still read the raw bytes with `msg.copy_data()`.

## Reading Tips

- Set `filter.start_time_ns` and `filter.end_time_ns` to inclusive recording times in nanoseconds. Indexed ROS 1 bags skip chunks outside the selected topics and time range.
- Use `msg.timestamp()` for recording time and `imu.at_path("header.stamp").as<rosbagx::Timestamp>()` for sensor time.
- A `MessageView` is valid only during its callback. References to decoded fields remain valid while their owning decoded value is alive.

## License

Released under the [MIT License](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for dependency licenses.

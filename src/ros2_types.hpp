#pragma once

#include <map>
#include <string>

namespace rosbagx::detail {

// Wire layouts for recordings that predate the message_definitions table.
inline const std::map<std::string, std::string> ros2_types = {
    {"builtin_interfaces/Time", "int32 sec\nuint32 nanosec"},
    {"builtin_interfaces/Duration", "int32 sec\nuint32 nanosec"},
    {"std_msgs/Header", "builtin_interfaces/Time stamp\nstring frame_id"},
    {"std_msgs/String", "string data"},
    {"geometry_msgs/Vector3", "float64 x\nfloat64 y\nfloat64 z"},
    {"geometry_msgs/Point", "float64 x\nfloat64 y\nfloat64 z"},
    {"geometry_msgs/Quaternion", "float64 x\nfloat64 y\nfloat64 z\nfloat64 w"},
    {"geometry_msgs/Pose", "Point position\nQuaternion orientation"},
    {"geometry_msgs/PoseStamped", "std_msgs/Header header\nPose pose"},
    {"geometry_msgs/PoseWithCovariance", "Pose pose\nfloat64[36] covariance"},
    {"geometry_msgs/Twist", "Vector3 linear\nVector3 angular"},
    {"geometry_msgs/TwistWithCovariance", "Twist twist\nfloat64[36] covariance"},
    {"nav_msgs/Odometry", "std_msgs/Header header\nstring child_frame_id\n"
                          "geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist"},
    {"nav_msgs/Path", "std_msgs/Header header\ngeometry_msgs/PoseStamped[] poses"},
    {"sensor_msgs/Imu", "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\n"
                        "float64[9] orientation_covariance\ngeometry_msgs/Vector3 angular_velocity\n"
                        "float64[9] angular_velocity_covariance\ngeometry_msgs/Vector3 linear_acceleration\n"
                        "float64[9] linear_acceleration_covariance"},
    {"sensor_msgs/Image", "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\n"
                          "uint8 is_bigendian\nuint32 step\nuint8[] data"},
    {"sensor_msgs/CompressedImage", "std_msgs/Header header\nstring format\nuint8[] data"},
    {"sensor_msgs/PointField", "string name\nuint32 offset\nuint8 datatype\nuint32 count"},
    {"sensor_msgs/PointCloud2", "std_msgs/Header header\nuint32 height\nuint32 width\nPointField[] fields\n"
                                "bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense"},
    {"sensor_msgs/NavSatStatus", "int8 status\nuint16 service"},
    {"sensor_msgs/NavSatFix", "std_msgs/Header header\nNavSatStatus status\nfloat64 latitude\nfloat64 longitude\n"
                              "float64 altitude\nfloat64[9] position_covariance\nuint8 position_covariance_type"},
};

}  // namespace rosbagx::detail

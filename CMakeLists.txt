cmake_minimum_required(VERSION 3.15)
project(rosbagx VERSION 0.1.0 LANGUAGES CXX)

option(ROSBAGX_BUILD_TOOLS "Build command line tools" ON)
option(ROSBAGX_BUILD_TESTS "Build tests" ON)
option(ROSBAGX_BUILD_EXAMPLES "Build usage examples" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(GNUInstallDirs)

find_package(BZip2 REQUIRED)
find_package(SQLite3 REQUIRED)
find_path(LZ4_INCLUDE_DIR NAMES lz4frame.h)
find_library(LZ4_LIBRARY NAMES lz4)
if(NOT LZ4_INCLUDE_DIR OR NOT LZ4_LIBRARY)
    message(FATAL_ERROR "LZ4 headers and library are required")
endif()

add_library(rosbagx
    src/bag_reader.cpp
    src/sqlite_reader.cpp
    src/compression.cpp
    src/message_definition.cpp
)
add_library(rosbagx::rosbagx ALIAS rosbagx)

target_include_directories(rosbagx
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${LZ4_INCLUDE_DIR}
)
target_link_libraries(rosbagx PRIVATE
    SQLite::SQLite3 BZip2::BZip2
    $<BUILD_INTERFACE:${LZ4_LIBRARY}>
    $<INSTALL_INTERFACE:rosbagx::lz4>
)
target_compile_features(rosbagx PUBLIC cxx_std_17)

if(MSVC)
    target_compile_options(rosbagx PRIVATE /W4 /permissive-)
    target_compile_definitions(rosbagx PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
else()
    target_compile_options(rosbagx PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(ROSBAGX_BUILD_TOOLS)
    add_executable(rosbagx_info tools/rosbagx_info.cpp)
    target_link_libraries(rosbagx_info PRIVATE rosbagx::rosbagx)

    add_executable(rosbagx_dump tools/rosbagx_dump.cpp)
    target_link_libraries(rosbagx_dump PRIVATE rosbagx::rosbagx)
endif()

if(ROSBAGX_BUILD_TESTS)
    enable_testing()
    add_executable(rosbagx_tests tests/rosbagx_tests.cpp)
    target_link_libraries(rosbagx_tests PRIVATE rosbagx::rosbagx SQLite::SQLite3)
    add_test(NAME rosbagx_tests COMMAND rosbagx_tests)
endif()

if(ROSBAGX_BUILD_EXAMPLES)
    add_executable(example_read_imu examples/read_imu.cpp)
    target_link_libraries(example_read_imu PRIVATE rosbagx::rosbagx)

    add_executable(example_read_pointcloud2 examples/read_pointcloud2.cpp)
    target_link_libraries(example_read_pointcloud2 PRIVATE rosbagx::rosbagx)

    add_executable(example_read_high_state examples/read_high_state.cpp)
    target_link_libraries(example_read_high_state PRIVATE rosbagx::rosbagx)
endif()

set(ROSBAGX_INSTALL_CMAKEDIR "${CMAKE_INSTALL_LIBDIR}/cmake/rosbagx")
configure_file(cmake/rosbagxConfig.cmake.in rosbagxConfig.cmake @ONLY)

install(TARGETS rosbagx
    EXPORT rosbagxTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(EXPORT rosbagxTargets
    NAMESPACE rosbagx::
    DESTINATION ${ROSBAGX_INSTALL_CMAKEDIR})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/rosbagxConfig.cmake"
    DESTINATION ${ROSBAGX_INSTALL_CMAKEDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES LICENSE THIRD_PARTY_NOTICES.md README.md
    DESTINATION ${CMAKE_INSTALL_DOCDIR})
if(ROSBAGX_BUILD_TOOLS)
    install(TARGETS rosbagx_info rosbagx_dump
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# A parent project's install manifest can also contain unrelated files.
if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    add_custom_target(uninstall
        COMMAND ${CMAKE_COMMAND} -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/uninstall.cmake"
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        VERBATIM)
endif()

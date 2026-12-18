cmake_minimum_required(VERSION 3.8)
project(oxebots_comms)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

set(REQUIRED_PACKAGES
        ament_cmake
        oxebots_interfaces
        Protobuf
        rclcpp
        geometry_msgs
        std_msgs
)

set(REQUIRED_COMPONENTS
        Boost
)

foreach(pkg IN LISTS REQUIRED_PACKAGES)
    find_package(${pkg} REQUIRED)
endforeach()

foreach(pkg IN LISTS REQUIRED_COMPONENTS)
    find_package(${pkg} REQUIRED COMPONENTS system)
endforeach()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIALPORT REQUIRED libserialport)

include_directories(
        include
)

# list that associates the node name with the source files
set(NODES
        # gc_receiver_node "src/gc_receiver.cpp"
        # game_receiver_node "src/game_receiver.cpp"
        grSim_controller_node "src/grSim_controller.cpp"
        ra_controller_node "src/ra_controller.cpp"
)

# Macro for adding executable nodes
macro(add_node name)
    add_executable(${name} ${ARGN})
    ament_target_dependencies(${name} ${REQUIRED_PACKAGES} ${REQUIRED_COMPONENTS})
    target_link_libraries(${name} ${Protobuf_LIBRARIES})
    install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endmacro()

list(LENGTH NODES nodes_length)
math(EXPR last_index "${nodes_length} - 2")

foreach(i RANGE 0 ${last_index} 2)
    list(GET NODES ${i} node_name)
    math(EXPR i++ "${i} + 1")
    list(GET NODES ${i++} node_srcs)
    string(REPLACE " " ";" node_srcs ${node_srcs})
    add_node(${node_name} ${node_srcs})
endforeach()

add_executable(nrf24_bridge_node
    src/Nrf24.cpp
    src/base_station_client.cpp
)

ament_target_dependencies(nrf24_bridge_node ${REQUIRED_PACKAGES} ${REQUIRED_COMPONENTS})
target_link_libraries(nrf24_bridge_node ${Protobuf_LIBRARIES} ${LIBSERIALPORT_LIBRARIES})

target_include_directories(nrf24_bridge_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${LIBSERIALPORT_INCLUDE_DIRS}
)

add_executable(radio_channel_manager_node
    src/radio_channel_manager_node.cpp
)
ament_target_dependencies(radio_channel_manager_node
    oxebots_interfaces
    rclcpp
)
target_include_directories(radio_channel_manager_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

install(TARGETS nrf24_bridge_node radio_channel_manager_node DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
        scripts/Adapt.py
        DESTINATION lib/${PROJECT_NAME}
)

install(
        DIRECTORY include/
        DESTINATION include
)

install(
        DIRECTORY scripts/proto
        DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_kinematics
        test/test_kinematics.cpp
    )
    ament_target_dependencies(test_kinematics
        rclcpp
    )

    ament_add_gtest(test_kick_scaling
        test/test_kick_scaling.cpp
    )
    target_include_directories(test_kick_scaling PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )

    ament_add_gtest(test_base_station_codec
        test/test_base_station_codec.cpp
    )
    ament_target_dependencies(test_base_station_codec
        oxebots_interfaces
    )
    target_include_directories(test_base_station_codec PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )

    ament_add_gtest(test_base_station_client
        test/test_base_station_client.cpp
        src/base_station_client.cpp
    )
    ament_target_dependencies(test_base_station_client
        oxebots_interfaces
    )
    target_link_libraries(test_base_station_client ${LIBSERIALPORT_LIBRARIES})
    target_include_directories(test_base_station_client PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        ${LIBSERIALPORT_INCLUDE_DIRS}
    )

    ament_add_gtest(test_channel_migration
        test/test_channel_migration.cpp
    )
    target_include_directories(test_channel_migration PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )

    ament_add_gtest(test_channel_policy
        test/test_channel_policy.cpp
    )
    target_include_directories(test_channel_policy PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )

    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()
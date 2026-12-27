cmake_minimum_required(VERSION 3.10)
project(unitree_bringup)

find_package(ament_cmake REQUIRED)

install(
        DIRECTORY config launch
        DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_python test TIMEOUT 120 ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
endif()

ament_package()

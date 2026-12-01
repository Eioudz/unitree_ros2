cmake_minimum_required(VERSION 3.16)
project(record LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_subdirectory(sdk_frame_source)
ament_python_install_package(${PROJECT_NAME})

install(TARGETS go2_frame_source
    RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS record/record_node.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME record_node)
install(FILES README.md
    DESTINATION share/${PROJECT_NAME})

ament_package()

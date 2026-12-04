cmake_minimum_required(VERSION 3.16)
project(p450_rviz_panel)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(p450_rviz_panel SHARED perception_panel.cpp)
target_compile_features(p450_rviz_panel PRIVATE cxx_std_17)
ament_target_dependencies(p450_rviz_panel pluginlib rviz_common)
target_link_libraries(p450_rviz_panel Qt5::Widgets)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)
install(TARGETS p450_rviz_panel LIBRARY DESTINATION lib)
ament_package()

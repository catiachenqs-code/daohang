cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_slam)

find_package(ament_cmake REQUIRED)

# 纯 launch/config 包，不含可执行文件。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_nav2)

find_package(ament_cmake REQUIRED)

# 纯 launch/config 包。--symlink-install 下 maps/ 以软链安装，
# 建好图往 maps/ 里丢 lab.pgm/lab.yaml 不需要重新编译。
install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

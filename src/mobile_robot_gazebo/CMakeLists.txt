cmake_minimum_required(VERSION 3.8)
project(mobile_robot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME})

# _src: modelleri üretmek için ham dosyalar, kuruluma gerek yok
install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
  PATTERN "_src" EXCLUDE)

install(PROGRAMS scripts/generate_models.py scripts/generate_textures.py
  scripts/build_factory_small.py scripts/build_factory_large.py scripts/clock_relay.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

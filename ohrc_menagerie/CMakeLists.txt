cmake_minimum_required(VERSION 3.10)
project(ohrc_menagerie)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models tools
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

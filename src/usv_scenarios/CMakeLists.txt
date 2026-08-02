cmake_minimum_required(VERSION 3.8)
project(usv_scenarios)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Python 模块
install(DIRECTORY
  usv_scenarios
  DESTINATION lib/${PROJECT_NAME}
)

# 配置文件
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# Launch 文件
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
endif()

ament_package()

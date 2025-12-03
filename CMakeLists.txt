cmake_minimum_required(VERSION 3.8)
project(anfis)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install Python Nodes
install(PROGRAMS
  scripts/odometry_publisher.py
  scripts/omni_controller.py
  scripts/training_env.py
  scripts/anfis_learner.py
  scripts/anfis_network.py
  scripts/data_collector.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install Assets
install(DIRECTORY
  launch
  urdf
  meshes
  worlds
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
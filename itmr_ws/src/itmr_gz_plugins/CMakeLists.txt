cmake_minimum_required(VERSION 3.20)
project(itmr_gz_plugins)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

# Gazebo system: copies the actor's temperature to its visual (thermal camera)
add_library(itmr-actor-thermal-system SHARED src/ActorThermal.cc)
target_link_libraries(itmr-actor-thermal-system
  gz-sim::gz-sim
  gz-rendering::gz-rendering
  gz-plugin::register
)
install(TARGETS itmr-actor-thermal-system DESTINATION lib/${PROJECT_NAME})

# Let Gazebo find the plugin after "source install/setup.bash"
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()

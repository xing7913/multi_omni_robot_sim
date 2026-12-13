cmake_minimum_required(VERSION 3.16)
project(multi_omni_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config docs launch models rviz scripts worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/quick_demo.py scripts/fleet_display.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/avoidance.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_demo test/test_demo.py)
  ament_add_pytest_test(test_world_structure test/test_world_structure.py)
endif()

ament_package()

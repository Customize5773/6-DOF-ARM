cmake_minimum_required(VERSION 3.8)
project(moveo_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_physics test/test_physics.py TIMEOUT 180)
  ament_add_pytest_test(test_control test/test_control.py TIMEOUT 180)
endif()

ament_package()

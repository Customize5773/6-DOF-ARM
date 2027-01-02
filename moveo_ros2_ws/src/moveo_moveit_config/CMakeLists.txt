cmake_minimum_required(VERSION 3.8)
project(moveo_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/load_scene.py scripts/move_to_pose.py scripts/pick_place.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_moveit test/test_moveit.py TIMEOUT 400)
  ament_add_pytest_test(test_planning test/test_planning.py TIMEOUT 600)
  ament_add_pytest_test(test_pick_place test/test_pick_place.py TIMEOUT 900)
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(test_demo_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(livox_ros_driver2 REQUIRED)
# find_package(quadrotor_msgs REQUIRED)
include_directories(${Eigen3_INCLUDE_DIRS})

add_executable(odom_process src/odom_filter.cpp)
ament_target_dependencies(odom_process rclcpp nav_msgs)

add_executable(imu_printer src/imu_printer.cpp)
ament_target_dependencies(imu_printer rclcpp nav_msgs sensor_msgs)

add_executable(imu_log src/imu_log.cpp)
ament_target_dependencies(imu_log rclcpp nav_msgs sensor_msgs)

add_executable(path_saver src/path_saver.cpp)
ament_target_dependencies(path_saver rclcpp nav_msgs sensor_msgs)

add_executable(odom_recorder src/odom_recorder.cpp)
ament_target_dependencies(odom_recorder rclcpp nav_msgs sensor_msgs)

add_executable(calib_transformer src/calib_transformer.cpp)
ament_target_dependencies(calib_transformer rclcpp nav_msgs)
target_link_libraries(calib_transformer Eigen3::Eigen)

add_executable(SVD_rotation src/SVD_rotation.cpp)
ament_target_dependencies(SVD_rotation rclcpp nav_msgs)
target_link_libraries(SVD_rotation Eigen3::Eigen)

add_executable(bridge src/bridge.cpp)
ament_target_dependencies(bridge rclcpp geometry_msgs nav_msgs mavros_msgs tf2 tf2_geometry_msgs)

add_executable(offboard_test src/offboard_test.cpp)
ament_target_dependencies(offboard_test rclcpp geometry_msgs mavros_msgs
)



add_executable(bridge2 src/bridge2.cpp)
ament_target_dependencies(bridge2 rclcpp geometry_msgs nav_msgs mavros_msgs
)

add_executable(imu_record src/imu_record.cpp)
ament_target_dependencies(imu_record rclcpp geometry_msgs nav_msgs mavros_msgs
)

add_executable(camera_imu_recorder src/camera_imu_recorder.cpp)
target_include_directories(camera_imu_recorder PRIVATE ${OpenCV_INCLUDE_DIRS}  )
ament_target_dependencies(camera_imu_recorder 
  rclcpp 
  sensor_msgs 
  cv_bridge
  livox_ros_driver2
)
target_link_libraries(camera_imu_recorder 
          ${OpenCV_LIBRARIES}          
          )

install(TARGETS
  camera_imu_recorder
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  odom_process
  imu_printer
  imu_record
  path_saver
  odom_recorder
  bridge
  calib_transformer  # <--- 新增这行
  SVD_rotation
  offboard_test
  bridge2  
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(autonomous_security)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -pedantic)
endif()

# Gerekli ROS 2 paketlerini bul
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED) # Senin eklediğin harika paket
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(ignition-math6 REQUIRED)

# 1. C++ Gazebo eklentisi kütüphanesi
add_library(bullet_plugin SHARED src/bullet_plugin.cpp)

target_include_directories(bullet_plugin PRIVATE
  ${ignition-math6_INCLUDE_DIRS}
)

ament_target_dependencies(bullet_plugin
  rclcpp
  std_msgs
  gazebo_ros
)

install(TARGETS bullet_plugin
  DESTINATION lib/${PROJECT_NAME}
)

# 2. PYTHON PAKET KURULUMU (Senin yazdığın kısım - Harika!)
# Bu satır kodların içindeki import işlemlerinin çalışmasını sağlar
ament_python_install_package(${PROJECT_NAME})

# 3. PYTHON DÜĞÜMLERİNİ ÇALIŞTIRILABİLİR YAPMA (ros2 run için şart)
# Bu satırlar olmazsa ros2 run düğümleri bulamaz
install(PROGRAMS
  autonomous_security/drone_detector.py
  autonomous_security/gimbal_tracker.py
  autonomous_security/explorer.py
  autonomous_security/target_tracker.py
  autonomous_security/yolo_detector.py      # EKLENDİ
  autonomous_security/dataset_collector.py  # EKLENDİ
  autonomous_security/target_mover.py      # EKLENDİ
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY world models config launch
  DESTINATION share/${PROJECT_NAME}
)

# .py uzantısı olmadan temizce çağırabilmek için alias (Rrename) atamaları
install(PROGRAMS autonomous_security/drone_detector.py DESTINATION lib/${PROJECT_NAME} RENAME drone_detector)
install(PROGRAMS autonomous_security/gimbal_tracker.py DESTINATION lib/${PROJECT_NAME} RENAME gimbal_tracker)
install(PROGRAMS autonomous_security/explorer.py DESTINATION lib/${PROJECT_NAME} RENAME explorer)
install(PROGRAMS autonomous_security/target_tracker.py DESTINATION lib/${PROJECT_NAME} RENAME target_tracker)
install(PROGRAMS autonomous_security/yolo_detector.py DESTINATION lib/${PROJECT_NAME} RENAME yolo_detector) # EKLENDİ
install(PROGRAMS autonomous_security/dataset_collector.py DESTINATION lib/${PROJECT_NAME} RENAME dataset_collector) # EKLENDİ
install(PROGRAMS autonomous_security/target_mover.py DESTINATION lib/${PROJECT_NAME} RENAME target_mover) # EKLENDİ

ament_package()


cmake_minimum_required(VERSION 3.8)
project(larc_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/FieldDetection.msg msg/ToFRanges.msg msg/IRState.msg msg/BeanCandidate.msg msg/BeanCandidates.msg
  msg/SeparatorReading.msg msg/BenefitsView.msg msg/ActuatorCommand.msg msg/RobotHealth.msg
  msg/LocalizationStatus.msg msg/MissionState.msg
  srv/MissionCommand.srv srv/TeensyTest.srv srv/InitControl.srv
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

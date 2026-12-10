cmake_minimum_required(VERSION 3.8)
project(nextage_tutorials)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nextage_description QUIET)
find_package(rclcpp REQUIRED)
find_package(roseus QUIET)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_program(IRTEUSGL_EXECUTABLE irteusgl
  HINTS "$ENV{EUSDIR}/Linux64/bin")

set(NEXTAGE_LISP_FILES)
foreach(lisp_file nextage.l jsk-nextage.l)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${lisp_file}")
    list(APPEND NEXTAGE_LISP_FILES "${CMAKE_CURRENT_SOURCE_DIR}/${lisp_file}")
  endif()
endforeach()

ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR src/${PROJECT_NAME})

set(NEXTAGE_QNX_ROOT "$ENV{HOME}/nextage_qnx" CACHE PATH "Root of the NEXTAGE QNX filesystem copy")
set(rtc_idl_dir "${NEXTAGE_QNX_ROOT}/opt/jsk/315.2.8/include/openrtm-1.1/rtm/idl")
set(hrpsys_idl_dir "${NEXTAGE_QNX_ROOT}/opt/jsk/315.2.8/share/hrpsys/idl")
if(EXISTS "${rtc_idl_dir}/RTC.idl" AND EXISTS "${hrpsys_idl_dir}/RobotHardwareService.idl")
  find_package(diagnostic_msgs REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(OMNIORB REQUIRED IMPORTED_TARGET omniDynamic4)
  find_program(OMNIIDL omniidl)
  if(NOT OMNIIDL)
    message(FATAL_ERROR "Install omniidl to build the NEXTAGE CORBA reader.")
  endif()
  set(generated_dir "${CMAKE_CURRENT_BINARY_DIR}/nextage_idl")
  file(MAKE_DIRECTORY "${generated_dir}")
  set(idl_outputs)
  foreach(idl "${rtc_idl_dir}/SDOPackage.idl" "${rtc_idl_dir}/RTC.idl"
      "${hrpsys_idl_dir}/RobotHardwareService.idl")
    get_filename_component(idl_name "${idl}" NAME_WE)
    set(idl_source "${generated_dir}/${idl_name}SK.cc")
    set(idl_header "${generated_dir}/${idl_name}.hh")
    add_custom_command(
      OUTPUT "${idl_source}" "${idl_header}"
      COMMAND "${OMNIIDL}" -bcxx "-I${rtc_idl_dir}" "${idl}"
      DEPENDS "${idl}" "${rtc_idl_dir}/SDOPackage.idl"
      WORKING_DIRECTORY "${generated_dir}"
      VERBATIM)
    list(APPEND idl_outputs "${idl_source}" "${idl_header}")
  endforeach()
  add_executable(nextage_raw_reader src/nextage_raw_reader.cpp ${idl_outputs})
  target_compile_features(nextage_raw_reader PRIVATE cxx_std_17)
  target_include_directories(nextage_raw_reader PRIVATE "${generated_dir}")
  ament_target_dependencies(nextage_raw_reader diagnostic_msgs rclcpp sensor_msgs)
  target_link_libraries(nextage_raw_reader PkgConfig::OMNIORB)
  install(TARGETS nextage_raw_reader DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "NEXTAGE QNX IDL unavailable. Set NEXTAGE_QNX_ROOT to build nextage_raw_reader.")
endif()

if(NEXTAGE_LISP_FILES)
  install(FILES ${NEXTAGE_LISP_FILES} DESTINATION share/${PROJECT_NAME})
endif()

install(PROGRAMS
  scripts/detect_admittance_sensors.py
  scripts/admittance_topic_adapter.py
  scripts/d405_link_interactive_marker.py
  scripts/task_camera_depth_watchdog.py
  scripts/ft_gravity_calib.py
  scripts/ft_gravity_compensate.py
  scripts/ft_zero_calibration.py
  scripts/ft_payload_identification.py
  scripts/ft_calibration_motion.py
  scripts/gripper_joint_state_publisher.py
  scripts/head_track_rarm_joint5.py
  scripts/mygeneralist_nextage.py
  scripts/nextage_ssh_tunnel.py
  scripts/nextage_topic_bridge.sh
  scripts/viser_teleope.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config euslisp meshes model sample udev urdf
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING
    PATTERN "*.launch.xml"
)

ament_package()

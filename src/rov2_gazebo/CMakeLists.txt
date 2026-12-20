cmake_minimum_required(VERSION 3.16)

project(rov2_gazebo)

find_package(ament_cmake REQUIRED)

option(ROV2_BUILD_CAMERA "Build the Gazebo camera streamer" OFF)
option(ROV2_BUILD_SITL "Build the ArduPilot Gazebo JSON plugin for ROV2" OFF)
option(ROV2_BUILD_HARMONIC "Build the Harmonic buoyancy reset system" ON)
if(ROV2_BUILD_HARMONIC)
  add_library(rov2_buoyancy_metadata SHARED src/buoyancy_metadata.cpp)
  target_compile_features(rov2_buoyancy_metadata PRIVATE cxx_std_17)
  set(harmonic_prefix "$ENV{ROV2_HARMONIC_PREFIX}")
  if(NOT harmonic_prefix AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../.local/harmonic/usr")
    get_filename_component(harmonic_prefix "${CMAKE_CURRENT_SOURCE_DIR}/../../.local/harmonic" ABSOLUTE)
  endif()

  set(harmonic_targets rov2_buoyancy_metadata)
  if(ROV2_BUILD_SITL)
    get_filename_component(external_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../external" ABSOLUTE)
    set(upstream "${external_dir}/ardupilot_gazebo")
    find_path(RAPIDJSON_INCLUDE_DIR rapidjson/writer.h
      HINTS "${external_dir}/.gazebo-deps/usr/include" REQUIRED)
    find_program(PATCH_EXECUTABLE patch REQUIRED)
    function(prepare_plugin source patch output)
      set(plugin_source "${upstream}/src/${source}")
      set(plugin_patch "${CMAKE_CURRENT_SOURCE_DIR}/patches/${patch}")
      set(patched_source "${CMAKE_CURRENT_BINARY_DIR}/${source}")
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${plugin_source}" "${plugin_patch}")
      execute_process(
        COMMAND "${PATCH_EXECUTABLE}" --batch --forward --fuzz=0
          -o "${patched_source}" "${plugin_source}" "${plugin_patch}"
        RESULT_VARIABLE patch_result)
      if(NOT patch_result EQUAL 0)
        message(FATAL_ERROR "Cannot prepare ${source}")
      endif()
      set(${output} "${patched_source}" PARENT_SCOPE)
    endfunction()
    prepare_plugin(ArduPilotPlugin.cc ardupilot-gazebo-t200.patch patched_source)
    add_library(ArduPilotPlugin SHARED
      "${patched_source}"
      "${upstream}/src/SocketUDP.cc"
      "${upstream}/src/Util.cc")
    target_compile_features(ArduPilotPlugin PRIVATE cxx_std_17)
    target_include_directories(ArduPilotPlugin PRIVATE "${upstream}/include")
    target_include_directories(ArduPilotPlugin SYSTEM PRIVATE
      "${RAPIDJSON_INCLUDE_DIR}"
      "${external_dir}/.gazebo-deps/usr/include/gz/common5"
    )
    list(APPEND harmonic_targets ArduPilotPlugin)
    if(ROV2_BUILD_CAMERA)
      prepare_plugin(GstCameraPlugin.cc gst-camera.patch camera_source)
      find_package(PkgConfig REQUIRED)
      pkg_check_modules(GLIB REQUIRED IMPORTED_TARGET glib-2.0 gobject-2.0)
      set(deps "${external_dir}/.gazebo-deps/usr")
      find_path(GST_INCLUDE gst/gst.h HINTS "${deps}/include/gstreamer-1.0" REQUIRED)
      find_library(GST_CORE NAMES gstreamer-1.0 libgstreamer-1.0.so.0 REQUIRED)
      find_library(GST_APP NAMES gstapp-1.0 libgstapp-1.0.so.0 REQUIRED)
      add_library(GstCameraPlugin SHARED "${camera_source}")
      target_compile_features(GstCameraPlugin PRIVATE cxx_std_17)
      target_include_directories(GstCameraPlugin PRIVATE "${upstream}/include")
      target_include_directories(GstCameraPlugin SYSTEM PRIVATE
        "${GST_INCLUDE}"
        "${deps}/include/gz/common5" "${deps}/include/gz/rendering8")
      target_link_libraries(GstCameraPlugin PRIVATE PkgConfig::GLIB
        "${GST_CORE}" "${GST_APP}")
      list(APPEND harmonic_targets GstCameraPlugin)
    endif()
  endif()

  if(harmonic_prefix)
    set(harmonic_include "${harmonic_prefix}/usr/include/gz")
    set(harmonic_libraries "${harmonic_prefix}/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}")
    foreach(target IN LISTS harmonic_targets)
      target_include_directories(${target} SYSTEM PRIVATE
        "${harmonic_include}/sim8"
        "${harmonic_include}/transport13"
        "${harmonic_include}/common5"
        "${harmonic_include}/math7"
        "${harmonic_include}/msgs10"
        "${harmonic_include}/plugin2"
        "${harmonic_include}/sdformat14"
        "${harmonic_include}/utils2"
      )
      target_link_libraries(${target} PRIVATE
        "${harmonic_libraries}/libgz-sim8.so"
        "${harmonic_libraries}/libgz-plugin2.so"
      )
    endforeach()
    if(ROV2_BUILD_SITL)
      target_link_libraries(ArduPilotPlugin PRIVATE
        "${harmonic_libraries}/libgz-common5.so"
        "${harmonic_libraries}/libgz-transport13.so"
        "${harmonic_libraries}/libgz-msgs10.so"
      )
    endif()
    if(TARGET GstCameraPlugin)
      target_link_libraries(GstCameraPlugin PRIVATE
        "${harmonic_libraries}/libgz-rendering8.so.8"
        "${harmonic_libraries}/libgz-transport13.so"
        "${harmonic_libraries}/libgz-msgs10.so")
    endif()
  else()
    find_package(gz-sim8 REQUIRED)
    if(TARGET GstCameraPlugin)
      find_package(gz-rendering8 REQUIRED)
      target_link_libraries(GstCameraPlugin PRIVATE gz-rendering8::gz-rendering8)
    endif()
    foreach(target IN LISTS harmonic_targets)
      target_link_libraries(${target} PRIVATE gz-sim8::gz-sim8)
    endforeach()
  endif()
  if(ROV2_BUILD_SITL)
    find_package(rclcpp REQUIRED)
    find_package(Protobuf REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(diagnostic_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    add_executable(rov2_dvl_bridge src/dvl_bridge.cpp)
    find_package(nav_msgs REQUIRED)
    find_package(rcl_interfaces REQUIRED)
    add_executable(rov2_ocean_current src/ocean_current.cpp)
    add_executable(rov2_turbidity src/turbidity.cpp)
    # Single-config colcon builds commonly leave the build type unset.
    if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND
       CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(rov2_turbidity PRIVATE -O2)
    endif()
    ament_target_dependencies(rov2_dvl_bridge rclcpp geometry_msgs sensor_msgs diagnostic_msgs)
    ament_target_dependencies(rov2_ocean_current rclcpp nav_msgs rcl_interfaces)
    ament_target_dependencies(rov2_turbidity rclcpp nav_msgs rcl_interfaces)
    if(NOT harmonic_prefix)
      find_package(gz-transport13 REQUIRED)
      find_package(gz-msgs10 REQUIRED)
    endif()
    foreach(target IN ITEMS rov2_dvl_bridge rov2_ocean_current rov2_turbidity)
      target_compile_features(${target} PRIVATE cxx_std_17)
      target_link_libraries(${target} protobuf::libprotobuf)
      if(harmonic_prefix)
        target_include_directories(${target} SYSTEM PRIVATE
          "${harmonic_include}/transport13" "${harmonic_include}/msgs10"
          "${harmonic_include}/math7" "${harmonic_include}/utils2")
        target_link_libraries(${target}
          "${harmonic_libraries}/libgz-transport13.so"
          "${harmonic_libraries}/libgz-msgs10.so")
      else()
        target_link_libraries(${target} gz-transport13::core gz-msgs10::gz-msgs10)
      endif()
    endforeach()
    install(TARGETS rov2_dvl_bridge rov2_ocean_current rov2_turbidity DESTINATION lib/${PROJECT_NAME})
    install(PROGRAMS scripts/dvl_mavlink.py scripts/ping_altimeter.py scripts/ping_protocol.py
      DESTINATION lib/${PROJECT_NAME})
    install(FILES scripts/ping360_acoustics.py DESTINATION lib/${PROJECT_NAME})
  endif()
  install(TARGETS ${harmonic_targets} LIBRARY DESTINATION lib)
endif()

install(
  DIRECTORY
    config
    launch
    worlds
    models
  DESTINATION
    share/${PROJECT_NAME}
)

ament_package()

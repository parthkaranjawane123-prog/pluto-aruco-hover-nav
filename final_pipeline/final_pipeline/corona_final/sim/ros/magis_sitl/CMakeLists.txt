cmake_minimum_required(VERSION 3.8)
project(magis_sitl C CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(actuator_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)

# ---------------------------------------------------------------------------
# MagisV2 firmware sources are compiled unmodified. A copy of the needed parts
# (src/main, lib/main, PlutoPilot.*) is bundled in firmware/MagisV2 so the
# workspace is self-contained. Use another checkout with -DMAGIS_DIR=/path/to/MagisV2.
# ---------------------------------------------------------------------------
# Default = firmware/MagisV2: the 3.2.2-based tree with the SITL hardware-model edits and the ported 3.9.1 alt-hold /
# baro code (stable under the LQR missions). Stock MagisV2 v3.9.1, what the real drones run, is in firmware/MagisV2_391:
#   colcon build --packages-select magis_sitl --cmake-args -DMAGIS_DIR=$PWD/src/simulation/magis_sitl/firmware/MagisV2_391
# (2026-11-20: stock 3.9.1 matches the real attitude response but the LQR missions oscillate on it; see
#  physical_validation/hw_match. Switch back with -DMAGIS_DIR=$PWD/src/simulation/magis_sitl/firmware/MagisV2.)
# 4 Dec 2026: default = stock 3.9.1 ( sim/sim2real models the real drones; the LQR missions that needed MagisV2 are retired )
# Two firmware builds side by side ( 4 Dec 2026 ):
#   magis_sitl_node      MAGIS_DIR ( default firmware/MagisV2: the 3.2.2-based tree the GCS Gazebo swarm / LQR missions use )
#   magis_sitl_node_391  MAGIS_DIR_391 ( default firmware/MagisV2_391: stock 3.9.1, what the real drones run; sim/sim2real )
# pluto_sitl.launch.py firmware:=391 picks the second.
get_filename_component(_default_magis "${CMAKE_CURRENT_SOURCE_DIR}/firmware/MagisV2" ABSOLUTE)
set(MAGIS_DIR "${_default_magis}" CACHE PATH "Path to the MagisV2 firmware checkout")
get_filename_component(_default_391 "${CMAKE_CURRENT_SOURCE_DIR}/firmware/MagisV2_391" ABSOLUTE)
set(MAGIS_DIR_391 "${_default_391}" CACHE PATH "Path to the stock MagisV2 3.9.1 checkout")
set(MAGIS_TARGET "PRIMUS_V5" CACHE STRING "Firmware target (PRIMUS_V5 = Pluto 1.2)")

function(magis_variant SUF MAGIS_DIR)

  set(FW_SRC  "${MAGIS_DIR}/src/main")
  set(FW_LIB  "${MAGIS_DIR}/lib/main")
  if(NOT EXISTS "${FW_SRC}/mw.cpp")
    message(FATAL_ERROR "MagisV2 firmware not found at ${MAGIS_DIR}")
  endif()
  if(EXISTS "${MAGIS_DIR}/SOURCE.txt")
    set(MAGIS_FW_VER "3.9.1")
    set(MAGIS_API_VER "1.8.0")
  else()
    set(MAGIS_FW_VER "3.2.2")
    set(MAGIS_API_VER "1.2.2")
  endif()
  message(STATUS "magis_sitl: firmware ${MAGIS_DIR} (FW ${MAGIS_FW_VER}), target ${MAGIS_TARGET}")

  file(GLOB_RECURSE FW_SOURCES CONFIGURE_DEPENDS "${FW_SRC}/*.c" "${FW_SRC}/*.cpp")
  # Hardware-only code is replaced by sitl/hal.cpp. main.cpp's init() is
  # re-done (minus hardware setup) in sitl/sitl_fw.cpp.
  list(FILTER FW_SOURCES EXCLUDE REGEX "${FW_SRC}/(drivers|startup|target|vcp)/")
  list(FILTER FW_SOURCES EXCLUDE REGEX "${FW_SRC}/main\\.cpp$")
  list(FILTER FW_SOURCES EXCLUDE REGEX "${FW_SRC}/API-Src/Peripheral-(ADC|PWM)\\.cpp$")
  list(APPEND FW_SOURCES "${MAGIS_DIR}/PlutoPilot.cpp"
                         "${FW_SRC}/drivers/serial.cpp")   # hardware-independent port dispatch

  file(GLOB VL53_INC LIST_DIRECTORIES true "${FW_LIB}/VL53L0X_API/*/inc" "${FW_LIB}/VL53L1X_API/*/inc"
                                            "${FW_LIB}/VL53L0X_API/*/*/inc" "${FW_LIB}/VL53L1X_API/*/*/inc")

  add_library(magis_fw${SUF} SHARED
    ${FW_SOURCES}
    sitl/hal.cpp
    sitl/sitl_fw.cpp
    sitl/tcp_serial.cpp
  )
  target_include_directories(magis_fw${SUF} PRIVATE
    "${FW_SRC}"
    "${FW_SRC}/target/${MAGIS_TARGET}"
    "${MAGIS_DIR}"
    "${FW_LIB}/STM32F30x_StdPeriph_Driver/inc"
    "${FW_LIB}/CMSIS/CM1/CoreSupport"
    "${FW_LIB}/CMSIS/CM1/DeviceSupport/ST/STM32F30x"
    "${FW_LIB}/STM32_USB-FS-Device_Driver/inc"
    "${FW_SRC}/vcp"
    ${VL53_INC}
  )
  target_include_directories(magis_fw${SUF} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
  # Same defines/float behaviour as the firmware Makefile (minus ARM flags).
  target_compile_definitions(magis_fw${SUF} PRIVATE
    ${MAGIS_TARGET} FLASH_SIZE=256 STM32F303xC STM32F303 USE_STDPERIPH_DRIVER
    __FORKNAME__="MAGISV2" __TARGET__="${MAGIS_TARGET}" __FW_VER__="${MAGIS_FW_VER}" __API_VER__="${MAGIS_API_VER}"
    __PROJECT__="DEFAULT" __BUILD_DATE__="sitl" __BUILD_TIME__="sitl"
    MAGIS_SITL=1)
  target_compile_options(magis_fw${SUF} PRIVATE
    -fsingle-precision-constant -ffunction-sections -fdata-sections
    -fvisibility=hidden -w -O2
    $<$<COMPILE_LANGUAGE:C>:-std=gnu17>
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>)
  # Keep every firmware global private to this library (only sitl_* is exported).
  target_link_options(magis_fw${SUF} PRIVATE -Wl,-Bsymbolic -Wl,--no-undefined -Wl,--gc-sections)
  target_link_libraries(magis_fw${SUF} PRIVATE m)

  # Stand-alone smoke test (no ROS): boots the firmware and runs its loop.
  add_executable(fw_smoke_test${SUF} test/fw_smoke_test.cpp)
  target_link_libraries(fw_smoke_test${SUF} magis_fw${SUF})

  # ROS 2 node bridging Gazebo <-> firmware.
  add_executable(magis_sitl_node${SUF} src/magis_sitl_node.cpp)
  target_link_libraries(magis_sitl_node${SUF} magis_fw${SUF})
  ament_target_dependencies(magis_sitl_node${SUF} rclcpp geometry_msgs sensor_msgs nav_msgs std_msgs std_srvs
                            actuator_msgs rosgraph_msgs)

  install(TARGETS magis_fw${SUF} LIBRARY DESTINATION lib)
  install(TARGETS fw_smoke_test${SUF} magis_sitl_node${SUF} DESTINATION lib/${PROJECT_NAME})
endfunction()

magis_variant("" "${MAGIS_DIR}")
magis_variant("_391" "${MAGIS_DIR_391}")

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()

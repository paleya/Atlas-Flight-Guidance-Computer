set(ATLAS_ROLE "recorder" CACHE STRING "recorder or ground")
set_property(CACHE ATLAS_ROLE PROPERTY STRINGS recorder ground)
if(NOT ATLAS_ROLE MATCHES "^(recorder|ground)$")
    message(FATAL_ERROR "ATLAS_ROLE must be recorder or ground")
endif()
get_filename_component(atlas_root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(board "${atlas_root}/Core/Board")
set(units
    Core/runtime.c Core/record.c Core/fault.c Core/dfu.c Helpers/spi_registers.c
    Sensors/motion.c Sensors/stationary.c Sensors/diagnostics.c Sensors/sensor_query.c Sensors/lsm6dsv16b.c Sensors/adxl375.c Sensors/mmc5983ma.c
    Sensors/environment.c Sensors/ms5611.c Sensors/ms5611_math.c Sensors/bno_reports.c
    Sensors/BNO085/atlas_bno085.c Sensors/BNO085/atlas_time.c Sensors/BNO085/SH2/sh2.c
    Sensors/BNO085/SH2/sh2_SensorValue.c Sensors/BNO085/SH2/sh2_util.c Sensors/BNO085/SH2/shtp.c
    Sensors/neo_m9n.c Sensors/ubx.c "Flight State Control/phase.c" "Flight State Control/flight_sim.c" "Ground Station/bridge.c"
    "State Estimation/eskf.c" "State Estimation/navigation.c" "State Estimation/onboard.c"
    "State Estimation/replay_async.c"
    "State Estimation/kinematics.c"
    "Control Algorithm/roll.c" "Control Algorithm/cfd.c" "Control Algorithm/roll_flight.c" "Control Algorithm/servo_pwm.c" "Control Algorithm/hil.c"
    "Control Algorithm/roll_adrc.c" "Control Algorithm/adrc/atlas_attitude_controller.c"
    "Control Algorithm/adrc/atlas_fin_control.c" "Control Algorithm/adrc/atlas_fin_model.c"
    LoRa/link.c LoRa/commands.c LoRa/frame.c LoRa/radio_status.c
    Interface/analog.c Interface/rail_check.c Interface/buzzer.c Interface/serial.c Interface/camera.c
    Interface/pyro_hw.c Interface/pyro_service.c Interface/continuity.c "Flight State Control/pyro.c"
    Logging/storage.c Logging/journal.c Logging/sd_disk.c Logging/FatFs/ff.c)
list(TRANSFORM units PREPEND "${atlas_root}/")
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${units})
# This passive identifier travels in the image, even when the package is copied elsewhere.
find_package(Python3 3.10 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  set(atlas_stamp "${CMAKE_CURRENT_BINARY_DIR}/atlas_source_stamp.c")
  add_custom_target(atlas_source_stamp
      COMMAND "${Python3_EXECUTABLE}" -B "${atlas_root}/Tools/firmware.py" source-id
              --root "${atlas_root}" --write-c "${atlas_stamp}"
      BYPRODUCTS "${atlas_stamp}" VERBATIM)
  add_dependencies(${CMAKE_PROJECT_NAME} atlas_source_stamp)
  target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${atlas_stamp}")
  target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "LINKER:--undefined=atlas_build_source")
endif()
set_property(SOURCE ${units} APPEND PROPERTY COMPILE_OPTIONS -fstack-usage)
# Reset_Handler calls the DFU check before SystemInit enables the FPU.
set_property(SOURCE "${atlas_root}/Core/dfu.c" APPEND PROPERTY COMPILE_OPTIONS
    "$<$<C_COMPILER_ID:GNU>:-mgeneral-regs-only>"
    "$<$<C_COMPILER_ID:Clang,ARMClang,AppleClang>:-mno-implicit-float>")
set(dirs Core Helpers Interface Sensors Sensors/BNO085 Sensors/BNO085/SH2 LoRa Logging
    Logging/FatFs "Ground Station" "Flight State Control" "State Estimation" "Control Algorithm" "Control Algorithm/adrc")
list(TRANSFORM dirs PREPEND "${atlas_root}/")
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${dirs})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "ATLAS_GROUND=$<STREQUAL:${ATLAS_ROLE},ground>")
# HIL sessions run the attitude + ADRC law (Control Algorithm/roll_adrc.c); flight keeps roll_step().
option(ATLAS_HIL_ADRC "HIL runs the ADRC roll law and a closed-loop synthetic plant" ON)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "ATLAS_HIL_ADRC=$<BOOL:${ATLAS_HIL_ADRC}>")
# Standalone hand-roll demonstration: the session starts by itself at power-on. NOT FOR FLIGHT.
# Flight roll control on the ADRC law with the measured servo directions; OFF keeps roll_step().
option(ATLAS_FLIGHT_ADRC "Flight uses the ADRC roll law" ON)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "ATLAS_FLIGHT_ADRC=$<BOOL:${ATLAS_FLIGHT_ADRC}>")
# On-board simulated flight for bench tests of the flight stages. NOT FOR FLIGHT.
option(ATLAS_FLIGHT_SIM "FLIGHT_SIM command runs a simulated flight through the phase machine (not for flight)" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "ATLAS_FLIGHT_SIM=$<BOOL:${ATLAS_FLIGHT_SIM}>")
option(ATLAS_ROLL_DEMO "Start the ADRC roll demonstration by itself at power-on (not for flight)" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "ATLAS_ROLL_DEMO=$<BOOL:${ATLAS_ROLL_DEMO}>")
target_compile_definitions(stm32cubemx INTERFACE HSE_VALUE=8000000UL)
target_link_libraries(${CMAKE_PROJECT_NAME} m)
set_source_files_properties("${atlas_root}/State Estimation/eskf.c"
    "${atlas_root}/State Estimation/navigation.c" "${atlas_root}/State Estimation/onboard.c"
    "${atlas_root}/State Estimation/replay_async.c"
    "${atlas_root}/State Estimation/kinematics.c"
    "${atlas_root}/Control Algorithm/roll.c" "${atlas_root}/Control Algorithm/cfd.c" "${atlas_root}/Control Algorithm/roll_flight.c"
    "${atlas_root}/Control Algorithm/hil.c"
    PROPERTIES COMPILE_OPTIONS "-Wdouble-promotion;-Werror=double-promotion;-fstack-usage")
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES OUTPUT_NAME "atlas-${ATLAS_ROLE}" SUFFIX ".elf")

# Keep all statics, DMA buffers, heap and stack in the 512 KiB AXI SRAM bank.
# Derive the linker script from Cube's current table instead of keeping a second memory map.
file(READ "${board}/STM32H743XX_FLASH.ld" memory_map)
string(REPLACE ">DTCMRAM" ">RAM" memory_map "${memory_map}")
string(REPLACE "ORIGIN(DTCMRAM) + LENGTH(DTCMRAM)" "ORIGIN(RAM) + LENGTH(RAM)" memory_map "${memory_map}")
set(link_script "${CMAKE_CURRENT_BINARY_DIR}/atlas-memory.ld")
file(CONFIGURE OUTPUT "${link_script}" CONTENT "${memory_map}" @ONLY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${board}/STM32H743XX_FLASH.ld")
# Cube's standalone toolchain already supplies a script and nano printf. Use full-width C99 integer formatting.
string(REGEX REPLACE [=[-T "[^"]*STM32H743XX_FLASH.ld"]=] "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
string(REPLACE "--specs=nano.specs" "--specs=nosys.specs" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-T${link_script}" "-Wl,--print-memory-usage")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${link_script}")
set(binary_image "${CMAKE_CURRENT_BINARY_DIR}/atlas-${ATLAS_ROLE}.bin")
set(hex_image "${CMAKE_CURRENT_BINARY_DIR}/atlas-${ATLAS_ROLE}.hex")
add_custom_command(OUTPUT "${binary_image}" "${hex_image}"
    COMMAND ${CMAKE_OBJCOPY} -O binary "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" "${binary_image}"
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" "${hex_image}"
    DEPENDS ${CMAKE_PROJECT_NAME} VERBATIM)
add_custom_target(atlas_images ALL DEPENDS "${binary_image}" "${hex_image}")

cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME BR)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# User application sources
set(MX_User_Src
    # MyLib
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/CANDrive.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/crc_ccitt.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/motorEx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/RobStride2.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/step.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/usb_trans.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/PID_old.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/VESC.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/swerve.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib/JY61.c
    # MyTask
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/Task_Init.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/usb_upper.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/laser.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/yaw_hold.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/Gantry.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/upper_mech.c
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask/swerve_config.c
    # Remote_control
    ${CMAKE_CURRENT_SOURCE_DIR}/Remote_control/comm.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Remote_control/comm_stm32_hal_middle.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Remote_control/data_poll.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Remote_control/My_list.c
    # 485lib
    ${CMAKE_CURRENT_SOURCE_DIR}/485lib/rs485.c
)

# User include paths (keep the same order as the MDK-ARM project:
# MyLib before Remote_control, both of them provide a dataFrame.h)
set(MX_User_Include_Dirs
    ${CMAKE_CURRENT_SOURCE_DIR}/MyTask
    ${CMAKE_CURRENT_SOURCE_DIR}/MyLib
    ${CMAKE_CURRENT_SOURCE_DIR}/Remote_control
    ${CMAKE_CURRENT_SOURCE_DIR}/485lib
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${MX_User_Src}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${MX_User_Include_Dirs}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

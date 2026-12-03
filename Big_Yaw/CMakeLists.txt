cmake_minimum_required(VERSION 3.22)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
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

set(CMAKE_C_FLAGS_DEBUG "-Og -g3")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3")

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME H7_Cmake)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM CXX)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(user_application)
add_subdirectory(user_bsp_driver)
add_subdirectory(IMU)
add_subdirectory(referee_H7_HCM)
add_subdirectory(Nautilus_UI)
add_subdirectory(user_ctrl_task)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
# USE_PWR_LDO_SUPPLY
# USE_HAL_DRIVER
# STM32H723xx
# ARM_MATH_CM7
# __FPU_PRESENT=1U
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    USER_APP_SRC_LIB
    USER_BSP_SRC_LIB
    IMU_LIB_SRC
    REFEREE_SRC_LIB
    NAUTILUS_UI_SRC_LIB
    USER_TASK_SRC_LIB
    #链接DSP库
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/libarm_cortexM7lfsp_math.a
    # Add user defined libraries
)
# add_custom_target(hex DEPENDS ${CMAKE_PROJECT_NAME}
#     COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
#     COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex"
# )

# add_custom_target(flash DEPENDS hex
#     COMMAND "C:/Program Files (x86)/STMicroelectronics/STM32 ST-LINK Utility/ST-LINK Utility/ST-LINK_CLI.exe" -c SWD UR -P ${CMAKE_PROJECT_NAME}.hex -Rst -Run
#     COMMENT "Flashing ${CMAKE_PROJECT_NAME}.hex via ST-Link"
# )

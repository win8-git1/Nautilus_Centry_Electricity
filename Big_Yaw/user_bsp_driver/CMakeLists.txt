cmake_minimum_required(VERSION 3.22)
enable_language(C ASM CXX)
set(USER_BSP_DRIVER_LIB_SRC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/bsp_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/bsp_rc_t.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/unitree.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/hard_fault_detect.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/kalman.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/pid_my.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/slope_plan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SuperCAP.c
)
set(USER_BSP_DRIVER_LIB_INC
${CMAKE_CURRENT_SOURCE_DIR}/inc

)
add_library(USER_BSP_SRC_LIB OBJECT)
add_library(USER_BSP_INC_LIB INTERFACE)

target_include_directories(USER_BSP_INC_LIB INTERFACE ${USER_BSP_DRIVER_LIB_INC})
target_sources(USER_BSP_SRC_LIB PRIVATE ${USER_BSP_DRIVER_LIB_SRC})
target_link_libraries(USER_BSP_SRC_LIB PUBLIC
USER_APP_INC_LIB
USER_BSP_INC_LIB
IMU_LIB_INC
REFEREE_INC_LIB
stm32cubemx
)

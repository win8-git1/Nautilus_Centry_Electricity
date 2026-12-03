cmake_minimum_required(VERSION 3.22)
enable_language(C ASM)
set(USER_APP_LIB_SRC
   ${CMAKE_CURRENT_SOURCE_DIR}/src/bsp_transmit.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/Can_Receive.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/Can_Transmit.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/detect.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/dm_02_rc_control.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/Nautilus_Vision.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/VOFA_VMC.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/yaw_auto_lqr_eso_controller.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/yaw_lqr_cal.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/DM_imu_485.c
)
set(USER_APP_LIB_INC
${CMAKE_CURRENT_SOURCE_DIR}/inc
)
add_library(USER_APP_SRC_LIB OBJECT)
add_library(USER_APP_INC_LIB INTERFACE)
target_include_directories(USER_APP_INC_LIB INTERFACE ${USER_APP_LIB_INC})

target_sources(USER_APP_SRC_LIB PRIVATE ${USER_APP_LIB_SRC})

target_link_libraries(USER_APP_SRC_LIB PUBLIC
stm32cubemx
USER_APP_INC_LIB
USER_BSP_INC_LIB
IMU_LIB_INC
USER_TASK_INC_LIB
)

cmake_minimum_required(VERSION 3.22)
enable_language(C ASM CXX)
set(USER_TASK_LIB_SRC
   ${CMAKE_CURRENT_SOURCE_DIR}/src/Big_Yaw.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/chassis_ctrl.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/chassis_odom.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/decision.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/navigation.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/system.c
   ${CMAKE_CURRENT_SOURCE_DIR}/src/system_data_updata.c

)

set(USER_TASK_LIB_INC
${CMAKE_CURRENT_SOURCE_DIR}/inc
)
add_library(USER_TASK_SRC_LIB OBJECT)
add_library(USER_TASK_INC_LIB INTERFACE)
target_include_directories(USER_TASK_INC_LIB INTERFACE ${USER_TASK_LIB_INC})

target_sources(USER_TASK_SRC_LIB PRIVATE ${USER_TASK_LIB_SRC})

target_link_libraries(USER_TASK_SRC_LIB PUBLIC
stm32cubemx
USER_APP_INC_LIB
USER_BSP_INC_LIB
REFEREE_INC_LIB
IMU_LIB_INC
NAUTILUS_UI_INC_LIB
USER_TASK_INC_LIB
)

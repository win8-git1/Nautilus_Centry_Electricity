cmake_minimum_required(VERSION 3.22)
set(IMU_SRC
${CMAKE_CURRENT_SOURCE_DIR}/src/BMI088driver.c
${CMAKE_CURRENT_SOURCE_DIR}/src/ins_task.c
${CMAKE_CURRENT_SOURCE_DIR}/src/bsp_PWM.c
${CMAKE_CURRENT_SOURCE_DIR}/src/controller.c
${CMAKE_CURRENT_SOURCE_DIR}/src/kalman_filter.c
${CMAKE_CURRENT_SOURCE_DIR}/src/QuaternionEKF.c
${CMAKE_CURRENT_SOURCE_DIR}/src/BMI088Middleware.c
${CMAKE_CURRENT_SOURCE_DIR}/src/transfer_function.c
${CMAKE_CURRENT_SOURCE_DIR}/src/user_lib.c
${CMAKE_CURRENT_SOURCE_DIR}/src/bsp_dwt.c
${CMAKE_CURRENT_SOURCE_DIR}/src/BMI088_Drive_DMA.c

)
set(IMU_INC
${CMAKE_CURRENT_SOURCE_DIR}/inc

)
add_library(IMU_LIB_SRC OBJECT)
add_library(IMU_LIB_INC INTERFACE)

target_sources(IMU_LIB_SRC  PRIVATE ${IMU_SRC})
target_include_directories(IMU_LIB_INC INTERFACE ${IMU_INC})
target_link_libraries(IMU_LIB_SRC PUBLIC
USER_APP_INC_LIB
USER_BSP_INC_LIB
IMU_LIB_INC
stm32cubemx
)

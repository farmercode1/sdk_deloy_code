cmake_minimum_required(VERSION 3.10)

project(dr2_pro_sdk)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()


# 编译选项
add_compile_options(-fPIC)
add_compile_options(-w)
add_compile_options(-Wno-psabi)

set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
endif()

option(BUILD_SIM OFF)
if (BUILD_SIM)
    add_definitions(-DUSE_SIMULATION)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(drdds REQUIRED)

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)


include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/interface/robot
  ${CMAKE_CURRENT_SOURCE_DIR}/src/interface/user_command
  ${CMAKE_CURRENT_SOURCE_DIR}/src/state_machine
  ${CMAKE_CURRENT_SOURCE_DIR}/src/state_machine/state
  ${CMAKE_CURRENT_SOURCE_DIR}/src/run_policy
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/types
  ${CMAKE_CURRENT_SOURCE_DIR}/include/utils
  ${THIRD_PARTY}/eigen/
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
)

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

set(CMAKE_INSTALL_RPATH 
  ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
)

add_executable(sdk_deploy src/main.cpp)

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

ament_target_dependencies(sdk_deploy
  rclcpp
  drdds
)

target_link_libraries(sdk_deploy
  onnxruntime
  pthread
  m
  rt
  dl
)

install(TARGETS sdk_deploy
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()

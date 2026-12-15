cmake_minimum_required(VERSION 3.16)

# For a CMake project that does not use libnima. In your CMakeLists.txt:
#
#   add_subdirectory(osal)
#   add_subdirectory(ee24)
#   target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::ee24)
#
# INTERFACE on purpose, the same kind of target libnima writes: ee24.c is
# compiled as part of your own target, so it finds main.h and the HAL with your
# include paths and defines. The host tests are a project of their own, in test/.

add_library(ee24_lib INTERFACE)
add_library(nimaltd::ee24 ALIAS ee24_lib)

target_sources(ee24_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src/ee24.c)
target_include_directories(ee24_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(ee24_lib INTERFACE c_std_11)

# ee24 waits and locks through osal. Add it to the build as well, with
# add_subdirectory(osal), before or after this one.
target_link_libraries(ee24_lib INTERFACE nimaltd::osal)

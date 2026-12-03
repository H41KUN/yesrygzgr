cmake_minimum_required(VERSION 3.20)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded")   # static CRT, no vcredist needed
project(driver_glide C CXX)
set(CMAKE_CXX_STANDARD 17)

include(FetchContent)
# SOURCE_SUBDIR points at a nonexistent dir so we only download, not build, these.
FetchContent_Declare(openvr
  GIT_REPOSITORY https://github.com/ValveSoftware/openvr.git
  GIT_TAG v2.2.3
  SOURCE_SUBDIR _none)
FetchContent_Declare(minhook
  GIT_REPOSITORY https://github.com/TsudaKageyu/minhook.git
  GIT_TAG v1.3.3
  SOURCE_SUBDIR _none)
FetchContent_MakeAvailable(openvr minhook)

add_library(driver_glide SHARED
  src/driver.cpp
  ${minhook_SOURCE_DIR}/src/buffer.c
  ${minhook_SOURCE_DIR}/src/hook.c
  ${minhook_SOURCE_DIR}/src/trampoline.c
  ${minhook_SOURCE_DIR}/src/hde/hde64.c)
target_include_directories(driver_glide PRIVATE
  ${openvr_SOURCE_DIR}/headers
  ${minhook_SOURCE_DIR}/include)
target_link_libraries(driver_glide PRIVATE winmm)

install(TARGETS driver_glide RUNTIME DESTINATION glide/bin/win64)
install(DIRECTORY driver/glide/ DESTINATION glide)

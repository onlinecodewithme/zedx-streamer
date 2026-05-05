cmake_minimum_required(VERSION 3.10)
project(zed_receiver VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type")

# ── ZED SDK ──────────────────────────────────────────────────
find_package(ZED REQUIRED)
find_package(CUDA ${ZED_CUDA_VERSION} REQUIRED)
find_package(OpenCV REQUIRED)

option(LINK_SHARED_ZED "Link with the ZED SDK shared library" ON)

include_directories(
    ${ZED_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

link_directories(
    ${ZED_LIBRARY_DIR}
    ${CUDA_LIBRARY_DIRS}
    ${OpenCV_LIBRARY_DIRS}
)

add_executable(zed_receiver src/main.cpp)
add_executable(zed_receiver_headless src/main_headless.cpp)

if(LINK_SHARED_ZED)
    set(ZED_LIBS ${ZED_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_CUDART_LIBRARY})
else()
    set(ZED_LIBS ${ZED_STATIC_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_LIBRARY})
endif()

target_link_libraries(zed_receiver
    ${ZED_LIBS}
    ${OpenCV_LIBRARIES}
    pthread
    stdc++fs
)

target_link_libraries(zed_receiver_headless
    ${ZED_LIBS}
    pthread
    stdc++fs
)

# Jetson / x86 optimisation flags
target_compile_options(zed_receiver PRIVATE -O3 -march=native)

message(STATUS "ZED SDK:  ${ZED_INCLUDE_DIRS}")
message(STATUS "CUDA:     ${CUDA_INCLUDE_DIRS}")
message(STATUS "OpenCV:   ${OpenCV_VERSION}")

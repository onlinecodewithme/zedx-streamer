cmake_minimum_required(VERSION 3.10)
project(zed_rtsp_bridge VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type")

# ── ZED SDK ──────────────────────────────────────────────────
find_package(ZED REQUIRED)
find_package(CUDA ${ZED_CUDA_VERSION} REQUIRED)

option(LINK_SHARED_ZED "Link with the ZED SDK shared library" ON)

# ── GStreamer ────────────────────────────────────────────────
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED
    gstreamer-1.0
    gstreamer-rtsp-server-1.0
    gstreamer-app-1.0
)

include_directories(
    ${ZED_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIRS}
    ${GST_INCLUDE_DIRS}
)

link_directories(
    ${ZED_LIBRARY_DIR}
    ${CUDA_LIBRARY_DIRS}
    ${GST_LIBRARY_DIRS}
)

add_executable(zed_rtsp_bridge src/main.cpp)

if(LINK_SHARED_ZED)
    set(ZED_LIBS ${ZED_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_CUDART_LIBRARY})
else()
    set(ZED_LIBS ${ZED_STATIC_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_LIBRARY})
endif()

target_link_libraries(zed_rtsp_bridge
    ${ZED_LIBS}
    ${GST_LIBRARIES}
    pthread
)

target_compile_options(zed_rtsp_bridge PRIVATE -O3 -march=native)

message(STATUS "ZED SDK:    ${ZED_INCLUDE_DIRS}")
message(STATUS "CUDA:       ${CUDA_INCLUDE_DIRS}")
message(STATUS "GStreamer:   ${GST_VERSION}")

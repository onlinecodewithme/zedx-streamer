cmake_minimum_required(VERSION 3.10)
project(zed_sender VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type")

# ── ZED SDK ──────────────────────────────────────────────────
find_package(ZED REQUIRED)
find_package(CUDA ${ZED_CUDA_VERSION} REQUIRED)

# ── Control API: Boost.Beast (header-only) + nlohmann/json ───
find_package(Boost 1.70 REQUIRED)
find_package(nlohmann_json 3 REQUIRED)

option(LINK_SHARED_ZED "Link with the ZED SDK shared library" ON)

include_directories(
    ${ZED_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIRS}
)

link_directories(
    ${ZED_LIBRARY_DIR}
    ${CUDA_LIBRARY_DIRS}
)

add_executable(zed_sender src/main.cpp src/control_api.cpp)

if(LINK_SHARED_ZED)
    set(ZED_LIBS ${ZED_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_CUDART_LIBRARY})
else()
    set(ZED_LIBS ${ZED_STATIC_LIBRARIES} ${CUDA_CUDA_LIBRARY} ${CUDA_LIBRARY})
endif()

target_link_libraries(zed_sender ${ZED_LIBS} Boost::boost nlohmann_json::nlohmann_json pthread)

# Optimise for Jetson (ARM) / x86
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    target_compile_options(zed_sender PRIVATE -O3 -march=native)
else()
    target_compile_options(zed_sender PRIVATE -O3 -march=native)
endif()

message(STATUS "ZED SDK: ${ZED_INCLUDE_DIRS}")
message(STATUS "CUDA:    ${CUDA_INCLUDE_DIRS}")

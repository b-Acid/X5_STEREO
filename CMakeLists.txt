cmake_minimum_required(VERSION 3.16)
project(stereo_recorder CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_CXX_FLAGS_DEBUG   "-g -O0")

# -------------------------------------------------------------------------
# Paths (matching /app/multimedia_samples/Makefile.in)
# -------------------------------------------------------------------------
set(HR_BUILD_OUTPUT_DIR /usr/hobot)
set(MIPI_CAM_SENSOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/sensor)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    /usr/include                               # hbn_api.h, hb_mem_mgr.h, vin_cfg.h, vse_cfg.h …
    ${HR_BUILD_OUTPUT_DIR}/include             # other hobot headers
    ${MIPI_CAM_SENSOR_DIR}                     # x5-specific vp_sensors.h (has extern "C" guard)
)

link_directories(
    ${HR_BUILD_OUTPUT_DIR}/lib
)

# Use x5-specific sensor sources from hobot_mipi_cam
file(GLOB VP_SENSOR_SRCS
    ${MIPI_CAM_SENSOR_DIR}/*.c
)

# -------------------------------------------------------------------------
# stereo_recorder
# -------------------------------------------------------------------------
add_executable(stereo_recorder
    src/main.cpp
    src/camera.cpp
    src/recorder.cpp
    src/sync.cpp
    src/web_bridge.cpp
    ${VP_SENSOR_SRCS}
)

target_link_libraries(stereo_recorder
    cam         # hbn_camera_* / hbn_vflow_* / hbn_vnode_*
    vpf         # vpf pipeline
    hbmem       # hb_mem_*
    cjson
    alog
    pthread
    rt          # POSIX shared memory (shm_open, shm_unlink)
    dl
)

set_target_properties(stereo_recorder PROPERTIES
    BUILD_RPATH   "${HR_BUILD_OUTPUT_DIR}/lib"
    INSTALL_RPATH "${HR_BUILD_OUTPUT_DIR}/lib"
)

# -------------------------------------------------------------------------
# unpack_sraw  (pure C++, no hardware libs)
# -------------------------------------------------------------------------
add_executable(unpack_sraw src/unpack_sraw.cpp)

# -------------------------------------------------------------------------
install(TARGETS stereo_recorder unpack_sraw RUNTIME DESTINATION bin)

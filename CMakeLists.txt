cmake_minimum_required(VERSION 3.14)
project(pifpv C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCAMERA REQUIRED libcamera)

# --- RPi Zero 2W (ARM Cortex-A53) 优化 ---
set(PIFPV_MCPU "cortex-a53" CACHE STRING "GCC -mcpu tuning")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" AND PIFPV_MCPU)
    add_compile_options(-mcpu=${PIFPV_MCPU} -flto -ffunction-sections -fdata-sections)
    add_link_options(-flto -Wl,--gc-sections)
endif()
# --- 源码目录 ---
set(CPP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/cpp")

# --- zfec 里德-所罗门前向纠错(纯 C 源) ---
set(ZFEC_FEC_SRC "${CMAKE_CURRENT_SOURCE_DIR}/third_party/zfec/zfec/fec.c")
set_source_files_properties(${ZFEC_FEC_SRC} PROPERTIES LANGUAGE C)

# --- FPV 主应用(单进程多类架构, 含 FPV 入口) ---
add_executable(fpv
    ${CPP_DIR}/protocol.cpp ${CPP_DIR}/fpv_config.cpp ${CPP_DIR}/codec.cpp ${CPP_DIR}/router.cpp
    ${CPP_DIR}/telemetry.cpp ${CPP_DIR}/network.cpp ${CPP_DIR}/camera.cpp ${CPP_DIR}/encoder.cpp
    ${CPP_DIR}/fc_bridge.cpp ${CPP_DIR}/fpv_app.cpp ${CPP_DIR}/fpv_main.cpp ${ZFEC_FEC_SRC})
target_include_directories(fpv PRIVATE ${LIBCAMERA_INCLUDE_DIRS}
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/zfec/zfec")
target_link_libraries(fpv PRIVATE ${LIBCAMERA_LIBRARIES} pthread)

# --- 守护进程(启动/保活/退出 FPV 进程) ---
add_executable(daemon ${CPP_DIR}/daemon.cpp)
target_link_libraries(daemon PRIVATE pthread)

# --- 抓拍照片 JPEG 编码(libjpeg-turbo) ---
find_package(JPEG)
if(JPEG_FOUND)
    target_link_libraries(fpv PRIVATE ${JPEG_LIBRARIES})
    target_include_directories(fpv PRIVATE ${JPEG_INCLUDE_DIRS})
    target_compile_definitions(fpv PRIVATE HAVE_JPEG=1)
    message(STATUS "JPEG support enabled (${JPEG_LIBRARIES})")
else()
    message(STATUS "JPEG not found, photos saved as NV12 only")
endif()

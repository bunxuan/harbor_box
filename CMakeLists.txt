# CMakeLists.txt — RK3568/3588 边缘巡检盒子 框架源码
# 目标: C++17, 仅标准库 + 线程库即可编译(硬件后端为软件仿真, 生产替换见 README)。
#
# 交叉编译瑞芯微(示例):
#   cmake -B build-arm -DCMAKE_TOOLCHAIN_FILE=toolchain-aarch64.cmake \
#         -DCMAKE_CXX_FLAGS="-mcpu=cortex-a76 -O2" && cmake --build build-arm
cmake_minimum_required(VERSION 3.16)
project(iotbox_arch LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
enable_testing()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
    add_compile_options(/W4 /wd4100 /utf-8)
else()
    add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

# 线程库(POSIX 下为 pthread)
find_package(Threads REQUIRED)

# 框架静态库: 除 main 外的全部实现
add_library(iotbox STATIC
    src/core/json.cpp
    src/core/logx.cpp
    src/core/runtime.cpp
    src/core/hardware_metrics.cpp
    src/config/app_config.cpp
    src/driver/driver.cpp
    src/presentation/presentation.cpp
    src/presentation/curl_cli_http.cpp
    src/presentation/yongyao_codec.cpp
    src/business/inspection_judge.cpp
    src/business/business.cpp
    src/business/inspection/inspection_orchestrator.cpp
    src/business/inspection/inspection_route.cpp
    src/business/inspection/inspection_events.cpp
    src/business/inspection/inspection_units.cpp
    src/business/inspection/report_unit.cpp
    src/business/inspection/upload_worker.cpp
)
target_include_directories(iotbox PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(iotbox PUBLIC Threads::Threads)

# —— 可选: MQTT 真客户端（libmosquitto；Windows 无此库，默认 OFF，保持空壳端点）——
option(IOTBOX_WITH_MQTT "Build MQTT client (libmosquitto)" OFF)
if(IOTBOX_WITH_MQTT)
    find_path(MOSQUITTO_INCLUDE_DIR mosquitto.h)
    find_library(MOSQUITTO_LIBRARY NAMES mosquitto)
    if(NOT MOSQUITTO_INCLUDE_DIR OR NOT MOSQUITTO_LIBRARY)
        message(FATAL_ERROR "IOTBOX_WITH_MQTT=ON 但找不到 libmosquitto（apt install libmosquitto-dev）")
    endif()
    target_include_directories(iotbox PRIVATE ${MOSQUITTO_INCLUDE_DIR})
    target_link_libraries(iotbox PUBLIC ${MOSQUITTO_LIBRARY})
    target_compile_definitions(iotbox PRIVATE IOTBOX_WITH_MQTT=1)
endif()

# 实验室单通道真机入口(192.168.31.99 NVR / D1)
add_executable(iotbox_lab src/apps/lab_main.cpp src/apps/inspection_assembly.cpp)
target_link_libraries(iotbox_lab PRIVATE iotbox)

# 实验室快照命令：按预置位逐个转向 + 抓图（Snapshot），不推理/不上报。
# 只碰设备层，所以不链 iotbox_vision/iotbox_rknn，Windows 上也能直接跑。
add_executable(iotbox_shots src/apps/preset_shots.cpp)
target_link_libraries(iotbox_shots PRIVATE iotbox)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
    target_link_libraries(iotbox_shots PRIVATE stdc++fs)
endif()

# 统一 JSON 配置装载自检（不启动设备/线程）
add_executable(iotbox_config_dump src/apps/config_dump.cpp)
target_link_libraries(iotbox_config_dump PRIVATE iotbox)

# 永耀链独立测试(断言式, 协议/判定/采图/执行单元/全链路)
add_executable(yongyao_test tests/yongyao_chain_test.cpp)
target_link_libraries(yongyao_test PRIVATE iotbox)
add_test(NAME yongyao_chain COMMAND yongyao_test)

# —— 可选: RK3588 真机回放（OpenCV + librknnrt）——
# 只在 Linux/板端构建；Windows/无 RKNN 环境仍保留原 targets。
option(IOTBOX_WITH_RKNN "Build RKNN replay on RK3588" ON)
if(UNIX AND IOTBOX_WITH_RKNN)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(OPENCV4 QUIET opencv4)
    endif()
    # 独立的 offset 探针 + 可注入的 ECC 偏移实现：只依赖 OpenCV，不依赖 RKNN。
    if(OPENCV4_FOUND)
        add_library(iotbox_vision STATIC
            src/vision/ecc_offset.cpp
            src/vision/image_codec.cpp
            src/vision/clarity.cpp
            src/vision/report_image.cpp
            src/vision/yolo_detect.cpp
        )
        target_include_directories(iotbox_vision PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${OPENCV4_INCLUDE_DIRS})
        target_link_directories(iotbox_vision PUBLIC ${OPENCV4_LIBRARY_DIRS})
        target_link_libraries(iotbox_vision PUBLIC iotbox ${OPENCV4_LIBRARIES})

        # 报告配图的中文文案需要 opencv_contrib 的 freetype(板端不一定装)：
        # 找到就用 FreeType2 画红底白字，找不到只画框，不阻断构建。
        find_path(OPENCV_FREETYPE_INCLUDE opencv2/freetype.hpp HINTS ${OPENCV4_INCLUDE_DIRS})
        find_library(OPENCV_FREETYPE_LIB opencv_freetype HINTS ${OPENCV4_LIBRARY_DIRS})
        if(OPENCV_FREETYPE_INCLUDE AND OPENCV_FREETYPE_LIB)
            target_compile_definitions(iotbox_vision PUBLIC IOTBOX_HAVE_FREETYPE=1)
            target_link_libraries(iotbox_vision PUBLIC ${OPENCV_FREETYPE_LIB})
            message(STATUS "report image text enabled: ${OPENCV_FREETYPE_LIB}")
        else()
            message(STATUS "report image text disabled (opencv_freetype not found), box only")
        endif()

        add_executable(iotbox_offset_probe src/apps/offset_probe.cpp)
        target_link_libraries(iotbox_offset_probe PRIVATE iotbox_vision)
        message(STATUS "offset probe enabled: OpenCV ${OPENCV4_VERSION}")
    else()
        message(STATUS "offset probe skipped (OpenCV not found)")
    endif()

    find_path(RKNN_INCLUDE_DIR rknn_api.h
              HINTS /tzr/rknn_model_zoo/3rdparty/rknpu2/include
                    /usr/include /usr/local/include)
    find_library(RKNN_LIBRARY rknnrt HINTS /usr/lib /usr/local/lib)

    if(OPENCV4_FOUND AND RKNN_INCLUDE_DIR AND RKNN_LIBRARY)
        add_library(iotbox_rknn STATIC
            src/business/inspection/rknn_inspector.cpp
            src/vision/rknn_model.cpp
            src/business/person/person_inspector.cpp
            src/business/person/person_config.cpp
            src/business/person/person_orchestrator.cpp
        )
        target_include_directories(iotbox_rknn PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${OPENCV4_INCLUDE_DIRS}
            ${RKNN_INCLUDE_DIR})
        target_link_directories(iotbox_rknn PUBLIC ${OPENCV4_LIBRARY_DIRS})
        target_link_libraries(iotbox_rknn PUBLIC iotbox_vision ${RKNN_LIBRARY})

        add_executable(iotbox_replay src/apps/replay_main.cpp)
        target_link_libraries(iotbox_replay PRIVATE iotbox iotbox_rknn)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
            target_link_libraries(iotbox_replay PRIVATE stdc++fs)
        endif()

        # 人员业务常驻入口：每 interval 一轮 -> 三类告警 -> cameraAlarm POST
        add_executable(iotbox_person_main src/apps/person_main.cpp)
        target_link_libraries(iotbox_person_main PRIVATE iotbox iotbox_rknn)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
            target_link_libraries(iotbox_person_main PRIVATE stdc++fs)
        endif()

        # 人员业务离线探针：按 person.json 加载模型/图片，出检测结果（不连 NVR、不上报）
        add_executable(iotbox_person_probe src/apps/person_probe.cpp)
        target_link_libraries(iotbox_person_probe PRIVATE iotbox iotbox_rknn)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
            target_link_libraries(iotbox_person_probe PRIVATE stdc++fs)
        endif()

        # 生产巡检入口：统一读 config.json，真实 NVR + RKNN + HTTP 上报
        add_executable(iotbox_inspect src/apps/inspect_main.cpp src/apps/inspection_assembly.cpp)
        target_link_libraries(iotbox_inspect PRIVATE iotbox iotbox_rknn)
        target_compile_definitions(iotbox_inspect PRIVATE IOTBOX_ASSEMBLY_WITH_RKNN=1)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
            target_link_libraries(iotbox_inspect PRIVATE stdc++fs)
        endif()
        message(STATUS "RKNN replay enabled: ${RKNN_LIBRARY}, OpenCV ${OPENCV4_VERSION}")
    else()
        message(STATUS "RKNN replay skipped (OpenCV=${OPENCV4_FOUND}, rknn_api=${RKNN_INCLUDE_DIR}, rknnrt=${RKNN_LIBRARY})")
    endif()
endif()

# 实验室入口按构建能力挂真机实现：
#   iotbox_vision 存在 -> 挂 ECC 偏移(--rknn 与否都用)
#   iotbox_rknn 存在   -> 支持 --rknn 真实推理
# 两个都不存在时保持纯 Mock + 零偏移，并在启动时明确打印，不静默降级。
if(TARGET iotbox_vision)
    target_link_libraries(iotbox_lab PRIVATE iotbox_vision)
    target_compile_definitions(iotbox_lab PRIVATE IOTBOX_ASSEMBLY_WITH_ECC=1)
    if(TARGET iotbox_inspect)
        target_compile_definitions(iotbox_inspect PRIVATE IOTBOX_ASSEMBLY_WITH_ECC=1)
    endif()
endif()
if(TARGET iotbox_rknn)
    target_link_libraries(iotbox_lab PRIVATE iotbox_rknn)
    target_compile_definitions(iotbox_lab PRIVATE IOTBOX_ASSEMBLY_WITH_RKNN=1)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
        target_link_libraries(iotbox_lab PRIVATE stdc++fs)
    endif()
endif()

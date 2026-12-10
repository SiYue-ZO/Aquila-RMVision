cmake_minimum_required(VERSION 3.20)

project(AquilaRMVision VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options($<$<CXX_COMPILER_ID:MSVC>:/utf-8>)

include(GNUInstallDirs)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

option(RMVISION_BUILD_TESTS "Build detector tests and preview tools" OFF)
option(RMVISION_ENABLE_YOLOV5 "Build the OpenVINO YOLOv5 detector" OFF)
option(RMVISION_ENABLE_HIKROBOT "Enable Hikrobot MVS in camera_detect_test" OFF)

if(RMVISION_ENABLE_HIKROBOT AND NOT RMVISION_BUILD_TESTS)
    message(FATAL_ERROR "RMVISION_ENABLE_HIKROBOT requires RMVISION_BUILD_TESTS=ON")
endif()

set(RMVISION_OPENCV_COMPONENTS core imgproc imgcodecs highgui videoio)
if(RMVISION_ENABLE_YOLOV5)
    list(APPEND RMVISION_OPENCV_COMPONENTS dnn)
    find_package(OpenVINO CONFIG REQUIRED COMPONENTS Runtime)
endif()
find_package(OpenCV 4 REQUIRED COMPONENTS ${RMVISION_OPENCV_COMPONENTS})

# 检测器独立成库，应用和离线测试复用同一份算法。
add_library(rmvision_detector
    src/components/detector/detector.cpp
)
target_compile_features(rmvision_detector PUBLIC cxx_std_20)
target_include_directories(rmvision_detector PUBLIC src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rmvision_detector PUBLIC opencv_core opencv_imgproc)
if(RMVISION_ENABLE_YOLOV5)
    target_sources(rmvision_detector PRIVATE src/components/detector/yolov5.cpp)
    target_compile_definitions(rmvision_detector PRIVATE RMVISION_ENABLE_YOLOV5)
    target_link_libraries(rmvision_detector PRIVATE openvino::runtime opencv_dnn)
endif()
target_compile_options(rmvision_detector PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

add_executable(rmvision_hello
    src/hello_world.cpp
)

add_executable(rmvision_demo
    src/runtime/main.cpp
    src/runtime/application.cpp
)

target_compile_features(rmvision_hello PRIVATE cxx_std_20)
target_include_directories(rmvision_hello PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rmvision_hello PRIVATE opencv_core)
target_compile_options(rmvision_hello PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

target_compile_features(rmvision_demo PRIVATE cxx_std_20)
target_include_directories(rmvision_demo PRIVATE src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rmvision_demo PRIVATE rmvision_detector opencv_imgcodecs opencv_highgui)
target_compile_options(rmvision_demo PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

install(TARGETS rmvision_hello
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(TARGETS rmvision_demo
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

if(RMVISION_BUILD_TESTS)
    enable_testing()
    add_executable(detector_test tests/detector_test.cpp)
    target_link_libraries(detector_test PRIVATE rmvision_detector opencv_imgcodecs)
    target_compile_options(detector_test PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
        $<$<CXX_COMPILER_ID:MSVC>:/W4>
    )
    add_test(NAME detector_regression
        COMMAND detector_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/media/2color.png")
    add_test(NAME detector_app
        COMMAND rmvision_demo "${CMAKE_CURRENT_SOURCE_DIR}/tests/media/2color.png"
                "${CMAKE_CURRENT_BINARY_DIR}/tests/2color_detected.png")

    # 视频评估手动执行，避免将本地视频和耗时编码加入常规回归。
    add_executable(detector_video_test tests/detector_video_test.cpp)
    target_link_libraries(detector_video_test PRIVATE
        rmvision_detector opencv_videoio opencv_imgcodecs)
    target_compile_options(detector_video_test PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
        $<$<CXX_COMPILER_ID:MSVC>:/W4>
    )

    add_executable(camera_detect_test
        tests/camera_detect_test.cpp
        src/components/camera/frame_source.cpp)
    target_link_libraries(camera_detect_test PRIVATE
        rmvision_detector opencv_videoio opencv_highgui)
    target_compile_options(camera_detect_test PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
        $<$<CXX_COMPILER_ID:MSVC>:/W4>
    )

    if(RMVISION_ENABLE_HIKROBOT)
        if(NOT WIN32 OR NOT CMAKE_CXX_COMPILER_ARCHITECTURE_ID STREQUAL "x64")
            message(FATAL_ERROR "Hikrobot MVS support currently requires Windows x64")
        endif()
        set(MVS_SDK_DIR "$ENV{MVCAM_COMMON_RUNENV}" CACHE PATH "Hikrobot MVS Development directory")
        set(mvs_include_dir "${MVS_SDK_DIR}/Includes")
        set(mvs_library "${MVS_SDK_DIR}/Libraries/win64/MvCameraControl.lib")
        if(NOT EXISTS "${mvs_include_dir}/MvCameraControl.h" OR NOT EXISTS "${mvs_library}")
            message(FATAL_ERROR "Set MVS_SDK_DIR to the Hikrobot MVS Development directory (Includes and Libraries/win64)")
        endif()
        target_sources(camera_detect_test PRIVATE src/components/camera/hikrobot_frame_source.cpp)
        target_compile_definitions(camera_detect_test PRIVATE RMVISION_ENABLE_HIKROBOT)
        target_include_directories(camera_detect_test SYSTEM PRIVATE "${mvs_include_dir}")
        target_link_libraries(camera_detect_test PRIVATE "${mvs_library}")
    endif()
endif()

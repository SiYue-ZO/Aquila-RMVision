cmake_minimum_required(VERSION 3.20)

project(AquilaRMVision VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "Aquila RMVision is intended for Ubuntu")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(GNUInstallDirs)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

option(RMVISION_BUILD_TESTS "Build detector tests and preview tools" OFF)
option(RMVISION_ENABLE_YOLO "Build the OpenVINO YOLO detector" OFF)
option(RMVISION_ENABLE_HIKROBOT "Enable Hikrobot MVS in camera_detect_test" OFF)

if(RMVISION_ENABLE_HIKROBOT AND NOT RMVISION_BUILD_TESTS)
    message(FATAL_ERROR "RMVISION_ENABLE_HIKROBOT requires RMVISION_BUILD_TESTS=ON")
endif()

set(RMVISION_OPENCV_COMPONENTS core imgproc imgcodecs highgui videoio)
if(RMVISION_ENABLE_YOLO)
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
if(RMVISION_ENABLE_YOLO)
    target_sources(rmvision_detector PRIVATE src/components/detector/yolo.cpp)
    target_compile_definitions(rmvision_detector PRIVATE RMVISION_ENABLE_YOLO)
    target_link_libraries(rmvision_detector PRIVATE openvino::runtime opencv_dnn)
endif()
target_compile_options(rmvision_detector PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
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
)

target_compile_features(rmvision_demo PRIVATE cxx_std_20)
target_include_directories(rmvision_demo PRIVATE src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rmvision_demo PRIVATE rmvision_detector opencv_imgcodecs opencv_highgui)
target_compile_options(rmvision_demo PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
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
    )

    add_executable(camera_detect_test
        tests/camera_detect_test.cpp
        src/components/camera/frame_source.cpp)
    target_link_libraries(camera_detect_test PRIVATE
        rmvision_detector opencv_videoio opencv_highgui)
    target_compile_options(camera_detect_test PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>
    )

    if(RMVISION_ENABLE_HIKROBOT)
        set(mvs_default_dir "$ENV{MVCAM_COMMON_RUNENV}")
        if(NOT EXISTS "${mvs_default_dir}/include/MvCameraControl.h")
            set(mvs_default_dir "/opt/MVS")
        endif()
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
            set(mvs_library_suffixes lib/64 lib/amd64 lib/x86_64 lib)
        elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
            set(mvs_library_suffixes lib/aarch64 lib/arm64 lib/64 lib)
        else()
            message(FATAL_ERROR "Hikrobot MVS is unavailable for Linux ${CMAKE_SYSTEM_PROCESSOR}")
        endif()

        set(MVS_SDK_DIR "${mvs_default_dir}" CACHE PATH "Hikrobot MVS SDK directory")
        unset(mvs_include_dir CACHE)
        unset(mvs_library CACHE)
        find_path(mvs_include_dir MvCameraControl.h PATHS "${MVS_SDK_DIR}"
            PATH_SUFFIXES include NO_DEFAULT_PATH)
        find_library(mvs_library MvCameraControl PATHS "${MVS_SDK_DIR}"
            PATH_SUFFIXES ${mvs_library_suffixes} NO_DEFAULT_PATH)
        if(NOT mvs_include_dir OR NOT mvs_library)
            message(FATAL_ERROR
                "Set MVS_SDK_DIR to the Hikrobot SDK root containing the headers and native library for this platform")
        endif()

        include(CheckCXXSourceCompiles)
        include(CMakePushCheckState)
        cmake_push_check_state(RESET)
        set(CMAKE_REQUIRED_INCLUDES "${mvs_include_dir}")
        set(CMAKE_REQUIRED_LIBRARIES "${mvs_library}")
        unset(RMVISION_MVS_HAS_SDK_LIFECYCLE CACHE)
        check_cxx_source_compiles([=[
            #include <MvCameraControl.h>
            int main() { return MV_CC_Initialize() | MV_CC_Finalize(); }
        ]=] RMVISION_MVS_HAS_SDK_LIFECYCLE)
        cmake_pop_check_state()
        if(RMVISION_MVS_HAS_SDK_LIFECYCLE)
            target_compile_definitions(camera_detect_test PRIVATE RMVISION_MVS_HAS_SDK_LIFECYCLE)
        endif()
        target_sources(camera_detect_test PRIVATE src/components/camera/hikrobot_frame_source.cpp)
        target_compile_definitions(camera_detect_test PRIVATE RMVISION_ENABLE_HIKROBOT)
        target_include_directories(camera_detect_test SYSTEM PRIVATE "${mvs_include_dir}")
        target_link_libraries(camera_detect_test PRIVATE "${mvs_library}")
    endif()
endif()

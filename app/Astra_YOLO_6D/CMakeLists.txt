cmake_minimum_required(VERSION 3.24)

project(vision6d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc videoio calib3d flann)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(nlohmann_json REQUIRED)

set(OPENNI2_ROOT
    "$ENV{HOME}/.local/opt/orbbec-openni"
    CACHE PATH
    "Orbbec OpenNI2 SDK root"
)

find_path(OPENNI2_INCLUDE_DIR
    NAMES OpenNI.h
    PATHS "${OPENNI2_ROOT}/Include"
    NO_DEFAULT_PATH
    REQUIRED
)
find_library(OPENNI2_LIBRARY
    NAMES OpenNI2
    PATHS "${OPENNI2_ROOT}/libs"
    NO_DEFAULT_PATH
    REQUIRED
)

set(OPENNI2_DRIVER_DIR "${OPENNI2_ROOT}/libs/OpenNI2/Drivers")
if(NOT EXISTS "${OPENNI2_DRIVER_DIR}/liborbbec.so")
    message(FATAL_ERROR
        "Orbbec OpenNI2 driver not found: ${OPENNI2_DRIVER_DIR}/liborbbec.so"
    )
endif()

add_library(OpenNI2::OpenNI2 UNKNOWN IMPORTED)
set_target_properties(OpenNI2::OpenNI2 PROPERTIES
    IMPORTED_LOCATION "${OPENNI2_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${OPENNI2_INCLUDE_DIR}"
)

add_executable(vision6d_environment_smoke
    apps/environment_smoke.cpp
)

add_executable(vision6d_camera_probe
    apps/camera_probe.cpp
)

add_library(vision6d_camera
    src/camera/astra_camera.cpp
)
target_include_directories(vision6d_camera PUBLIC include)
target_link_libraries(vision6d_camera PUBLIC
    ${OpenCV_LIBS}
    OpenNI2::OpenNI2
)

add_executable(vision6d_rgbd_capture
    apps/rgbd_capture.cpp
)
target_link_libraries(vision6d_rgbd_capture PRIVATE
    vision6d_camera
    yaml-cpp
)

add_executable(vision6d_rgbd_snapshot
    apps/rgbd_snapshot.cpp
)
target_link_libraries(vision6d_rgbd_snapshot PRIVATE
    vision6d_camera
    yaml-cpp
)

target_link_libraries(vision6d_environment_smoke PRIVATE
    ${OpenCV_LIBS}
    Eigen3::Eigen
    yaml-cpp
    spdlog::spdlog
    nlohmann_json::nlohmann_json
    OpenNI2::OpenNI2
)

target_link_libraries(vision6d_camera_probe PRIVATE
    OpenNI2::OpenNI2
)

function(copy_openni_runtime target_name)
    add_custom_command(TARGET ${target_name} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${OPENNI2_ROOT}/libs/OpenNI.ini"
            "$<TARGET_FILE_DIR:${target_name}>/OpenNI.ini"
        COMMAND ${CMAKE_COMMAND} -E make_directory
            "$<TARGET_FILE_DIR:${target_name}>/OpenNI2/Drivers"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${OPENNI2_DRIVER_DIR}/liborbbec.so"
            "${OPENNI2_DRIVER_DIR}/orbbec.ini"
            "${OPENNI2_DRIVER_DIR}/libOniFile.so"
            "${OPENNI2_DRIVER_DIR}/OniFile.ini"
            "$<TARGET_FILE_DIR:${target_name}>/OpenNI2/Drivers"
        COMMENT "Copying Orbbec OpenNI2 runtime drivers for ${target_name}"
    )
endfunction()

copy_openni_runtime(vision6d_camera_probe)
copy_openni_runtime(vision6d_rgbd_capture)
copy_openni_runtime(vision6d_rgbd_snapshot)

add_executable(vision6d_slam_record apps/slam_record.cpp)
target_link_libraries(vision6d_slam_record PRIVATE vision6d_camera yaml-cpp nlohmann_json::nlohmann_json)
target_compile_options(vision6d_slam_record PRIVATE -Wall -Wextra -Wpedantic)
copy_openni_runtime(vision6d_slam_record)

target_compile_options(vision6d_environment_smoke PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_compile_options(vision6d_camera_probe PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_compile_options(vision6d_camera PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_compile_options(vision6d_rgbd_capture PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

target_compile_options(vision6d_rgbd_snapshot PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

add_executable(vision6d_geometry apps/geometry.cpp src/pose/registration.cpp)
target_include_directories(vision6d_geometry PRIVATE src/pose)
target_link_libraries(vision6d_geometry PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json ${OpenCV_LIBS})
target_compile_options(vision6d_geometry PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
    add_test(
        NAME vision6d_environment_smoke
        COMMAND vision6d_environment_smoke
    )
endif()


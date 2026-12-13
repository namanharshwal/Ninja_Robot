cmake_minimum_required(VERSION 3.20)
project(NinjaRobot VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -O3)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    add_compile_options(-march=armv8-a -mtune=cortex-a72)
endif()

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio objdetect dnn)
find_package(CURL REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(ALSA REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod>=2.0)
pkg_check_modules(MPG123 REQUIRED IMPORTED_TARGET libmpg123)

add_library(ninja_core STATIC
    src/config/Config.cpp
    src/hardware/PCA9685.cpp
    src/hardware/NeckController.cpp
    src/hardware/ArmGestureController.cpp
    src/hardware/UltrasonicHCSR04.cpp
    src/hardware/MotorDriverL298N.cpp
    src/hardware/AutonomousController.cpp
    src/hardware/BluetoothHC05.cpp
    src/vision/CameraManager.cpp
    src/vision/FaceEngine.cpp
    src/vision/GestureEngine.cpp
    src/audio/AudioCapture.cpp
    src/audio/EdgeTTSClient.cpp
    src/audio/AudioPlayer.cpp
    src/ai/TogetherClient.cpp
    src/ai/ConversationManager.cpp
    src/net/ControlServer.cpp
)

target_include_directories(ninja_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ninja_core PUBLIC
    Threads::Threads
    ${OpenCV_LIBS}
    CURL::libcurl
    OpenSSL::SSL
    OpenSSL::Crypto
    ALSA::ALSA
    nlohmann_json::nlohmann_json
    PkgConfig::GPIOD
    PkgConfig::MPG123
)

add_executable(ninja_robot
    src/main.cpp
    include/ninja_robot/ui/FaceWindow.hpp
    src/ui/FaceWindow.cpp
    include/ninja_robot/ui/ChestDashboard.hpp
    src/ui/ChestDashboard.cpp
)

target_link_libraries(ninja_robot PRIVATE
    ninja_core
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
)

add_executable(ninja_robot_calib
    src/tools/hardware_calib.cpp
)

target_link_libraries(ninja_robot_calib PRIVATE
    ninja_core
)

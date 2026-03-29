cmake_minimum_required(VERSION 3.10)
project(BallCatcher)

set(CMAKE_CXX_STANDARD 17)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCAMERA REQUIRED libcamera)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

include_directories(${CMAKE_SOURCE_DIR} ${LIBCAMERA_INCLUDE_DIRS})

# --- 小球程序 ---
add_executable(run_color 
    main_color.cpp 
    detector.cpp 
    # pid.cpp 删掉了，因为逻辑在 pid.h 里
)
target_link_libraries(run_color ${LIBCAMERA_LIBRARIES} ${OpenCV_LIBS} Threads::Threads)

# --- YOLO程序 ---
add_executable(run_yolo 
    main_yolo.cpp 
    yolo_detect.cpp 
    # pid.cpp 删掉了
)

target_link_libraries(run_yolo ${LIBCAMERA_LIBRARIES} ${OpenCV_LIBS} Threads::Threads)

# --- 抓拍程序 ---
add_executable(snap
    snap.cpp
)

target_link_libraries(snap 
    ${LIBCAMERA_LIBRARIES} 
    ${OpenCV_LIBS} 
    Threads::Threads
)
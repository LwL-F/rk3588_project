cmake_minimum_required(VERSION 3.16)

project(rk3588_ai_video_starter VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_executable(ai_video_pipeline
    src/main.cpp
)

target_include_directories(ai_video_pipeline PRIVATE include)
target_link_libraries(ai_video_pipeline PRIVATE Threads::Threads)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ai_video_pipeline PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wshadow
    )
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(v4l2_capture
        src/capture/v4l2_capture.cpp
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(v4l2_capture PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Wconversion
            -Wshadow
        )
    endif()
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(queue_test tests/queue_test.cpp)
    target_include_directories(queue_test PRIVATE include)
    target_link_libraries(queue_test PRIVATE Threads::Threads)
    add_test(NAME queue_test COMMAND queue_test)
endif()

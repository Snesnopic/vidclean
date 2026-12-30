cmake_minimum_required(VERSION 3.15...4.10)
project(vidclean VERSION 1.0.0 LANGUAGES CXX)

if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
                 Debug Release RelWithDebInfo MinSizeRel)
endif()

find_package(Threads REQUIRED)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(_vidclean_top_level ON)
else()
    set(_vidclean_top_level OFF)
endif()

option(VIDCLEAN_BUILD_CLI "Build the vidclean CLI executable" ${_vidclean_top_level})
option(VIDCLEAN_BUILD_TESTS "Build the vidclean unit tests" ${_vidclean_top_level})
option(VIDCLEAN_BUILD_FUZZER "Build the libFuzzer target" OFF)

add_library(vidclean_lib STATIC
    src/messages.cpp
    src/codec_clean.cpp
    src/isobmff.cpp
    src/annexb.cpp
    src/mpegts.cpp
    src/vidclean.cpp
)

target_include_directories(vidclean_lib
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(vidclean_lib PRIVATE Threads::Threads)

if(MSVC)
    target_compile_options(vidclean_lib PRIVATE /W4 /permissive-)
else()
    target_compile_options(vidclean_lib PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow)
endif()

if(VIDCLEAN_BUILD_CLI)
    add_executable(vidclean src/main.cpp)
    target_link_libraries(vidclean PRIVATE vidclean_lib)
    target_compile_definitions(vidclean PRIVATE VIDCLEAN_VERSION="${PROJECT_VERSION}")
    if(MSVC)
        target_compile_options(vidclean PRIVATE /W4 /permissive-)
    else()
        target_compile_options(vidclean PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow)
    endif()
    install(TARGETS vidclean DESTINATION bin)
endif()

if(VIDCLEAN_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(VIDCLEAN_BUILD_FUZZER)
    target_compile_options(vidclean_lib PRIVATE -fsanitize=fuzzer-no-link,address,undefined -fno-omit-frame-pointer)
    add_executable(fuzz_process tests/fuzz_process.cpp)
    target_link_libraries(fuzz_process PRIVATE vidclean_lib)
    target_compile_options(fuzz_process PRIVATE -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer)
    target_link_options(fuzz_process PRIVATE -fsanitize=fuzzer,address,undefined)
endif()

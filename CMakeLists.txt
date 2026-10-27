cmake_minimum_required(VERSION 3.15)
project(ams-math CXX)

if(POLICY CMP0167)
    cmake_policy(SET CMP0167 OLD)
endif()

file(GLOB_RECURSE SRCS "src/*.cpp")
add_library(ams_math STATIC ${SRCS})
target_compile_features(ams_math PUBLIC cxx_std_20)
find_package(Boost REQUIRED)
target_link_libraries(ams_math PUBLIC Boost::boost)
target_include_directories(ams_math PUBLIC include)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(AMS_MATH_BUILD_TESTS_DEFAULT ON)
else()
    set(AMS_MATH_BUILD_TESTS_DEFAULT OFF)
endif()

option(AMS_MATH_BUILD_TESTS "Build ams-math unit tests" ${AMS_MATH_BUILD_TESTS_DEFAULT})

if(AMS_MATH_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

cmake_minimum_required(VERSION 3.15)
project(ams-math CXX)
file(GLOB_RECURSE SRCS "src/*.cpp")
add_library(ams_math STATIC ${SRCS})
target_compile_features(ams_math PUBLIC cxx_std_20)
find_package(Boost REQUIRED)
target_link_libraries(ams_math PUBLIC Boost::boost)
target_include_directories(ams_math PUBLIC include)


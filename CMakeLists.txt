cmake_minimum_required(VERSION 3.24)

project(site_raycast VERSION 0.1.0 LANGUAGES CXX)

option(BVH_BUILD_TESTS "Build the lightweight test suite" ON)
option(BVH_ENABLE_VIEWER "Build the optional Polyscope debug viewer" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
set(FETCHCONTENT_BASE_DIR "${CMAKE_SOURCE_DIR}/out/deps" CACHE PATH
    "Shared dependency source/cache directory for all presets")

# All dependency revisions are pinned for reproducible Visual Studio and CLI builds.
FetchContent_Declare(
    cli11
    GIT_REPOSITORY https://github.com/CLIUtils/CLI11.git
    GIT_TAG 37bb6edc5317e99af72ef48405e65d9ca5218861
    GIT_SHALLOW FALSE
)

set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3147391d946bb4b6c68edd901f2add6ac1f31f8c
    GIT_SHALLOW FALSE
)

FetchContent_Declare(
    tinyply
    GIT_REPOSITORY https://github.com/ddiakopoulos/tinyply.git
    GIT_TAG c13f5b06220487bf79db564a42d6b6dc7a5e92bf
    GIT_SHALLOW FALSE
)

FetchContent_Declare(
    tinybvh
    GIT_REPOSITORY https://github.com/jbikker/tinybvh.git
    GIT_TAG 0e4584287823252cf83f0e9cd072848bec5f79c5
    GIT_SHALLOW FALSE
)

FetchContent_MakeAvailable(cli11)

# tinyply and TinyBVH both build demo executables unconditionally. Populate their
# sources without adding their top-level CMake projects so the default build stays lean.
function(populate_sources_only dependency)
    FetchContent_GetProperties(${dependency})
    if(NOT ${dependency}_POPULATED)
        cmake_policy(PUSH)
        if(POLICY CMP0169)
            cmake_policy(SET CMP0169 OLD)
        endif()
        FetchContent_Populate(${dependency})
        cmake_policy(POP)
    endif()
endfunction()

populate_sources_only(eigen)
populate_sources_only(tinyply)
populate_sources_only(tinybvh)
FetchContent_GetProperties(eigen)
FetchContent_GetProperties(tinyply)
FetchContent_GetProperties(tinybvh)

add_library(eigen_headers INTERFACE)
add_library(Eigen3::Eigen ALIAS eigen_headers)
target_include_directories(eigen_headers SYSTEM INTERFACE ${eigen_SOURCE_DIR})

add_library(tinyply_local STATIC ${tinyply_SOURCE_DIR}/source/tinyply.cpp)
target_include_directories(tinyply_local PUBLIC ${tinyply_SOURCE_DIR}/source)

if(BVH_ENABLE_VIEWER)
    FetchContent_Declare(
        polyscope
        GIT_REPOSITORY https://github.com/nmwsharp/polyscope.git
        GIT_TAG v2.6.1
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(polyscope)
endif()

add_library(raycast_core
    src/MeshLoader.cpp
    src/Raycaster.cpp
)
add_library(site_raycast::core ALIAS raycast_core)

target_include_directories(raycast_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${tinybvh_SOURCE_DIR}
)

target_link_libraries(raycast_core
    PUBLIC Eigen3::Eigen
    PRIVATE tinyply_local
)

if(MSVC)
    target_compile_options(raycast_core PRIVATE /W4 /permissive- /Zc:__cplusplus)
else()
    target_compile_options(raycast_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(site-raycast src/main.cpp)
target_link_libraries(site-raycast PRIVATE site_raycast::core CLI11::CLI11)

set(_site_raycast_debug_arguments
    "--mesh \"${CMAKE_CURRENT_SOURCE_DIR}/tests/data/triangle.ply\" --origin 0 0 -2 --direction 0 0 1 --pause")
if(BVH_ENABLE_VIEWER)
    string(APPEND _site_raycast_debug_arguments " --visualize")
endif()
set_target_properties(site-raycast PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    VS_DEBUGGER_COMMAND_ARGUMENTS "${_site_raycast_debug_arguments}"
)
set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT site-raycast)

if(BVH_ENABLE_VIEWER)
    target_sources(site-raycast PRIVATE src/Viewer.cpp)
    target_link_libraries(site-raycast PRIVATE polyscope)
    target_compile_definitions(site-raycast PRIVATE BVH_ENABLE_VIEWER=1)
endif()

if(BVH_BUILD_TESTS)
    enable_testing()
    add_executable(raycast_tests tests/RaycasterTests.cpp)
    target_link_libraries(raycast_tests PRIVATE site_raycast::core)
    add_test(NAME raycast_tests COMMAND raycast_tests)
    add_test(
        NAME cli_triangle_hit
        COMMAND site-raycast
            --mesh ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/triangle.ply
            --origin 0 0 -2
            --direction 0 0 1
    )
    set_tests_properties(cli_triangle_hit PROPERTIES
        PASS_REGULAR_EXPRESSION "\"hit\":true.*\"distance\":2"
    )
endif()

install(TARGETS site-raycast RUNTIME DESTINATION bin)

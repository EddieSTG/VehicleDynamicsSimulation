cmake_minimum_required(VERSION 3.16)
project(VdsChassis LANGUAGES C CXX)

option(VDS_BUILD_GUI "Build the game-style window (GLFW, OpenGL, ImGui)" ON)
option(VDS_BUILD_TESTS "Build the headless tests" ON)

# Headless physics and driving logic: no window system.
add_library(vds_core STATIC
    src/vehicle/Math.cpp
    src/vehicle/Parameters.cpp
    src/vehicle/Road.cpp
    src/vehicle/Tyre.cpp
    src/vehicle/VehicleModel.cpp
    src/driving/DriverControls.cpp
    src/game/Game.cpp
)
target_include_directories(vds_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
set_target_properties(vds_core PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
if(MSVC)
    target_compile_options(vds_core PRIVATE /W4)
else()
    target_compile_options(vds_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(VDS_BUILD_GUI)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4 GIT_SHALLOW TRUE)
    FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG v1.91.9 GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(glfw imgui)

    find_package(OpenGL REQUIRED)

    add_library(glad STATIC lib/glad/src/glad.c)
    target_include_directories(glad PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/lib/glad/include)

    add_library(imgui_lib STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui_lib PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(imgui_lib PUBLIC glfw OpenGL::GL)
    set_target_properties(imgui_lib PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)

    add_executable(vds_chassis src/main.cpp src/ui/Scene3D.cpp src/ui/Hud.cpp src/ui/PauseMenu.cpp)
    target_link_libraries(vds_chassis PRIVATE vds_core imgui_lib glad glfw OpenGL::GL)
    set_target_properties(vds_chassis PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
endif()

# MX-5 reference comparison: runs the manoeuvres and compares them with published figures.
add_library(vds_mx5_benchmark STATIC benchmark/Mx5Benchmark.cpp)
target_include_directories(vds_mx5_benchmark PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/benchmark)
target_link_libraries(vds_mx5_benchmark PUBLIC vds_core)
set_target_properties(vds_mx5_benchmark PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
add_executable(mx5_benchmark benchmark/main.cpp)
target_link_libraries(mx5_benchmark PRIVATE vds_mx5_benchmark)
set_target_properties(mx5_benchmark PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)

if(VDS_BUILD_TESTS)
    enable_testing()
    add_library(vds_test_support INTERFACE)
    target_include_directories(vds_test_support INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/tests)

    foreach(test_name IN ITEMS test_vehicle test_driving test_road test_powertrain)
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE vds_core vds_test_support vds_mx5_benchmark)
        set_target_properties(${test_name} PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
endif()

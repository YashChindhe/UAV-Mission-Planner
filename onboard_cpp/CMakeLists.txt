cmake_minimum_required(VERSION 3.16)
project(uav_onboard LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

add_library(uav_core STATIC
    src/safety_verifier.cpp
    src/state_machine.cpp
    src/pathfinder.cpp
    src/orchestrator.cpp
    src/slm_client.cpp
)
target_include_directories(uav_core PUBLIC include)

find_package(Threads REQUIRED)
add_executable(uav_onboard src/main.cpp)
target_link_libraries(uav_onboard PRIVATE uav_core Threads::Threads)

enable_testing()
add_executable(test_onboard tests/test_onboard.cpp)
target_link_libraries(test_onboard PRIVATE uav_core)
add_test(NAME OnboardCoreTests COMMAND test_onboard)

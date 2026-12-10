cmake_minimum_required(VERSION 3.16)
project(warehouse_fleet VERSION 1.1.4 LANGUAGES CXX)

option(ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ENABLE_THREAD_SANITIZER "Enable ThreadSanitizer" OFF)
option(BUILD_TESTING "Build automated tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(gazebo QUIET)

add_library(fleet_core
    src/common/async_logger.cpp
    src/common/thread_pool.cpp
    src/core/grid_map.cpp
    src/planning/astar_planner.cpp
    src/planning/best_first_planner.cpp
    src/planning/dijkstra_planner.cpp
    src/planning/path_planner_factory.cpp
    src/robot/behavior_controller.cpp
    src/robot/robot_manager.cpp
    src/runtime/config_loader.cpp
    src/runtime/dashboard_server.cpp
    src/runtime/fleet_scheduler.cpp
    src/runtime/gazebo_state_writer.cpp
    src/runtime/gazebo_trace_writer.cpp
    src/task/task_allocator.cpp
    src/task/task_manager.cpp
    src/traffic/traffic_manager.cpp
    src/visualization/warehouse_renderer.cpp
)

target_include_directories(fleet_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fleet_core PUBLIC Threads::Threads)
target_compile_options(fleet_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

if(gazebo_FOUND)
    add_library(warehouse_state_bridge SHARED src/runtime/gazebo_state_bridge.cpp)
    target_include_directories(warehouse_state_bridge PRIVATE ${GAZEBO_INCLUDE_DIRS})
    target_link_libraries(warehouse_state_bridge PRIVATE ${GAZEBO_LIBRARIES})
    target_compile_features(warehouse_state_bridge PRIVATE cxx_std_17)
    target_compile_options(warehouse_state_bridge PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    set_target_properties(warehouse_state_bridge PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/gazebo)

    add_library(warehouse_replay_bridge SHARED src/runtime/gazebo_replay_bridge.cpp)
    target_include_directories(warehouse_replay_bridge PRIVATE ${GAZEBO_INCLUDE_DIRS})
    target_link_libraries(warehouse_replay_bridge PRIVATE ${GAZEBO_LIBRARIES})
    target_compile_features(warehouse_replay_bridge PRIVATE cxx_std_17)
    target_compile_options(warehouse_replay_bridge PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    set_target_properties(warehouse_replay_bridge PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/gazebo)
endif()

if(ENABLE_SANITIZERS AND ENABLE_THREAD_SANITIZER)
    message(FATAL_ERROR "AddressSanitizer and ThreadSanitizer cannot be enabled together")
endif()

if(ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(fleet_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(fleet_core PUBLIC -fsanitize=address,undefined)
endif()

if(ENABLE_THREAD_SANITIZER AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(fleet_core PUBLIC -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(fleet_core PUBLIC -fsanitize=thread)
endif()

add_executable(warehouse_fleet app/main.cpp)
target_link_libraries(warehouse_fleet PRIVATE fleet_core)
target_compile_definitions(warehouse_fleet PRIVATE WAREHOUSE_UI_FILE="${CMAKE_CURRENT_SOURCE_DIR}/ui/index.html")
target_compile_options(warehouse_fleet PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

if(BUILD_TESTING)
    enable_testing()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_executable(fleet_tests tests/test_core_gtest.cpp)
        target_link_libraries(fleet_tests PRIVATE fleet_core GTest::gtest_main)
        target_compile_definitions(fleet_tests PRIVATE WAREHOUSE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        target_compile_options(fleet_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
        include(GoogleTest)
        gtest_discover_tests(fleet_tests)
    else()
        add_executable(fleet_tests tests/test_core.cpp)
        target_link_libraries(fleet_tests PRIVATE fleet_core)
        target_compile_definitions(fleet_tests PRIVATE WAREHOUSE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
        target_compile_options(fleet_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
        add_test(NAME fleet_core_tests COMMAND fleet_tests)
    endif()
    add_test(NAME warehouse_fleet_runtime COMMAND warehouse_fleet config/fleet.conf --headless)
    set_tests_properties(warehouse_fleet_runtime PROPERTIES
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        TIMEOUT 20
    )
endif()

install(TARGETS warehouse_fleet RUNTIME DESTINATION bin)
install(DIRECTORY config maps ui DESTINATION share/warehouse_fleet)

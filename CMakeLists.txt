cmake_minimum_required(VERSION 3.16)
project(HaldexController VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# Static library — core + logging, shared by the app and the tests
add_library(haldex_core STATIC
    src/core/haldexController.cpp
    src/core/calibration.cpp
    src/logging/telemetry.cpp
    src/logging/diagnostics.cpp
)
target_include_directories(haldex_core PUBLIC src)
target_compile_options(haldex_core PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W3>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall>
    $<$<NOT:$<CONFIG:Debug>>:$<IF:$<CXX_COMPILER_ID:MSVC>,/O2,-O2>>
)

# Simulation layer — actuator (pump) plant model + sim rig. Depends on the controller; the
# controller never depends on this. Used by the app and the tests, not the deployed library.
add_library(haldex_sim STATIC
    src/sim/haldexActuatorModel.cpp
    src/sim/haldexSimRig.cpp
)
target_link_libraries(haldex_sim PUBLIC haldex_core)
target_compile_options(haldex_sim PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W3>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall>
    $<$<NOT:$<CONFIG:Debug>>:$<IF:$<CXX_COMPILER_ID:MSVC>,/O2,-O2>>
)

# Main executable
add_executable(haldex src/main.cpp)
target_link_libraries(haldex PRIVATE haldex_sim)

# Tests — require git for FetchContent of GTest
find_program(GIT_EXECUTABLE git)
if(GIT_EXECUTABLE)
    enable_testing()
    add_subdirectory(tests)
else()
    message(WARNING "git not found — test target (haldex_tests) is disabled. Install Git to enable tests.")
endif()

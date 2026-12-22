cmake_minimum_required(VERSION 3.18)

# Force usage of GCC 16.1.0 if available in the standard location, unless the
# caller explicitly supplied a compiler wrapper such as AFL++.
if (EXISTS "/usr/local/gcc-16.1.0/bin/g++" AND NOT CMAKE_CXX_COMPILER)
  set(CMAKE_CXX_COMPILER "/usr/local/gcc-16.1.0/bin/g++")
  set(CMAKE_C_COMPILER "/usr/local/gcc-16.1.0/bin/gcc")
endif()

project(MotorQuickBuild LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to RelWithDebInfo if no build type is specified, to ensure 
# optimizations are enabled for -fhardened/_FORTIFY_SOURCE.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Choose the type of build." FORCE)
endif()

# Options: build the quick test by default; app is opt-in and *hard* requires libs.
option(BUILD_TESTS "Build unit tests" ON)
option(
  BUILD_REFLECTION_ARTIFACTS
  "Build reflection-generated docs and Python bindings as part of the default host build"
  ${BUILD_TESTS}
)
option(BUILD_AFL_TARGETS "Build AFL++ fuzz harnesses" OFF)

find_package(Threads REQUIRED)
include(cmake/balancer_common.cmake)

add_library(project_warnings INTERFACE)
target_compile_options(project_warnings INTERFACE
  -Wall
  -Wextra
  -Wshadow
  #-Werror
  -Wnon-virtual-dtor
  -Wold-style-cast
  -Wcast-align
  -Wunused
  -Woverloaded-virtual
  -Wpedantic
  -Wconversion
  -Wnull-dereference
  -Wdouble-promotion
  -Wformat=2
  -Wextra-semi
  -Wredundant-tags
  -Wsuggest-override
  -Wduplicated-cond
  -Wduplicated-branches
  -Wlogical-op
  #-Wunused-but-set-variable=3
  -Wuseless-cast
  #-fhardened
  $<$<CONFIG:Debug>:-Og>
)
target_link_options(project_warnings INTERFACE
  -Wl,-z,relro,-z,now
  -L/usr/local/gcc-16.1.0/lib64
  -Wl,-rpath,/usr/local/gcc-16.1.0/lib64
)

add_library(project_pi_optimization INTERFACE)
target_compile_options(project_pi_optimization INTERFACE
  $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang>:-O2>
)

function(enable_project_warnings target_name)
  target_link_libraries(${target_name} PUBLIC project_warnings)
endfunction()

function(enable_pi_optimization target_name)
  target_link_libraries(${target_name} PUBLIC project_pi_optimization)
endfunction()

add_ipc_hub_target()

# ── C++26 Reflection (host-side only) ─────────────────────────────────────────
if (BUILD_REFLECTION_ARTIFACTS AND NOT CMAKE_CROSSCOMPILING)
  include(cmake/reflection.cmake)
elseif (BUILD_REFLECTION_ARTIFACTS AND CMAKE_CROSSCOMPILING)
  message(STATUS "Skipping reflection artifacts for cross-compiling build")
endif()

# ---------- SDL2 finder (module first, then pkg-config) ----------
set(HAVE_SDL2 FALSE)
set(SDL2_INCS "")
set(SDL2_LIBS "")
find_package(SDL2 QUIET)
if (SDL2_FOUND)
  set(HAVE_SDL2 TRUE)
  if (TARGET SDL2::SDL2)
    set(SDL2_LIBS SDL2::SDL2)
  else()
    # Some FindSDL2.cmake modules only set variables
    set(SDL2_INCS ${SDL2_INCLUDE_DIRS})
    set(SDL2_LIBS ${SDL2_LIBRARIES})
  endif()
else()
  find_package(PkgConfig QUIET)
  if (PkgConfig_FOUND)
    pkg_check_modules(SDL2 QUIET sdl2)
    if (SDL2_FOUND OR SDL2_LIBRARIES)
      set(HAVE_SDL2 TRUE)
      set(SDL2_INCS ${SDL2_INCLUDE_DIRS})
      set(SDL2_LIBS ${SDL2_LIBRARIES})
    endif()
  endif()
endif()
# ================================================================
#                       Tests (default ON)
# ================================================================
if (BUILD_TESTS)
  include(CTest)
  include(GoogleTest)

  enable_testing()
  # GoogleTest via FetchContent
  include(FetchContent)

  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW TRUE
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  message(STATUS "Building tests")
  add_px4_ratecontrol_target()
  add_balancer_common_target(
    USE_PIGPIO_STUB
    SDL_LIBS "${SDL2_LIBS}"
  )

  set(TEST_DIR ${CMAKE_SOURCE_DIR}/tests)
  add_library(balancer_sim_support STATIC
    ${TEST_DIR}/simulator/plant/balancer_simulator.cpp
    ${TEST_DIR}/simulator/plant/stepper_electrical_step.cpp
    ${TEST_DIR}/simulator/plant/stepper_phase_actuator.cpp
    ${TEST_DIR}/simulator/runtime/simulator_scheduler.cpp
    ${TEST_DIR}/simulator/runtime/simulator_engine.cpp
    ${TEST_DIR}/simulator/runtime/simulator_timeline.cpp
    ${TEST_DIR}/simulator/evaluation/simulator_runner.cpp
    ${TEST_DIR}/simulator/evaluation/simulator_scenarios.cpp
    ${TEST_DIR}/simulator/evaluation/tuner_support.cpp
    ${TEST_DIR}/simulator/evaluation/tuner_ranking.cpp
  )
  target_link_libraries(balancer_sim_support PRIVATE balancer_common)
  target_include_directories(balancer_sim_support PUBLIC
    ${TEST_DIR}
  )
  enable_project_warnings(balancer_sim_support)

  # 2) motor_controller_test (existing)
  add_executable(balancer_tests
    ${TEST_DIR}/unit/motor_runner_test.cpp
    ${TEST_DIR}/unit/control_loop_test.cpp
    ${TEST_DIR}/unit/time_service_test.cpp
    ${TEST_DIR}/unit/udp_bridge_test.cpp
    ${TEST_DIR}/unit/runtime_correctness_test.cpp
    ${TEST_DIR}/unit/latency_test.cpp
    ${TEST_DIR}/simulator/tests/simulator_runner_test.cpp
    ${TEST_DIR}/simulator/tests/simulator_scheduler_test.cpp
    ${TEST_DIR}/simulator/tests/stepper_phase_actuator_test.cpp
    ${TEST_DIR}/simulator/tests/simulator_tx_queue_test.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp
  )

  target_compile_definitions(balancer_tests PRIVATE
    BALANCER_REPO_ROOT="${CMAKE_SOURCE_DIR}"
  )
  target_link_libraries(balancer_tests PRIVATE
    balancer_common
    balancer_sim_support
    GTest::gmock_main
  )
  ## add_test(NAME motor_controller_test COMMAND motor_controller_test)

  gtest_discover_tests(balancer_tests
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    DISCOVERY_TIMEOUT 60
  )

  # 4) balancer_simulator (standalone sim)
  add_executable(balancer_simulator
    ${TEST_DIR}/simulator/simulator_main.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp
  )
  target_compile_definitions(balancer_simulator PRIVATE
    BALANCER_REPO_ROOT="${CMAKE_SOURCE_DIR}"
  )
  target_link_libraries(balancer_simulator PRIVATE balancer_common balancer_sim_support)

  add_executable(balancer_benchmark
    ${TEST_DIR}/simulator/simulator_benchmark_main.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp
  )
  target_link_libraries(balancer_benchmark PRIVATE balancer_common balancer_sim_support)
  add_dependencies(balancer_simulator balancer_benchmark)

  add_executable(balancer_plant_audit
    ${TEST_DIR}/simulator/plant_audit_main.cpp
  )
  target_link_libraries(balancer_plant_audit PRIVATE balancer_common balancer_sim_support)

  add_executable(balancer_outer_loop_ab
    ${TEST_DIR}/simulator/simulator_outer_loop_ab_main.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp
  )
  target_link_libraries(balancer_outer_loop_ab PRIVATE
    balancer_common balancer_sim_support
  )

  add_executable(balancer_simulator_tuner
    ${TEST_DIR}/simulator/simulator_tuner_main.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp
  )
  target_link_libraries(balancer_simulator_tuner PRIVATE balancer_common balancer_sim_support)
  # Building the standalone simulator is the normal host simulation workflow.
  # Keep the companion tuner current for that workflow as well.
  add_dependencies(balancer_simulator balancer_simulator_tuner)

  # 5) sil_app (Hardware-in-the-loop simulation/testing)
  add_executable(sil_app
    ${TEST_DIR}/sil_app.cpp
    ${TEST_DIR}/stubs/pigpiod_stub.cpp # Stub pigpiod for SIL
  )
  target_link_libraries(sil_app PRIVATE balancer_common)
  target_include_directories(sil_app PRIVATE ${CMAKE_SOURCE_DIR}/src)

  if (BUILD_AFL_TARGETS)
    add_executable(balancer_fuzz_udp_sequence EXCLUDE_FROM_ALL
      ${CMAKE_SOURCE_DIR}/tests/fuzz/udp_sequence_fuzz.cpp
    )
    target_compile_definitions(balancer_fuzz_udp_sequence PRIVATE
      BALANCER_REPO_ROOT="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(balancer_fuzz_udp_sequence PRIVATE balancer_common)
    enable_project_warnings(balancer_fuzz_udp_sequence)

    add_executable(balancer_fuzz_simulator_scenario EXCLUDE_FROM_ALL
      ${CMAKE_SOURCE_DIR}/tests/fuzz/simulator_scenario_fuzz.cpp
      ${TEST_DIR}/stubs/pigpiod_stub.cpp
    )
    target_compile_definitions(balancer_fuzz_simulator_scenario PRIVATE
      BALANCER_REPO_ROOT="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(balancer_fuzz_simulator_scenario PRIVATE
      balancer_common
      balancer_sim_support
    )
    enable_project_warnings(balancer_fuzz_simulator_scenario)

    add_executable(balancer_fuzz_simulator_stability EXCLUDE_FROM_ALL
      ${CMAKE_SOURCE_DIR}/tests/fuzz/simulator_stability_fuzz.cpp
      ${TEST_DIR}/stubs/pigpiod_stub.cpp
    )
    target_compile_definitions(balancer_fuzz_simulator_stability PRIVATE
      BALANCER_REPO_ROOT="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(balancer_fuzz_simulator_stability PRIVATE
      balancer_common
      balancer_sim_support
    )
    enable_project_warnings(balancer_fuzz_simulator_stability)

    add_custom_target(balancer_fuzz_targets
      DEPENDS
        balancer_fuzz_udp_sequence
        balancer_fuzz_simulator_scenario
        balancer_fuzz_simulator_stability
    )
  endif()
# ================================================================
#                       App (opt-in, hard checks)
# ================================================================
else()
  set(CMAKE_CXX_COMPILER_LAUNCHER ccache)           # ccache

  if (NOT HAVE_SDL2)
    message(FATAL_ERROR "SDL2 not found. Install libsdl2-dev.")
  endif()

  # Require libpigpiod_if2 for the app
  find_library(PIGPIOD_LIB pigpiod_if2 HINTS /usr/lib/aarch64-linux-gnu)
  if (NOT PIGPIOD_LIB)
    message(FATAL_ERROR "libpigpiod_if2 not found. Install pigpio (daemon client).")
  endif()

  add_px4_ratecontrol_target()
  add_balancer_common_target(
    PI_OPTIMIZED
    SDL_LIBS "${SDL2_LIBS}"
    PIGPIOD_LIB "${PIGPIOD_LIB}"
  )

endif()

# ============================================================
# Production executable for Raspberry Pi (when not building tests)
# ============================================================
if(NOT BUILD_TESTS)
  message(STATUS "Building production executable for Raspberry Pi")
  
  # Main balancer executable
  add_executable(balancer_pi
    ${CMAKE_SOURCE_DIR}/src/services/main/main.cpp
  )
  
  target_link_libraries(balancer_pi PRIVATE
    balancer_common
    pigpiod_if2
    ${SDL2_LIBS}
    Threads::Threads
  )
  enable_project_warnings(balancer_pi)
  enable_pi_optimization(balancer_pi)
  
  target_include_directories(balancer_pi PRIVATE
    ${SDL2_INCS}
  )
  
  # Install to system (optional)
  install(TARGETS balancer_pi DESTINATION bin)

endif()

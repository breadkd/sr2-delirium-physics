cmake_minimum_required(VERSION 3.20)
project(SR2Delirium LANGUAGES CXX)
if(NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "Configure the Windows x86 MSVC toolchain with -A Win32.")
endif()
add_subdirectory(engine)
add_subdirectory(host)
add_library(sr2_ragdolls STATIC
    mod/armed_native.cpp
    mod/armed_response.cpp
    mod/bump_native.cpp
    mod/carjack_native.cpp
    mod/door_grip.cpp
    mod/driver.cpp
    mod/entry.cpp
    mod/hit_events.cpp
    mod/impact_context.cpp
    mod/native_ragdoll.cpp
    mod/recovery_blend.cpp
    mod/standing_handoff.cpp
    mod/vehicle_contacts.cpp
    pose/recovery_pose.cpp
    pose/rig.cpp
    pose/standing_pose.cpp
    pose/supported_stance.cpp
    pose/render_pose.cpp)
target_compile_features(sr2_ragdolls PRIVATE cxx_std_20)
target_compile_definitions(sr2_ragdolls PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _CRT_SECURE_NO_WARNINGS)
target_compile_options(sr2_ragdolls PRIVATE /W4 /permissive- /arch:SSE2)
target_include_directories(sr2_ragdolls PRIVATE host pose)
target_link_libraries(sr2_ragdolls PRIVATE sr2_delirium_engine sr2_world_collision)
sr2_add_asi(SR2Delirium sr2_ragdolls)
add_dependencies(SR2Delirium sr2_verify_build)

add_executable(verify_recovery EXCLUDE_FROM_ALL pose/verify_recovery.cpp pose/recovery_pose.cpp pose/standing_pose.cpp)
target_compile_features(verify_recovery PRIVATE cxx_std_20)

add_executable(verify_armed_spread EXCLUDE_FROM_ALL mod/verify_armed_spread.cpp)
target_compile_features(verify_armed_spread PRIVATE cxx_std_20)
target_include_directories(verify_armed_spread PRIVATE pose)

add_executable(verify_armed_cadence EXCLUDE_FROM_ALL mod/verify_armed_cadence.cpp)
target_compile_features(verify_armed_cadence PRIVATE cxx_std_20)

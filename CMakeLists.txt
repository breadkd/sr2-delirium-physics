cmake_minimum_required(VERSION 3.20)
project(SR2Delirium LANGUAGES CXX)
if(NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "Configure the Windows x86 MSVC toolchain with -A Win32.")
endif()
add_subdirectory(engine)
add_subdirectory(host)
add_library(sr2_ragdolls STATIC
    mod/driver.cpp
    mod/entry.cpp
    mod/hit_events.cpp
    mod/impact_context.cpp
    mod/native_ragdoll.cpp
    mod/vehicle_contacts.cpp
    pose/rig.cpp
    pose/render_pose.cpp)
target_compile_features(sr2_ragdolls PRIVATE cxx_std_20)
target_compile_definitions(sr2_ragdolls PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _CRT_SECURE_NO_WARNINGS)
target_compile_options(sr2_ragdolls PRIVATE /W4 /permissive- /arch:SSE2)
target_include_directories(sr2_ragdolls PRIVATE host pose)
target_link_libraries(sr2_ragdolls PRIVATE sr2_delirium_engine sr2_world_collision)
sr2_add_asi(SR2Delirium sr2_ragdolls)

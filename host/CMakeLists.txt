cmake_minimum_required(VERSION 3.20)
project(SR2DeliriumHost LANGUAGES CXX)

if(NOT WIN32 OR NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "Saints Row 2 requires a 32-bit Windows build. For Visual Studio use -A Win32.")
endif()

add_library(sr2_game_build STATIC game_build.cpp)
target_compile_features(sr2_game_build PUBLIC cxx_std_17)
target_link_libraries(sr2_game_build PRIVATE crypt32)

add_library(sr2_asi_host OBJECT asi.cpp)
target_compile_features(sr2_asi_host PUBLIC cxx_std_17)
target_include_directories(sr2_asi_host PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(sr2_asi_host PUBLIC sr2_game_build)

if(TARGET DeliriumSDK)
    add_library(sr2_world_collision STATIC world_collision.cpp)
    target_compile_features(sr2_world_collision PUBLIC cxx_std_20)
    target_include_directories(sr2_world_collision PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(sr2_world_collision PUBLIC DeliriumSDK)

    add_executable(sr2_verify_terrain EXCLUDE_FROM_ALL verify_terrain.cpp)
    target_compile_features(sr2_verify_terrain PRIVATE cxx_std_20)
    target_link_libraries(sr2_verify_terrain PRIVATE DeliriumSDK)
    add_custom_command(TARGET sr2_verify_terrain POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:DeliriumSDK>" "$<TARGET_FILE_DIR:sr2_verify_terrain>"
        VERBATIM)
endif()

# The adapter supplies sr2::start_ragdolls. An ASI is only produced when it is linked.
function(sr2_add_asi target ragdoll_adapter)
    if(NOT TARGET ${ragdoll_adapter})
        message(FATAL_ERROR "The ragdoll adapter target ${ragdoll_adapter} must exist before sr2_add_asi is called.")
    endif()
    add_library(${target} MODULE "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/exports.def")
    target_link_libraries(${target} PRIVATE sr2_asi_host ${ragdoll_adapter})
    set_target_properties(${target} PROPERTIES
        LINKER_LANGUAGE CXX
        PREFIX ""
        OUTPUT_NAME "SR2Delirium"
        SUFFIX ".asi"
    )
endfunction()

# Setup needs this check before it can install the x86 VC++ runtime.
add_executable(sr2_verify_build verify_build.cpp game_build.cpp)
target_compile_features(sr2_verify_build PRIVATE cxx_std_17)
target_link_libraries(sr2_verify_build PRIVATE crypt32)
set_target_properties(sr2_verify_build PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
set_property(TARGET sr2_verify_build PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

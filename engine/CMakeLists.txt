cmake_minimum_required(VERSION 3.20)
project(SR2DeliriumEngine LANGUAGES CXX)

if(NOT WIN32 OR NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
    message(FATAL_ERROR "The Saints Row 2 engine adapter needs Win32. For Visual Studio use -A Win32.")
endif()

set(DELIRIUM_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../build/delirium-sdk" CACHE PATH "Output of engine/build-sdk.ps1")
if(NOT EXISTS "${DELIRIUM_SDK_DIR}/lib/delirium_physics.dll.lib" OR
   NOT EXISTS "${DELIRIUM_SDK_DIR}/bin/delirium_physics.dll" OR
   NOT EXISTS "${DELIRIUM_SDK_DIR}/include/delirium_physics.h")
    message(FATAL_ERROR "Build the Win32 SDK using engine/build-sdk.ps1 or set DELIRIUM_SDK_DIR.")
endif()
add_library(DeliriumSDK SHARED IMPORTED GLOBAL)
set_target_properties(DeliriumSDK PROPERTIES
    IMPORTED_IMPLIB "${DELIRIUM_SDK_DIR}/lib/delirium_physics.dll.lib"
    IMPORTED_LOCATION "${DELIRIUM_SDK_DIR}/bin/delirium_physics.dll"
    INTERFACE_INCLUDE_DIRECTORIES "${DELIRIUM_SDK_DIR}/include")

add_library(sr2_delirium_engine STATIC delirium_world.cpp rise_control.cpp)
target_compile_features(sr2_delirium_engine PUBLIC cxx_std_20)
target_include_directories(sr2_delirium_engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(sr2_delirium_engine PUBLIC DeliriumSDK)

add_executable(verify_delirium verify_engine.cpp verify_rest.cpp verify_fall.cpp verify_vehicle.cpp verify_wound.cpp verify_recoil.cpp verify_door.cpp verify_rise.cpp ../pose/rig.cpp ../pose/vehicle_exit.cpp ../pose/ground_rise.cpp ../pose/supported_stance.cpp)
target_include_directories(verify_delirium PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../pose")
target_link_libraries(verify_delirium PRIVATE sr2_delirium_engine)
add_custom_command(TARGET verify_delirium POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:DeliriumSDK>" "$<TARGET_FILE_DIR:verify_delirium>"
    VERBATIM)

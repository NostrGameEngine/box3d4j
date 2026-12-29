cmake_minimum_required(VERSION 3.22)
project(box3d4j_native_benchmark LANGUAGES C CXX)

option(BOX3D4J_NATIVE_DISABLE_SIMD "Build the native scalar baseline" OFF)
option(BOX3D4J_NATIVE_DISABLE_AUTOVECTORIZE
    "Disable compiler loop/SLP vectorization for the strict scalar baseline" OFF)
set(BOX3D_DISABLE_SIMD ${BOX3D4J_NATIVE_DISABLE_SIMD} CACHE BOOL "" FORCE)
set(BOX3D_VALIDATE OFF CACHE BOOL "" FORCE)
set(BOX3D_SANITIZE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

# BOX3D_DISABLE_SIMD selects Box3D's scalar four-lane implementation, but an optimizing compiler
# can still turn that code back into NEON/SSE through loop and SLP vectorization. Keep a separate
# strict baseline so the benchmark can distinguish explicit Box3D SIMD, compiler auto-vectorization,
# and genuinely scalar execution.
if(BOX3D4J_NATIVE_DISABLE_AUTOVECTORIZE)
    if(CMAKE_C_COMPILER_ID MATCHES "Clang")
        add_compile_options(-fno-vectorize -fno-slp-vectorize)
    elseif(CMAKE_C_COMPILER_ID STREQUAL "GNU")
        add_compile_options(-fno-tree-vectorize -fno-tree-slp-vectorize)
    else()
        message(FATAL_ERROR
            "Strict scalar benchmark flags are not defined for ${CMAKE_C_COMPILER_ID}")
    endif()
endif()

add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../../vendor/box3d box3d-upstream)

add_executable(box3d4j_native_benchmark native_solver_benchmark.c)
set_target_properties(box3d4j_native_benchmark PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED YES)
target_include_directories(box3d4j_native_benchmark PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/../../../vendor/box3d/src)
target_link_libraries(box3d4j_native_benchmark PRIVATE box3d)
if(BOX3D4J_NATIVE_DISABLE_SIMD)
    target_compile_definitions(box3d4j_native_benchmark PRIVATE BOX3D_DISABLE_SIMD)
endif()
if(BOX3D4J_NATIVE_DISABLE_AUTOVECTORIZE)
    target_compile_definitions(box3d4j_native_benchmark PRIVATE
        BOX3D4J_NATIVE_DISABLE_AUTOVECTORIZE)
endif()

cmake_minimum_required(VERSION 3.16)
project(gravity_from_firmware C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Two firmware gravity models exist side by side:
#
#   v2 (default)  gravity/model/
#                 Craig DH + lumped motor mass, all parameters in
#                 robot_parameters.h, no URDF, no identified correction.
#                 These sources live in this repository; nothing outside
#                 gravity/ is needed to build them.
#
#   v1            ../../3-20-new-controller-arm/User/gravity
#                 URDF-derived DH/link masses plus the J2/J3 identified fix.
#
# Both export GravityComp_Calculate(encoder[6], torque[6]).
set(GRAVITY_V2_DIR "${CMAKE_CURRENT_SOURCE_DIR}/model"
    CACHE PATH "v2 gravity sources (in-repo copy)")
set(GRAVITY_V1_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../3-20-new-controller-arm/User/gravity"
    CACHE PATH "v1 gravity sources (CtrBoard repository)")

# Platform flags: MSVC rejects -fPIC/-Wall, GCC rejects /O2.
if(MSVC)
    set(GRAVITY_OPTS /O2 /W3)
else()
    set(GRAVITY_OPTS -O2 -fPIC -Wall -Wextra)
endif()

function(add_gravity_lib target source_dir)
    add_library(${target} SHARED
        "${source_dir}/gravity_comp.c"
        "${source_dir}/gravity_math.c")
    target_include_directories(${target} PRIVATE "${source_dir}")
    target_compile_options(${target} PRIVATE ${GRAVITY_OPTS})
    # MSVC has no separate libm: the math functions live in the CRT. Only
    # GCC/Clang need an explicit -lm, otherwise MSVC fails with LNK1181 m.lib.
    if(NOT MSVC)
        target_link_libraries(${target} PRIVATE m)
    endif()

    # Windows DLLs have no exported symbols unless told otherwise. The firmware
    # sources are used verbatim, so export everything instead of adding
    # __declspec(dllexport) to them.
    if(WIN32)
        set_target_properties(${target} PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
    endif()

    # Keep the artefacts next to each other for every generator, including the
    # multi-config ones (Visual Studio puts them in per-config subdirectories).
    set_target_properties(${target} PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
    foreach(cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
        set_target_properties(${target} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_${cfg} "${CMAKE_BINARY_DIR}"
            RUNTIME_OUTPUT_DIRECTORY_${cfg} "${CMAKE_BINARY_DIR}")
    endforeach()
endfunction()

# ---- v2: default, becomes libgravity.so / gravity.dll -------------------
if(NOT EXISTS "${GRAVITY_V2_DIR}/gravity_comp.c")
    message(FATAL_ERROR "v2 gravity sources not found: ${GRAVITY_V2_DIR}")
endif()
add_gravity_lib(gravity "${GRAVITY_V2_DIR}")

# ---- v1: kept for comparison and for the documented golden reference ----
if(EXISTS "${GRAVITY_V1_DIR}/gravity_comp.c")
    # v1 calls into gravity_identified.c, so it must be linked in as well.
    add_library(gravity_v1 SHARED
        "${GRAVITY_V1_DIR}/gravity_comp.c"
        "${GRAVITY_V1_DIR}/gravity_math.c"
        "${GRAVITY_V1_DIR}/gravity_identified.c")
    target_include_directories(gravity_v1 PRIVATE "${GRAVITY_V1_DIR}")
    target_compile_options(gravity_v1 PRIVATE ${GRAVITY_OPTS})
    if(NOT MSVC)
        target_link_libraries(gravity_v1 PRIVATE m)
    endif()

    # v1 with the identified correction disabled: the only build that must
    # reproduce the documented zero-pose torque vector.
    add_library(gravity_cad SHARED
        "${GRAVITY_V1_DIR}/gravity_comp.c"
        "${GRAVITY_V1_DIR}/gravity_math.c"
        "${GRAVITY_V1_DIR}/gravity_identified.c")
    target_include_directories(gravity_cad PRIVATE "${GRAVITY_V1_DIR}")
    target_compile_options(gravity_cad PRIVATE ${GRAVITY_OPTS})
    target_compile_definitions(gravity_cad PRIVATE GRAVITY_IDENTIFIED_ENABLE=0)
    if(NOT MSVC)
        target_link_libraries(gravity_cad PRIVATE m)
    endif()

    if(WIN32)
        set_target_properties(gravity_v1 gravity_cad PROPERTIES
            WINDOWS_EXPORT_ALL_SYMBOLS ON)
    endif()
    foreach(target gravity_v1 gravity_cad)
        set_target_properties(${target} PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
        foreach(cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
            set_target_properties(${target} PROPERTIES
                LIBRARY_OUTPUT_DIRECTORY_${cfg} "${CMAKE_BINARY_DIR}"
                RUNTIME_OUTPUT_DIRECTORY_${cfg} "${CMAKE_BINARY_DIR}")
        endforeach()
    endforeach()
else()
    message(WARNING "v1 gravity sources not found, building v2 only")
endif()

# ---- CLI: one pose per stdin line, six torques out ----------------------
add_executable(gravity-cli main.c)
target_include_directories(gravity-cli PRIVATE "${GRAVITY_V2_DIR}")
target_link_libraries(gravity-cli PRIVATE gravity)
if(NOT MSVC)
    target_link_libraries(gravity-cli PRIVATE m)
endif()

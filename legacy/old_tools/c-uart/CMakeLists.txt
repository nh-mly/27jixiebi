cmake_minimum_required(VERSION 3.16)
project(arm_pc_sim C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(MSVC)
    add_compile_options(/W3)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
else()
    add_compile_options(-Wall -Wextra)
endif()

set(SIM_SOURCES
    src/main.c
    src/frames.c
)

if(WIN32)
    list(APPEND SIM_SOURCES src/serial_win32.c src/ports_win32.c)
else()
    list(APPEND SIM_SOURCES src/serial_posix.c src/ports_posix.c)
endif()

add_executable(arm-sim ${SIM_SOURCES})
target_include_directories(arm-sim PRIVATE include)

if(WIN32)
    target_link_libraries(arm-sim PRIVATE advapi32)
endif()

# Keep the build tree tidy: binaries land in build/ (or build/Debug on MSVC).
set_target_properties(arm-sim PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
)

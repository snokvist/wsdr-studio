# SPDX-License-Identifier: GPL-2.0-only
# wsdr-studio: backend (wsdr-studiod) + tests. The web UI (web/) is built with npm and served by the
# backend. wifi-sdr (and through it devourer) comes in as a pinned submodule.
cmake_minimum_required(VERSION 3.21)
project(wsdr_studio C CXX) # (C: Monocypher)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/external/wifi-sdr/CMakeLists.txt)
  message(FATAL_ERROR "external/wifi-sdr missing: git submodule update --init external/wifi-sdr && "
                      "git -C external/wifi-sdr submodule update --init external/devourer")
endif()
add_subdirectory(external/wifi-sdr wifi-sdr EXCLUDE_FROM_ALL)

find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3F REQUIRED IMPORTED_TARGET fftw3f)
find_package(nlohmann_json 3 REQUIRED)
find_package(Boost 1.74 REQUIRED CONFIG COMPONENTS headers)
find_package(Threads REQUIRED)

# fpvDROID's analog video decoder: its native/dsp/ vendored unchanged, every .cpp there (third_party/fpvdroid/README.md).
# Not on the include path: its video.h would shadow src/video.h; src/video.cpp includes it by path. Built as
# fpvDROID builds it (-ffast-math; -O3 but in Debug, so it can be stepped through there).
file(GLOB FPVDROID_DSP_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/third_party/fpvdroid/*.cpp)
# With it, the modules written for it (src/kp/README.md), built the same way.
add_library(fpvdroid STATIC ${FPVDROID_DSP_SOURCES} src/kp/line_quality.cpp src/kp/field_merge.cpp)
target_compile_options(fpvdroid PRIVATE -ffast-math $<$<NOT:$<CONFIG:Debug>>:-O3>)
# Monocypher, vendored unchanged (third_party/monocypher/README): X25519 for node pairing (src/lan_auth.cpp)
add_library(monocypher STATIC third_party/monocypher/monocypher.c)

add_library(studio_core STATIC src/dsp.cpp src/protocol.cpp src/device_scan.cpp src/recorder.cpp src/engine.cpp src/wifi.cpp src/vendor_frames.cpp src/signals.cpp
            src/tap.cpp src/video.cpp src/lan_auth.cpp src/planner.cpp src/elrs.cpp src/tx.cpp)
target_include_directories(studio_core PUBLIC src)
target_link_libraries(studio_core PUBLIC wsdrcore iqdsp fpvdroid PkgConfig::FFTW3F nlohmann_json::nlohmann_json Threads::Threads)
target_link_libraries(studio_core PRIVATE monocypher)
target_compile_options(studio_core PRIVATE -Wall -Wextra)
# The finder's complex arithmetic without Annex G: no NaN/Inf recovery (nothing there relies on it),
# so a complex product is four multiplies instead of a library call per sample (GCC 11 made every one).
set_source_files_properties(src/wifi.cpp src/signals.cpp src/elrs.cpp PROPERTIES COMPILE_OPTIONS -fcx-limited-range)

add_executable(wsdr-studiod src/main.cpp src/server.cpp src/lan.cpp)
target_link_libraries(wsdr-studiod studio_core Boost::headers)
target_compile_definitions(wsdr-studiod PRIVATE WSDR_STUDIO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(wsdr-studiod PRIVATE -Wall -Wextra)
install(TARGETS wsdr-studiod RUNTIME DESTINATION bin)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/web/dist/ DESTINATION share/wsdr-studio/web OPTIONAL)

add_executable(test_core tests/test_core.cpp)
target_link_libraries(test_core studio_core)
enable_testing()
add_test(NAME core COMMAND test_core)

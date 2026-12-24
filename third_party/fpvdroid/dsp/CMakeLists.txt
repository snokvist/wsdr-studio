# fpvDROID's decoders: samples in, pictures and what is known of the signal out. No adapter, no libusb, no OpenGL: C++20
# and the standard library. The app and the desktop tools (../CMakeLists.txt) and the web version
# (../../web/CMakeLists.txt) build them from here: the lists of sources below are the only ones.
#
# By themselves, with their tests:
#   cmake -S native/dsp -B build && cmake --build build -j "$(nproc)" && ctest --test-dir build -j "$(nproc)"
# In another project (docs/development.md, "The decoders in another project"), from a submodule or a copy:
#   add_subdirectory(third_party/fpvDROID/native/dsp fpvdroid)
# or fetched (GIT_SUBMODULES "": those are the app's, the adapter's driver among them; left out here, all are fetched):
#   FetchContent_Declare(fpvdroid GIT_REPOSITORY https://github.com/Auburn/fpvDROID GIT_TAG <a release's tag>
#                        GIT_SUBMODULES "" SOURCE_SUBDIR native/dsp)
#   FetchContent_MakeAvailable(fpvdroid)
# and then
#   target_link_libraries(app PRIVATE fpvdroid::dsp)   # analog video, NTSC and PAL: <fpvdroid/analog.h>
#   target_link_libraries(app PRIVATE fpvdroid::hdz)   # HDZero: <fpvdroid/hdzero.h>
# Only what is linked is built. A shared library or a plugin wants set(CMAKE_POSITION_INDEPENDENT_CODE ON) before that.
cmake_minimum_required(VERSION 3.21)
project(fpvdroid_dsp CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(fpvdroid_fourier STATIC EXCLUDE_FROM_ALL fourier.cpp)  # what the two below share
add_library(fpvdroid_dsp STATIC EXCLUDE_FROM_ALL video.cpp acquire.cpp burst_lock.cpp carrier_lines.cpp
            carrier_span.cpp carrier_strength.cpp carrier_track.cpp colour_cells.cpp channel_filter.cpp dc_restore.cpp
            deinterlace.cpp drawn_levels.cpp even_fir.cpp field_rhythm.cpp filter_colour.cpp fold.cpp frame_comb.cpp
            front_end.cpp line_clock.cpp line_draw.cpp line_hold.cpp line_separator.cpp noise_filter.cpp
            picture_filters.cpp picture_levels.cpp spectrum.cpp step_grid.cpp digital.cpp wifi.cpp sync_levels.cpp
            torn_lines.cpp unfold.cpp vert_sync.cpp demodulator.cpp colour_reference.cpp antenna_look.cpp
            antenna_weights.cpp combine.cpp log.cpp)
target_include_directories(fpvdroid_dsp PUBLIC .)
target_link_libraries(fpvdroid_dsp PUBLIC fpvdroid_fourier)
# HDZero: kepyur's decoder (hdz/README.md)
add_library(hdz_dsp STATIC EXCLUDE_FROM_ALL hdz/tables.cpp hdz/blocks.cpp hdz/resample.cpp hdz/fft.cpp hdz/frontend.cpp
            hdz/channel.cpp hdz/datalink.cpp hdz/hdz.cpp hdz/select.cpp hdz/prefix.cpp hdz/doubt.cpp hdz/frames.cpp
            hdz/skip_count.cpp hdz/mrc.cpp hdz/pilots.cpp hdz/sequences.cpp hdz/symbol.cpp hdz/osd_draw.cpp)
target_include_directories(hdz_dsp PUBLIC hdz)
target_link_libraries(hdz_dsp PUBLIC fpvdroid_fourier)
# -ffast-math lets complex multiplies inline (no NaN-checking __mulsc3) and float sums vectorise
foreach(lib fpvdroid_fourier fpvdroid_dsp hdz_dsp)
  target_compile_options(${lib} PRIVATE -O3 -ffast-math -Wall -Wextra)
endforeach()

# For another project: the same libraries, but include/ alone of their headers. The rest have names that others' have too
# (video.h, log.h, wifi.h), and only what is built in this repository finds them.
function(kp_for_others name lib)
  add_library(fpvdroid_${name}_api INTERFACE)
  add_library(fpvdroid::${name} ALIAS fpvdroid_${name}_api)
  target_include_directories(fpvdroid_${name}_api INTERFACE include)
  target_compile_features(fpvdroid_${name}_api INTERFACE cxx_std_20)
  target_link_libraries(fpvdroid_${name}_api INTERFACE $<LINK_ONLY:${lib}>)
endfunction()
kp_for_others(dsp fpvdroid_dsp)
kp_for_others(hdz hdz_dsp)

if(PROJECT_IS_TOP_LEVEL)
  enable_testing()
  include(../tests/dsp.cmake)
endif()

# The decoders as another project uses them: fpvdroid::dsp, fpvdroid::hdz and their <fpvdroid/...> headers, and nothing
# else of this repository. By themselves: cmake -S native/dsp/examples -B build && cmake --build build -j "$(nproc)"
cmake_minimum_required(VERSION 3.21)
project(fpvdroid_examples CXX)
if(NOT TARGET fpvdroid::dsp)  # (the decoders' own build has these programs too, so that they go on building)
  add_subdirectory(.. fpvdroid)
endif()
add_executable(decode_analog decode_analog.cpp)
target_link_libraries(decode_analog PRIVATE fpvdroid::dsp)
add_executable(decode_hdzero decode_hdzero.cpp)
target_link_libraries(decode_hdzero PRIVATE fpvdroid::hdz)

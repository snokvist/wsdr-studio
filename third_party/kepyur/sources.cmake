# The analog decoder, spectrum and combiner: one list for the native build and the web one.
set(KEPYUR_DSP_SOURCES)
foreach(f video demod acquire burst_lock channel_filter deinterlace field_rhythm filter_colour fold line_draw
          line_hold line_separator picture_filters sync_levels vert_sync spectrum combine dc_restore log)
  list(APPEND KEPYUR_DSP_SOURCES ${CMAKE_CURRENT_LIST_DIR}/${f}.cpp)
endforeach()

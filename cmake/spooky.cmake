# ---------------------------------------------------------------------------
#  Optional Spooky subsystem (src/spooky)
#
#  Runs the game of a Spooky machine on the Warden board (Evil Dead) as a
#  process of its own, reached through shared memory. Disable with
#  -DPINMAME_SPOOKY=OFF, which leaves neither its sets nor its CPU registered.
#
#  Like the P-ROC subsystem (cmake/procgame.cmake) it is its own OBJECT
#  library: it is C++17 and includes no PinMAME header; src/wpc/spooky.c,
#  PinMAME's half, is compiled with the target.
# ---------------------------------------------------------------------------

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
   option(PINMAME_SPOOKY "Build the Spooky subsystem (src/spooky)" ON)
else()
   option(PINMAME_SPOOKY "Build the Spooky subsystem (src/spooky)" OFF)
endif()

set(_PINMAME_SPOOKY_LIST_DIR ${CMAKE_CURRENT_LIST_DIR})

include(${CMAKE_CURRENT_LIST_DIR}/procgame.cmake) # pinmame_enable_childlog

# Attach the Spooky subsystem to a pinmame target. No-op unless PINMAME_SPOOKY is ON.
function(pinmame_enable_spooky target)
   if(NOT PINMAME_SPOOKY)
      return()
   endif()
   if(NOT TARGET spookygame)
      add_library(spookygame OBJECT ${_PINMAME_SPOOKY_LIST_DIR}/../src/spooky/spooky_game.cpp)
      set_target_properties(spookygame PROPERTIES
         CXX_STANDARD 17
         CXX_STANDARD_REQUIRED ON
         POSITION_INDEPENDENT_CODE ON
      )
   endif()
   target_sources(${target} PRIVATE
      ${_PINMAME_SPOOKY_LIST_DIR}/../src/wpc/spooky.c
      $<TARGET_OBJECTS:spookygame>
   )
   target_compile_definitions(${target} PRIVATE HAS_SPOOKY=1)
   pinmame_enable_childlog(${target})
   target_link_libraries(${target} PRIVATE dl)
endfunction()

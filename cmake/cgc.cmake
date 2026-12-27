# ---------------------------------------------------------------------------
#  Optional Chicago Gaming subsystem (src/cgc)
#
#  Runs Pulp Fiction's own program natively beside the host, on a 64-bit ARM
#  Linux machine that can run 32-bit ARM programs (the RK3588 cabinets): ON
#  for Linux on aarch64, else OFF. -DPINMAME_CGC=OFF leaves neither the sets
#  nor the CPU registered.
#
#  The driver (src/wpc/cgcpf.c, cgc.c) and the board model are VPMU's
#  (src/cgc/UPSTREAM.md); the process, its helper cgc-run and what joins the
#  two are this fork's.
# ---------------------------------------------------------------------------

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
   option(PINMAME_CGC "Build the Chicago Gaming subsystem (src/cgc)" ON)
else()
   option(PINMAME_CGC "Build the Chicago Gaming subsystem (src/cgc)" OFF)
endif()

set(_PINMAME_CGC_LIST_DIR ${CMAKE_CURRENT_LIST_DIR})

# Attach the subsystem to a pinmame target. No-op unless PINMAME_CGC is ON.
function(pinmame_enable_cgc target)
   if(NOT PINMAME_CGC)
      return()
   endif()
   if(NOT TARGET cgcgame)
      add_library(cgcgame OBJECT ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_native.cpp)
      set_target_properties(cgcgame PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
   endif()
   target_sources(${target} PRIVATE
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgc.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgcpf.c
      $<TARGET_OBJECTS:cgcgame>
   )
   target_compile_definitions(${target} PRIVATE HAS_CGC=1)
   target_link_libraries(${target} PRIVATE dl)
   # The helper that runs the game and answers its devices; the library looks for it beside itself.
   # Statically linked: it is started with a bare environment, away from the host's libraries
   if(NOT TARGET cgc-run)
      add_executable(cgc-run ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_run.cpp ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_devices.cpp)
      set_target_properties(cgc-run PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
      target_link_options(cgc-run PRIVATE -static)
      target_link_libraries(cgc-run PRIVATE pthread)
   endif()
   add_dependencies(${target} cgc-run)
endfunction()

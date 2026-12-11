# ---------------------------------------------------------------------------
#  Optional Stern SPIKE 2 subsystem (src/spike2)
#
#  A SPIKE 2 game runs natively beside the host, as itself, on a 64-bit ARM
#  Linux machine that can run 32-bit ARM programs (the RK3588 cabinets): OFF
#  by default, ON for Linux on aarch64. -DPINMAME_SPIKE2=OFF leaves neither
#  src/wpc/spike2.c's set nor its CPU registered.
#
#  Like the P-ROC subsystem (cmake/procgame.cmake) it is its own OBJECT
#  library: it is C++17 and includes no PinMAME header; src/wpc/spike2.c,
#  PinMAME's half, is built with the consumer's own settings.
#
#  Usage in a top-level CMakeLists:
#      include(${CMAKE_SOURCE_DIR}/cmake/spike2.cmake)
#      pinmame_enable_spike2(<target>)
# ---------------------------------------------------------------------------

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
   option(PINMAME_SPIKE2 "Build the Stern SPIKE 2 subsystem (src/spike2)" ON)
else()
   option(PINMAME_SPIKE2 "Build the Stern SPIKE 2 subsystem (src/spike2)" OFF)
endif()

set(_PINMAME_SPIKE2_LIST_DIR ${CMAKE_CURRENT_LIST_DIR})

function(_pinmame_spike2_add_library reference_target)
   add_library(spike2 OBJECT
      ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_bridge.cpp
      # a set's memory map, written from the game program's own tables into the table's pinmame/memmaps
      ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_memmap.cpp
   )
   set_target_properties(spike2 PROPERTIES
      CXX_STANDARD 17
      CXX_STANDARD_REQUIRED ON
      POSITION_INDEPENDENT_CODE ON
   )
endfunction()

# Attach the SPIKE 2 subsystem to a pinmame target. No-op unless PINMAME_SPIKE2 is ON.
function(pinmame_enable_spike2 target)
   if(NOT PINMAME_SPIKE2)
      return()
   endif()
   if(NOT TARGET spike2)
      _pinmame_spike2_add_library(${target})
   endif()
   # src/wpc/spike2.c is PinMAME's half - CPU interface, machine driver, the set, sound - wrapped
   # in #if HAS_SPIKE2, the switch src/wpc/driver.c, src/cpuintrf.c and libpinmame test too
   target_sources(${target} PRIVATE
      ${_PINMAME_SPIKE2_LIST_DIR}/../src/wpc/spike2.c
      $<TARGET_OBJECTS:spike2>
   )
   target_compile_definitions(${target} PRIVATE HAS_SPIKE2=1)
   target_link_libraries(${target} PRIVATE pthread dl)
   # The helper process that builds the game's sandbox and runs it. The library looks for it beside
   # itself. Statically linked: it is started with a bare environment, away from the host's libraries.
   if(NOT TARGET spike2-run)
      add_executable(spike2-run ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_run.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_devices.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_publish.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_motors.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_boards.cpp
         # "spike2-run setup": a card image into a set; it inflates the card with the tree's own zlib
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_setup.cpp
         # model=vpmu: VPMU's device model as it is (src/spike2/vpmu/UPSTREAM.md) and what stands between
         # it and the helper. Both models have a class spike2_devices: VPMU's is renamed where it is compiled
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_vpmu.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/vpmu/spike2_devices.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/vpmu/spike2_crypto.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/inflate.c
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/inftrees.c
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/inffast.c
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/crc32.c
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/adler32.c
         ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib/zutil.c)
      target_include_directories(spike2-run PRIVATE ${_PINMAME_SPIKE2_LIST_DIR}/../ext/zlib)
      set_source_files_properties(
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/spike2_vpmu.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/vpmu/spike2_devices.cpp
         ${_PINMAME_SPIKE2_LIST_DIR}/../src/spike2/vpmu/spike2_crypto.cpp
         PROPERTIES COMPILE_DEFINITIONS "spike2_devices=spike2_vpmu_devices;spike2_memory=spike2_vpmu_memory")
      set_target_properties(spike2-run PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
      target_link_options(spike2-run PRIVATE -static)
      target_link_libraries(spike2-run PRIVATE pthread)
   endif()
   add_dependencies(${target} spike2-run)
endfunction()

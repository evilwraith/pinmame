# ---------------------------------------------------------------------------
#  Optional Chicago Gaming subsystem (src/cgc)
#
#  Runs a Chicago Gaming machine's own program natively beside the host, on a 64-bit ARM
#  Linux machine that can run 32-bit ARM programs (the RK3588 cabinets): ON
#  for Linux on aarch64, else OFF. -DPINMAME_CGC=OFF leaves neither the sets
#  nor the CPU registered.
#
#  The drivers (src/wpc/cgcpf.c, cgcwpc.c, cgccc.c, cgctotan.c, cgcfh2.c, cgcww.c, cgc.c) and the board models are VPMU's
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
      add_library(cgcgame OBJECT ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_native.cpp ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_cc.cpp ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_unpack.cpp
         ${_PINMAME_CGC_LIST_DIR}/../src/cgc/cgc_installer.cpp ${_PINMAME_CGC_LIST_DIR}/../ext/lzma/LzmaDec.c ${_PINMAME_CGC_LIST_DIR}/../ext/lzma/Lzma2Dec.c)
      target_include_directories(cgcgame PRIVATE ${_PINMAME_CGC_LIST_DIR}/../ext/zlib ${_PINMAME_CGC_LIST_DIR}/../ext/lzma)
      set_target_properties(cgcgame PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
   endif()
   target_sources(${target} PRIVATE
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgc.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgcpf.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgcwpc.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgccc.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgctotan.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgcfh2.c
      ${_PINMAME_CGC_LIST_DIR}/../src/wpc/cgcww.c
      $<TARGET_OBJECTS:cgcgame>
   )
   target_compile_definitions(${target} PRIVATE HAS_CGC=1)
   target_link_libraries(${target} PRIVATE dl)
   # The helper that runs the game and answers its devices; the library looks for it beside itself.
   # Statically linked: it is started with a bare environment, away from the host's libraries
   if(NOT TARGET cgc-run)
      set(_cgc ${_PINMAME_CGC_LIST_DIR}/../src/cgc)
      # Arabian Nights' boards, a library for the game's own process, which has the C library and no C++ one. cgc-run
      # carries it, so there is no file of it to ship
      set(_board ${CMAKE_CURRENT_BINARY_DIR}/cgc)
      add_library(cgc-totan-board MODULE ${_cgc}/cgc_totan_board.cpp)
      set_target_properties(cgc-totan-board PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON PREFIX ""
         LIBRARY_OUTPUT_DIRECTORY ${_board})
      target_compile_options(cgc-totan-board PRIVATE -fno-exceptions -fno-rtti -fno-threadsafe-statics)
      target_link_options(cgc-totan-board PRIVATE -nodefaultlibs -Wl,-soname,libSDL2-2.0.so.0 -Wl,-z,defs)
      target_link_libraries(cgc-totan-board PRIVATE c gcc)
      set_source_files_properties(${_cgc}/cgc_run_totan.cpp PROPERTIES OBJECT_DEPENDS ${_board}/cgc-totan-board.so
         COMPILE_DEFINITIONS "CGC_TOTAN_BOARD_SO=\"${_board}/cgc-totan-board.so\"")
      add_executable(cgc-run ${_cgc}/cgc_run.cpp ${_cgc}/cgc_run_pf.cpp ${_cgc}/cgc_run_wpc.cpp ${_cgc}/cgc_run_cc.cpp ${_cgc}/cgc_run_totan.cpp ${_cgc}/cgc_run_fh2.cpp ${_cgc}/cgc_devices.cpp ${_cgc}/cgc_wpc.cpp ${_cgc}/cgc_cc.cpp
         ${_cgc}/cgc_fh2.cpp ${_cgc}/cgc_fh2_sound.cpp ${_cgc}/cgc_fh2_ogg.c ${_cgc}/cgc_pinsound.cpp ${_cgc}/cgc_wpc89.cpp ${_cgc}/cgc_m6809.cpp ${_cgc}/cgc_s11b.cpp ${_cgc}/cgc_s11cs.cpp ${_cgc}/cgc_m6808.cpp ${_PINMAME_CGC_LIST_DIR}/../ext/zlib/crc32.c)
      target_include_directories(cgc-run PRIVATE ${_PINMAME_CGC_LIST_DIR}/../ext ${_PINMAME_CGC_LIST_DIR}/../ext/zlib)
      set_target_properties(cgc-run PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
      target_link_options(cgc-run PRIVATE -static)
      target_link_libraries(cgc-run PRIVATE pthread)
      add_dependencies(cgc-run cgc-totan-board)
   endif()
   add_dependencies(${target} cgc-run)
endfunction()

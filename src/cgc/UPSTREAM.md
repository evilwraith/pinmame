# src/cgc: Chicago Gaming's machines as native processes

Pulp Fiction (`pulpf_102`, `pulpf_104`) and the WPC remakes: Attack From Mars (`afmr_100`), Medieval Madness
(`mmr_300`), Monster Bash (`mbr_103`), and Cactus Canyon, which is an engine of its own (`ccr_115`, `ccr_117`).
And Pedretti's Tales of the Arabian Nights (`totanr_0992`), which has that engine on a Raspberry Pi,
and their FunHouse 2.0 (`fh2_11`) and Whirlwind: Total Chaos (`whirltc_070`), one program of their own on a Raspberry Pi.

From VPMUnleashed/vpmu at commit 829f124 (VPMU 1.4.4), BSD-3-Clause, byte for byte: `cgc_devices.{h,cpp}`,
`cgc_pf_program.h`, `cgc_wpc.{h,cpp}`, `cgc_cc.{h,cpp}`, `cgc_public.h` here, `core_rgb.h`, `core_rgb_cxx.h`, `cgc.{h,c}`,
`cgcwpc_roms.h`, `cgc_devnames.h` in `src/wpc`, and FunHouse's boards `cgc_fh2.{h,cpp}`, `cgc_fh2_sound.{h,cpp}`,
`cgc_fh2_ogg.{h,c}`, `cgc_wpc89.{h,cpp}`, `cgc_m6809.{h,cpp}`; and from commit c725e28 the System 11 boards of
Whirlwind's 1990 game, `cgc_s11b.{h,cpp}`, `cgc_s11cs.{h,cpp}`, `cgc_m6808.{h,cpp}`. **Do not
edit them here**: a later VPMU release is a file copy, and a fix belongs upstream. `cgc_pinsound.{h,cpp}` are VPMU's
without PinSound's keys, **which are never to be committed here**: they come from `pinsound.key` (88 bytes, laid out in
`cgc_pinsound.h`) beside the set's folder, and without that file FunHouse 2.0 plays without sound. `src/wpc/cgcpf.c` is VPMU's
too, with changes of this fork, because the game runs beside the emulation here and not inside it:
`pf_catch_up` (late sound is dropped), a switch goes to the game when the host sets it (`pf_swChanged`,
`pf_look_switch`), a coil is read when the host asks (`pf_coils`, `pf_getSol`, and `GEN_CGC` beside
`GEN_SPOOKY` in `core.c`); and `osd_get_full_path` answers 1 for a path in this fork, 0 in VPMU's.
`src/wpc/cgcwpc.c` is VPMU's with fewer: the same answer of `osd_get_full_path`, `wr_catch_up` (late sound), the
coin door and the switches given before the start, `CORE_VIDEO_DMD` on its picture, and a flipper coil's release
reported at once.
`src/wpc/cgccc.c` is VPMU's with: `osd_get_full_path`'s answer, `cc_catch_up` (late sound), the coin door and the
switches given before the start, `CORE_VIDEO_DMD`, the solenoids a host's thread reads kept apart from the ones
being made (`locals.out`), and `cc_plain_outputs`: a table written for the Williams game may give its solenoids
bulb models (`Controller.SolMask(1000 + n)`), which would hold this driver's levels at 0, so they are taken back.
`src/wpc/cgctotan.c` is VPMU's with: the same answer, `totan_catch_up` (late sound), the coin door and the switches
given before the start, `CORE_VIDEO_DMD`, `totan_plain_outputs`, a switch given to the game when the host sets it
(`totan_look_switch`; the board holds one that was over too soon, as VPMU's driver does), and a solenoid read when the
host asks (`totan_solenoid`). VPMU's `cgc_totan.*`, `cgc_a64_drm.*` and `cgc_a64_sdl.*` are not here: what they say of
the boards, the display and the sound is in `cgc_totan_board.cpp`.
`src/wpc/cgcfh2.c` is VPMU's with: `osd_get_full_path`'s answer, the coin door and the switches given before the start, a
switch given to the game when the host sets it (`fh2_look_switch`), `CORE_VIDEO_DMD` on the backbox's picture,
`fh2_plain_outputs`, and a solenoid read when the host asks (`fh2_getSol`), 31 (GameOn) and 45 to 48 among them.
`src/wpc/cgcww.c` is VPMU's with the same: `osd_get_full_path`'s answer, the switches and the coin door given before the
start, `ww_look_switch`, `CORE_VIDEO_DMD`, `ww_plain_outputs`, `ww_getSol`, and the coin door's buttons let go when the
playfield changes boards.

VPMU emulates the game's CPU. This fork runs the game as the 32-bit ARM program it is, in namespaces of its
own, and answers its devices with VPMU's board model:

- `cgc_run.{h,cpp}`: the helper `cgc-run`, which starts the program and holds the board model. Its head comment
  says how. `cgc_run_pf.cpp`, `cgc_run_wpc.cpp` and `cgc_run_cc.cpp` are the three kinds of game: the files, the
  devices, and what is changed in the helper's copy of the program (a remake's board functions become system calls
  the helper answers), by `cgc_program.h`.
- `cgc_cc_board.h`: VPMU's Cactus Canyon board, given whole packets. The library has a second one, which it gives
  the packets the helper's took: the lamps and coils a table sees are their on-times over the last 8 or 32.
- `cgc_installer.{h,cpp}` and `cgc_installer_pf102.inc`: the set out of Chicago Gaming's own installer of Pulp Fiction 1.02
  (`PFPInstall102.7z` in the ROM folder), made before the ROMs are loaded (`cgc_prepare_set` in `src/wpc/cgcpf.c`). The `.inc`
  says which bytes of the installer's disk image are which file, with a CRC-32 each. The decoder is Igor Pavlov's LZMA SDK 24.09,
  unchanged, in `ext/lzma` (public domain). The same files as the GameHost plugin's.
- `cgc_run_totan.cpp` and `cgc_totan_board.cpp`: Arabian Nights' program is a 64-bit one, so it needs no change and no
  supervisor. Its boards, display and sound are a library in its own process, which stands where SDL's would, before
  the C library, and answers the calls the program makes; CMake builds it and `cgc-run` carries it. Its two files of
  settings and scores are the NVRAM, in VPMU's format.
- `cgc_run_fh2.cpp`: FunHouse's program is a 32-bit one that keeps to files, serial lines and a socket, so it needs no
  supervisor either. The helper gives it three pseudo-terminals as `/dev/ttyACM0` to 2 and listens where its sound board's
  daemon would (127.0.0.1:2222 of a network the program is alone in), and VPMU's boards answer in the helper. Its
  pictures come from a small library in its process, `cgc_fh2_lib.c`: the window is SDL's dummy one, drawn by SDL's
  software renderer, and each finished picture goes to the memory of `cgc_fh2_shared.h`. The adjustments, audits and
  scores and the 1990 game's RAM are the NVRAM, in VPMU's format. "Original" on its select screen stops at "FACTORY
  SETTINGS RESTORED" on a new machine, as the Williams game does; START held for five seconds goes back to the screen.
  Whirlwind: Total Chaos is the same program with other data, so the same file runs it (`make_whirlwind`). What differs:
  the 1990 game's board (`whirlwind_1990`, which is VPMU's `classic11_*`: START and the coin door's buttons as key
  presses, and a new machine switched on twice, as its ROM asks), the kit's own sounds, which are a folder of WAV files
  read by a thread of their own, 48 kHz, and the service menu, which the helper finds by a word of the program's memory
  (pinterface 0.70's address). Two notices of its screen are answered here: "CHECK 12V FUSE", which it shows when no
  switch is closed at its start (`fuse`), and "Money in", which it leaves over the 1990 game's display when a coin went
  in just before START (`SDL_Delay` in `cgc_fh2_lib.c`).
- `cgc_unpack.{h,cpp}`: a set's folder made from its zip at the first start.
- `cgc_native.h`: the memory the helper and libpinmame share.
- `cgc_native.cpp`: the library's end, the functions of `cgc_public.h` that `cgcpf.c` calls.
- `cgc_memory.h`: a class of VPMU's name with the calls the board model makes, on the memory of a process.
- `cgc_align.c` (`make_arm32.sh` makes `cgc_align_so.h` of it, and `cgc_fh2_lib_so.h` of `cgc_fh2_lib.c`): loads and stores of pairs and lists at
  addresses that are not a multiple of 4, which the BeagleBone's kernel mends and the cabinets' does not.

The set is a folder on the ROM path, `<set>/`, or `<set>.zip` with the same files in it (VPMU's sets, stored or
deflated): the first start unpacks the zip beside itself, into `<set>.part` until it is whole, and keeps it.
Pulp Fiction's is made with VPMU's `scripts/cgc/make_pf_romset.py`.

A remake's numbers (switches, coils, lamps) are the Williams game's, so a table for that game runs with
`WPC.VBS` and the remake's set name. A machine started for the first time stops at "FACTORY SETTINGS RESTORED",
as the Williams game does, until a service button is pressed.

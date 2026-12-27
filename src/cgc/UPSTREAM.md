# src/cgc: Pulp Fiction (Chicago Gaming) as a native process

From VPMUnleashed/vpmu at commit 829f124 (VPMU 1.4.4), BSD-3-Clause, byte for byte: `cgc_devices.{h,cpp}`,
`cgc_pf_program.h`, `cgc_public.h` here, `core_rgb.h`, `core_rgb_cxx.h`, `cgc.{h,c}` in `src/wpc`. **Do not
edit them here**: a later VPMU release is a file copy, and a fix belongs upstream. `src/wpc/cgcpf.c` is VPMU's
too, with changes of this fork, because the game runs beside the emulation here and not inside it:
`pf_catch_up` (late sound is dropped), a switch goes to the game when the host sets it (`pf_swChanged`,
`pf_look_switch`), a coil is read when the host asks (`pf_coils`, `pf_getSol`, and `GEN_CGC` beside
`GEN_SPOOKY` in `core.c`); and `osd_get_full_path` answers 1 for a path in this fork, 0 in VPMU's.

VPMU emulates the game's CPU. This fork runs the game as the 32-bit ARM program it is, in namespaces of its
own, and answers its devices with VPMU's board model:

- `cgc_run.cpp`: the helper `cgc-run`, which starts the program and holds the board model. Its head comment
  says how, and what is changed in its copy of the program.
- `cgc_native.h`: the memory the helper and libpinmame share.
- `cgc_native.cpp`: the library's end, the functions of `cgc_public.h` that `cgcpf.c` calls.
- `cgc_memory.h`: a class of VPMU's name with the calls the board model makes, on the memory of a process.
- `cgc_align.c` (`make_align.sh` makes `cgc_align_so.h` of it): loads and stores of pairs and lists at
  addresses that are not a multiple of 4, which the BeagleBone's kernel mends and the cabinets' does not.

The set is a folder on the ROM path, `pulpf_102/` or `pulpf_104/`, made with VPMU's `scripts/cgc/make_pf_romset.py`.
A zip of it is not read here.

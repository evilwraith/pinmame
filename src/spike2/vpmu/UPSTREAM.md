# src/spike2/vpmu: VPMU's device model, as it is

`spike2_devices.{h,cpp}`, `spike2_crypto.{h,cpp}` and `spike2_tv.h` are copies, byte for byte, of the files
of the same names in `src/spike2` of VPMUnleashed/vpmu (BSD-3-Clause, see each file's first line), taken at
commit c725e28 (VPMU 1.4.0; the same bytes in 1.4.2 and at 2de53f1 of 2026-12-25; 1.3.0, d6391d6, until 2026-12-23; 1.2.16, e67c733, until 2026-12-22; 1.2.8, 3df5caa, until 2026-12-19; 1.2.6, b61a758, until 2026-12-14). They model the SPIKE 2 CPU board's device files and the node boards from the
boards' firmware. **Do not edit them here**: a later VPMU release is a file copy, and a fix belongs upstream.

`spike2_memory.h` is NOT VPMU's. VPMU emulates the game's CPU and has its memory in hand; this fork runs the
game natively beside the host. The file declares a class of VPMU's name with the five calls the device model
makes (`read`, `write`, `read_string`, `host`, `for_each_range`), answered from the game's process and from
its program file (`../spike2_vpmu.cpp`).

Both this fork's own model (`../spike2_devices.h`) and VPMU's define a class `spike2_devices`. VPMU's sources
are compiled with `-Dspike2_devices=spike2_vpmu_devices -Dspike2_memory=spike2_vpmu_memory`, and only
`../spike2_vpmu.cpp` includes them.

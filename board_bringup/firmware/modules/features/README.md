# Portable feature extraction

`features.h` defines exact19-slot indices and names. Vibration updates0..7, sound8..13, current14..16; temperatures17/18 remain caller-owned. Invalid arguments return false without changing output. Initialize the caller's array before extracting a subset. Config defaults follow the Step8 specification. FFT lengths may be powers of two4..1024; vibration needs at least one full segment and at most2048 XYZ frames; sound needs one full segment and signed24-bit counts. Current permits empty input. All APIs are synchronous CPU-only and must be externally serialized: shared static workspace is NOT reentrant/thread-safe.

Workspace: three1024-float FFT/window arrays, two513-float PSD/accumulator arrays, three2048-float axis arrays:40968 bytes, excluding constants/compiler alignment. No heap allocation, SDK, I/O or app_config dependency. Double sums for means, moments, normalization energy and centroid; FFT/PSD arrays are float. Periodic Hann, unscaled forward FFT, one-sided Welch normalization and fractional-bin integration follow the requested formulas. Vibration axis PSDs sum with normalization by segments per axis. Sound processes segments from int32 input without full float copy; RMS includes trailing incomplete samples while PSD ignores incomplete segments. Silence produces -240dBFS and -300dB power bands.

The module is target-compiled by automatic source registration but intentionally uncalled from the app. Linker garbage collection may eliminate all its data/code; future integration must budget approximately40KiB of static scratch, in addition to input buffers. No streaming/commands/dashboard changes.

Host validation executed actual features.c with C11,Wall,Wextra,Wconversion,Werror,address/undefined sanitizers:
- 2048-frame4096-count10Hz X sine plus8192-count constant Z: rot9.899710Hz, RMS0.353638g, crest1.435714,1x0.351837g. Passed tolerances0.2Hz,0.005g,0.04 crest,5%1x.
- 8192-sample1kHz0.1FS24-bit sine: RMS-23.010302dBFS,centroid1000Hz; low/mid/high bands-187.714/-23.010/-154.180dB.
- Constant0.2A: RMS0.2,THD within1e-6 of0,crest1. Empty current writes three zeros.
- Silence:-240dBFS and finite outputs. Caller temperature slots preserved. Undersized sound and non-power-of-two segment length rejected.
- ESP32-S3 target build passed. No flash, commit or push.

Focused standalone helper tests and exhaustive configuration/extreme-input checks have not run; the fixtures above exercise helpers through production extraction entry points. Hardware observation is not applicable to this pure-logic module, and it is not yet integrated. PC build: compile features.c with a caller harness using a C11 compiler, include this directory, link libm. No firmware or SDK headers required.

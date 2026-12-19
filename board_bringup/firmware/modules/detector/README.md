# Portable anomaly detector

Standard C11, features.h dependency only, no SDK/I/O/heap. Not called from app; streams/commands/dashboard unchanged. Each caller owns detector_t and serializes access. Host sizeof(detector_t)=53520 bytes; use static storage or other bounded caller-owned storage, never a small RTOS stack. Uncalled target code/storage can be garbage-collected; future integration must budget the instance plus feature workspace/input storage.

API: detector_defaults, detector_begin, detector_update; baseline presence/median/scale/learn-count/learning accessors; detector_set_baseline; detector_state_name and detector_hint. Feature order comes from modules/features. States LEARNING0,OK1,DRIFT2,ALERT3,IDLE4. Output includes base/health/top/TTL/mode/idle/slope_tick/drift/alert and19 z/EWMA values. TTL NaN and feature-1 mean unavailable. Input must contain19 finite features. Updates reject invalid input without advancing state. begin rejects invalid floating parameters/learning counts>65535 and clamps fixed capacities. Integer counts are normalized nonzero, min_ring>=2, alert_n<=alert_m. Configuration permits hist_bins2..512, using effective count consistently; default512 matches specified algorithm.

Learning: IDLE freezes all histories. Exact window buffer max360, per-feature uint16 hist max512 bins. Exact medians/MAD initialize fixed ranges, including temperature range floor. Buffered windows added once. Hist median uses perturbed CDF crossing, while MAD uses unperturbed piecewise-linear CDF and50-step bisection. Final scales use specified feature floors. Degenerate machine intervals use nextafter to preserve nonzero range. Scale fallback1e-12 prevents division by zero. Learning-completing update returns LEARNING; next active update monitors.

Monitoring: rotation z excluded; mode suspicion suppresses hits and EWMA immediately; confirmed mode disables drift. Alert activation N-of-M strict z>threshold, clear after consecutive strict z<clear threshold. EWMA ticks every configured eligible update count. Slope ring oldest-first regression in hours, residual SE and TTL per specification; minimum qualifying TTL reported even when beyond horizon. Health uses median of recent top-three-z RMS. Lowest feature index wins ties. Alert takes precedence over drift. LEARNING and IDLE outputs use top=-1. IDLE returns a fresh output: state IDLE, idle true, preserved internal base (LEARNING or ALERT/DRIFT/OK precedence), health100, top-1, TTL NaN/feature-1, other flags false and z/e zero. The entire internal detector, including stored output, TTL, EWMA and histories, remains byte-for-byte unchanged. Tests cover idle during learning, OK and ALERT, including complete-instance comparison; original host suite and target build passed after this correction.

Baseline import validates and copies19 finite medians/positive scales verbatim, marks learning complete, sets learning count, and resets monitoring. It does not restore histories of an already running detector. Accessor arrays are borrowed immutable views until reset/import. Learning exact/hist storage is retained for fixed-instance simplicity.

Reproduce host tests from repo root:

```sh
cc -std=c11 -Wall -Wextra -Wconversion -Werror -fsanitize=address,undefined \
 -Iboard_bringup/firmware/modules/features -Iboard_bringup/firmware/modules/detector \
 board_bringup/firmware/tests/unit/test_detector.c \
 board_bringup/firmware/modules/detector/detector.c -lm -o /tmp/checkhum_detector_test
/tmp/checkhum_detector_test
```

Executed successfully:60 fixed-seed noisy learning returns; next-window OK/health>90;3rd excursion ALERT/top imbalance;6 normal windows clear; IDLE before/after baseline freezes learning/EWMA; temperature ramp DRIFT with finite0.536808h TTL feature17; imported-baseline output equality across normal/alert/clear sequence; mode suppression; invalid NaN; max clamping; early finalization with2 windows. AddressSanitizer/UBSan found no error in these cases. ESP32-S3 build passed; no runtime wiring/flash/commit/push.

Pending coverage: exhaustive histogram endpoint/interpolation reference comparisons, every strict equality, ring eviction/TTL-reset negative cases, extreme configuration representability and long-run counter tests. Passing focused tests is not exhaustive numerical qualification. No physical hardware is needed for this pure module.

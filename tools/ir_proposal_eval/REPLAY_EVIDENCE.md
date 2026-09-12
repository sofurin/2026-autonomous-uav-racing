# Replay evidence and input contract

NUC nuc-13 was reidentified at 172.28.62.126 on 2026-09-11 using the previously known SSH host key. Teammate HEAD is 9fa3535 with working changes, snapshot manifest stored at /home/lenovo/uav/reference_repos/nuc-latest-9fa3535-20260911/manifest.json.

Our perception development baseline is f52df6f. Existing deployed controller remains 4f708fa.

For bag gate_alignment_20260910_203046_857612, receipt-relative [89.5,99.5) has 300 IR frames. Recomputing nearest receipt-time depth pairing (using original nanosecond receipt times, not rounded exported filenames) mismatches source timestamps by >1 ms on 298 frames; source differences range -33.348877 to 0 ms. This does not prove all earlier results are false, but means their depth association is not an exact-exposure comparison.

30 frames sampled every tenth IR frame were re-extracted with nearest source-time depth; each pair has source mismatch <1 ms. Original source timestamps and image names are in analysis_outputs/source_paired_frames/pairs.json. Depth payload format is 16UC1 compressedDepth, with verified PNG signature after the 12-byte transport header.

Depth CameraInfo records 848x480, fx=fy=425.87762451171875, cx=424.7430114746094, cy=248.15628051757812, zero distortion and identity rectification. The recording contains no infra1 CameraInfo. Its TF shows common depth/infra1 origins but does not independently prove equal pixel projections. The deployed VIO cam0 calibration has different fitted intrinsics and nonzero distortion; it cannot substitute silently for missing driver CameraInfo.

Therefore pixel_registration_verified remains false for recorded samples. Any exploratory replay under an explicit equal-pixel-grid assumption must be labeled conditional, not verified registration or flight authorization. The adapter rejects unverified registration by default. Real control integration requires acquiring or recovering the matching IR projection and validating it against the depth grid.

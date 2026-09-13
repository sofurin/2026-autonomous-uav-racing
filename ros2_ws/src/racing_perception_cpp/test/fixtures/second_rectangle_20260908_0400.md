# Rear rectangle depth regression

- Bag: `gate_alignment_20260908_231334_092346`.
- Topic: `/camera/realsense2_camera/depth/image_rect_raw/compressedDepth`.
- Zero-based depth record index: 400 in the original replay subset.
- Original image header: `1788880500510627930` ns.
- Bag arrival: `1788880500541899096` ns.
- Intrinsics: fx=fy=425.87762451171875, cx=424.7430114746094,
  cy=248.15628051757812; image 848×480.
- Binary layout: little-endian int32 height, int32 width, followed by row-major
  uint16 original depth in millimetres. No filtering or synthesized pixels.
- SHA-256: `b06ddedcb6e1732c4264fc4c80d315fac800f65e456c7865d359ac1fb7cc2219`.

The baseline full-frame detector observes the front rectangle at about 1.06 m
but fragments the rear rectangle at about 3.22 m. The regression checks recovery
of the latter alongside the unchanged front observation. The pose tolerance is
an image/geometry regression bound, not surveyed ground truth or a flight
clearance measurement. Nominal 1.2×0.7 m opening dimensions remain assumptions.

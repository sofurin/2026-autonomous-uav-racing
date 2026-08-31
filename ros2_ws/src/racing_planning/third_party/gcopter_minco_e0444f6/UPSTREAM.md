# GCOPTER MINCO source lock

- Upstream: `https://github.com/ZJU-FAST-Lab/GCOPTER.git`
- Commit: `e0444f6d47b84f972ced91746b05feb36ce1fd4f`
- Original path: `gcopter/include/gcopter/minco.hpp`
- Original SHA-256: `60defee515dd3c96cdc54f3dbfa279b84556c92fce92b77365cc37b70649b512`
- License: MIT; see `LICENSE` and the retained notice in `minco_s3nu.hpp`.

Local adaptation retains only the `BandedSystem` and `MINCO_S3NU` boundary
constraint solve needed to produce ascending physical-time coefficients. It
removes ROS-independent trajectory/root-finding and gradient APIs, replaces the
raw owning pointer with `std::vector`, deletes copy/move operations, validates
matrix dimensions and finite positive durations, and turns zero/non-finite LU
pivots, active-row scaled pivots below `sqrt(binary64 epsilon)`, or non-finite
results into observable failures. The no-pivot banded LU equations and MINCO
s=3 non-uniform constraint matrix remain those of the pinned source. The
project-owned adapter outside this file nondimensionalizes global time and caps
the represented duration ratio before calling the solver.

That complete local policy is exposed as profile
`racing-planning-minco-s3nu-v1@gcopter-e0444f6d47b84f972ced91746b05feb36ce1fd4f`;
the upstream commit alone does not identify the adapter's numeric behavior.

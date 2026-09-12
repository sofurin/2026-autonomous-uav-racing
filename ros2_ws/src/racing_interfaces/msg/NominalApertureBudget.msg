# Version 0: unknown; no credit or independent crossing authority.
# Version 1: nominal_region already reserves the body profile below, plus the
# isotropic tracking and safety margins on EACH boundary (metres, not diameter).
# Body dimensions are assumed projected dimensions in the producer's gate plane;
# they are not measured opening dimensions or a verified flight envelope.
# No center/angle uncertainty credit is encoded. Never expand nominal_region.
uint8 VERSION_UNKNOWN=0
uint8 VERSION_EMBEDDED_V1=1
uint8 version
float64 body_width_m
float64 body_height_m
float64 tracking_error_m
float64 safety_margin_m

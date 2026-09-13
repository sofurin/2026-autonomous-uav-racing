# Same-image conditional rectangular regions, NOT crossing permission.
# context carries the original image header, producer index, mission epoch and
# common model assumptions. For a valid image its status is STATUS_NO_REGION,
# with zero candidate count and cleared scalar geometry, even when regions exist.
# This means no scalar region is selected, not that the image has no regions.
# Each entry has STATUS_CONDITIONAL_REGION, count=1, and exactly the same header,
# index, epoch and model assumptions as context. Array order is not gate order.
# Distinct clusters may still conflict; consumers must associate them, never
# count two regions from one image as two temporal confirmations of one gate.
# Maximum eight regions. Overflow uses context STATUS_AMBIGUOUS, empty regions,
# and region_candidate_count > 8; invalidation events carry no regions/count.
PartialPassageAssessment context
uint32 region_candidate_count
PartialPassageAssessment[<=8] regions

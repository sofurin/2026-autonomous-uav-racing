#include "vio_sanity_latch.hpp"

#include <cassert>

int main()
{
  VioSanityLatch latch;

  assert(latch.healthy());
  assert(latch.latch_fault());
  assert(!latch.healthy());

  // A latched fault must never turn healthy again during this process.
  assert(!latch.latch_fault());
  assert(!latch.healthy());
  return 0;
}

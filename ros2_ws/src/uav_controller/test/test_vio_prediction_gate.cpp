#include "vio_prediction_gate.hpp"

#include <cassert>

int main()
{
  VioPredictionGate gate{3};

  assert(!gate.observe_violation());
  assert(gate.consecutive_violations() == 1);
  gate.observe_healthy();
  assert(gate.consecutive_violations() == 0);

  assert(!gate.observe_violation());
  assert(!gate.observe_violation());
  assert(gate.observe_violation());
  assert(gate.consecutive_violations() == 3);

  gate.observe_healthy();
  assert(gate.consecutive_violations() == 0);
  return 0;
}

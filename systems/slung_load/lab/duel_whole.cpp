#include "duel.h"
#include "whole.h"

// Fly it with ESTIMATOR=joint: its own estimator is that filter. WHOLE_CACHE=folder keeps the designs from one process to the next.
int main(int argc, char** argv)
{
  return slung_load::lab::duel(argc, argv, "whole", [] { return std::make_unique<slung_load::lab::whole::Whole>(); });
}

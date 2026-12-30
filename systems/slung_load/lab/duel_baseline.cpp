#include "baseline.h"
#include "duel.h"

int main(int argc, char** argv)
{
  return slung_load::lab::duel(argc, argv, "baseline", [] { return std::make_unique<slung_load::lab::Baseline>(); });
}

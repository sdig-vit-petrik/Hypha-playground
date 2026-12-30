/// INDI_LAW=cascade (what flies without it), sun: Sun et al. (2025) as near as it goes, mpc: the same made as good as we can, sun_before and mpc_before: these two as they were for LoadFilter, geometric, path: the plan alone
#include "duel.h"
#include "indi.h"

int main(int argc, char** argv)
{
  using namespace slung_load::lab;
  const char*       set = std::getenv("INDI_LAW");
  const std::string law = set ? set : "cascade";
  return duel(argc, argv, "indi_" + law, [&] { return makeIndi(law); });
}

#include "duel.h"
#include "koopman.h"

int main(int argc, char** argv)
{
  return slung_load::lab::duel(argc, argv, "koopman", [] { return std::make_unique<slung_load::lab::KoopmanLaw>(); });
}

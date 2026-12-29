#include "duel.h"
#include "riccati.h"

int main(int argc, char** argv)
{
  return slung_load::lab::duel(argc, argv, "riccati", [] { return std::make_unique<slung_load::lab::riccati::Riccati>(); });
}

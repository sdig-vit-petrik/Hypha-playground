#include "hold.h"
#include "duel.h"

int main(int argc, char** argv)
{
  return slung_load::lab::duel(argc, argv, "hold", [] { return std::make_unique<slung_load::lab::Hold>(); });
}

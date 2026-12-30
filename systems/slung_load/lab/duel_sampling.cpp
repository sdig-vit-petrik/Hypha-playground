#include "duel.h"
#include "sampling.h"

int main(int argc, char** argv)
{
  const char* name = std::getenv("S_NAME");
  return slung_load::lab::duel(argc, argv, name ? name : "sampling", [] { return std::make_unique<slung_load::lab::Sampling>(); });
}

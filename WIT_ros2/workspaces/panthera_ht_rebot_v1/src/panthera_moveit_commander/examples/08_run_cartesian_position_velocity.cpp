#include "example_support.hpp"
int main(int argc, char ** argv)
{
  return panthera_examples::run(
    argc, argv,
    panthera_examples::Example::cartesian_position_velocity);
}

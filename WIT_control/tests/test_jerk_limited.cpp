#include "wit/control/transition/jerk_limited.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

int main()
{
  using wit::control::JerkLimitedTransition;
  const std::vector<double> velocity{0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
  const std::vector<double> acceleration{0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
  const std::vector<double> jerk{2.0, 2.0, 2.0, 2.0, 2.0, 2.0};
  const std::array<std::array<double, 6>, 25> targets{{
      {-0.005708249, -0.008583200, -0.064278630, 0.006913832, -0.025652715, 0.040125755},
      {-0.013761772, -1.141184100, -1.478789960, 1.070849130, -0.016065189, 0.033222736},
      {0.211353344, -1.502441440, -1.850347140, 1.225728210, 0.411921982, -0.080677076},
      {0.254305462, -1.133936060, -1.132410160, 0.445610712, 0.102053134, 0.662164456},
      {-0.072820933, -1.746967270, -1.610399020, 0.862944961, -0.027186719, 0.241463805},
      {-0.055563386, -1.787785150, -1.610017550, 0.797712642, 0.228991981, -0.052681499},
      {0.212503847, -1.787403680, -1.610017550, 0.801145922, 0.220171457, -0.052681499},
      {0.429948942, -1.787403680, -1.610017550, 0.803434775, 0.205598418, -0.052681499},
      {0.154595189, -1.459334710, -1.994544900, 1.474831740, 0.153825776, -0.026603428},
      {-0.163710682, -1.470778970, -1.994544900, 1.475594690, 0.146539256, -0.026603428},
      {0.336374686, -1.771000230, -1.995307850, 1.081911920, 0.414222988, -0.394380933},
      {-0.024883302, -1.769092850, -1.995307850, 1.089159960, -0.101202421, 1.141157270},
      {0.087099004, -1.903372240, -1.992637520, 1.192921310, 0.281915126, 0.209249717},
      {0.143090157, -1.930075530, -1.890783550, 1.202458200, 0.280764623, 0.250667830},
      {0.081346489, -1.267071030, -0.947775998, 0.260213596, 0.031488941, 1.073661080},
      {0.012316300, -1.252574960, -1.036659800, 0.385719051, 0.212117935, -0.228708480},
      {0.112026572, -1.282711530, -1.590180820, 1.185291800, -0.014531185, 0.259488355},
      {0.093618522, -1.660753800, -1.827458610, 1.118152100, -0.037541247, 0.110306447},
      {0.081729990, -1.253337910, -0.879873350, 0.222828992, -0.154125566, 0.261405860},
      {-0.031402820, -1.158350500, -0.880636301, 0.538309270, 0.125830199, 0.888813576},
      {0.490542108, -1.159876400, -1.179331650, 0.775205585, 0.149223763, 0.328902044},
      {0.142323155, -0.711261158, -0.409132525, 0.214055055, 0.184122359, 0.216919738},
      {0.076360975, -1.028648810, -0.687228199, 0.216725383, 0.359382338, -0.018549906},
      {0.024588333, -1.657701990, -1.846913860, 1.203602620, -0.060551310, -0.052681499},
      {0.159964204, -2.044899670, -1.846913860, 0.941528923, 0.018833407, 0.051630786},
  }};

  std::vector<double> start(6, 0.0);
  double total_duration = 0.0;
  double maximum_duration = 0.0;
  for (std::size_t segment = 0; segment < targets.size(); ++segment)
  {
    const std::vector<double> target(
        targets[segment].begin(), targets[segment].end());
    JerkLimitedTransition transition(
        start, target, velocity, acceleration, jerk, 0.5);
    assert(transition.duration() >= 0.5);
    const auto first = transition.sample(0.0);
    const auto last = transition.sample(transition.duration());
    assert(first.position == start);
    assert(last.complete);
    for (std::size_t axis = 0; axis < 6; ++axis)
    {
      assert(std::abs(last.position[axis] - target[axis]) < 1.0e-9);
      assert(std::abs(last.velocity[axis]) < 1.0e-9);
      assert(std::abs(last.acceleration[axis]) < 1.0e-9);
    }

    std::vector<double> previous_acceleration(6, 0.0);
    constexpr double dt = 0.001;
    for (double time = 0.0; time <= transition.duration(); time += dt)
    {
      const auto sample = transition.sample(time);
      for (std::size_t axis = 0; axis < 6; ++axis)
      {
        assert(std::abs(sample.velocity[axis]) <= velocity[axis] + 1.0e-8);
        assert(std::abs(sample.acceleration[axis]) <= acceleration[axis] + 1.0e-8);
        if (time > 0.0)
        {
          const auto sampled_jerk =
              (sample.acceleration[axis] - previous_acceleration[axis]) / dt;
          assert(std::abs(sampled_jerk) <= jerk[axis] + 1.0e-5);
        }
        previous_acceleration[axis] = sample.acceleration[axis];
      }
    }
    std::cout << "segment=" << segment + 1
              << " duration_s=" << transition.duration() << '\n';
    total_duration += transition.duration();
    maximum_duration = std::max(maximum_duration, transition.duration());
    start = target;
  }
  std::cout << "segments=25 total_duration_s=" << total_duration
            << " maximum_duration_s=" << maximum_duration << '\n';
  return 0;
}

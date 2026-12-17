#include "../canvas.hpp"
#include <stdexcept>

using namespace wit_rebot_ht_shape_drawing;

int main()
{
  for (const auto * plane : {"front", "horizontal"}) {
    const auto frame = drawingFrame({0.40, -0.12, 0.20}, plane);
    const auto rotation = frame.toolOrientation();
    if (!(rotation * Eigen::Vector3d::UnitX()).isApprox(-frame.lift) ||
      !frame.horizontal.cross(frame.vertical).isApprox(
        frame.lift.z() > 0.5 ? frame.lift : -frame.lift) ||
      std::abs(rotation.toRotationMatrix().determinant() - 1) > 1e-9)
    {throw std::runtime_error("bad drawing axes");}
  }
  for (const auto * plane : {"front", "unsupported"}) {
    try {drawingFrame(Eigen::Vector3d::Zero(), plane);}
    catch (const std::invalid_argument &) {continue;}
    throw std::runtime_error("accepted invalid canvas");
  }
}

#pragma once

#include <Eigen/Geometry>
#include <stdexcept>
#include <string>

namespace wit_rebot_ht_shape_drawing
{
struct DrawingFrame
{
  Eigen::Vector3d horizontal;
  Eigen::Vector3d vertical;
  Eigen::Vector3d lift;

  // HT tcp_link points along local +X. Keep local +Y parallel to the sheet
  // when facing forward and preserve the natural wrist roll when facing down.
  Eigen::Quaterniond toolOrientation() const
  {
    const Eigen::Vector3d x = -lift;
    const Eigen::Vector3d y = lift.z() > 0.5 ? vertical : horizontal;
    Eigen::Matrix3d axes;
    axes.col(0) = x;
    axes.col(1) = y;
    axes.col(2) = x.cross(y);
    return Eigen::Quaterniond(axes).normalized();
  }
};

inline DrawingFrame drawingFrame(const Eigen::Vector3d & center, const std::string & plane)
{
  if (!center.allFinite()) {throw std::invalid_argument("画布中心无效");}
  if (plane == "horizontal") {
    return {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()};
  }
  if (plane != "front") {throw std::invalid_argument("画布方向仅支持 front 或 horizontal");}
  Eigen::Vector3d radial(center.x(), center.y(), 0.0);
  if (radial.norm() < 1e-6) {throw std::invalid_argument("竖直画布不能位于基座轴线上");}
  radial.normalize();
  return {Eigen::Vector3d(-radial.y(), radial.x(), 0.0), Eigen::Vector3d::UnitZ(), -radial};
}
}  // namespace wit_rebot_ht_shape_drawing

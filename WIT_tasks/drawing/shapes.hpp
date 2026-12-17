#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace wit_rebot_ht_shape_drawing
{

using Point2 = std::pair<double, double>;
using Stroke2 = std::vector<Point2>;
using Shape2 = std::vector<Stroke2>;

struct TextStrokeLabel
{
  char letter;
  std::size_t stroke_number;
};

struct SolidCell
{
  std::array<Point2, 4> corners;
  Point2 center;
};

using SolidText = std::vector<SolidCell>;

constexpr int kMaximumStrokeMarkers = 128;

Shape2 heartShape(int point_count);
Shape2 textShape(
  const std::string & input, std::vector<TextStrokeLabel> * stroke_labels = nullptr);
Shape2 alphabetInspectionShape();
Shape2 trueTypeTextShape(const std::string & input, const std::string & font_path);
SolidText filledTextShape(const Shape2 & contours, double physical_width, double physical_height);
Shape2 filledTextMotionShape(
  const Shape2 & contours, double physical_height, double brush_radius);

// Stroke order follows the SVG subpaths. X is right, Y is up. Each nonconstant
// axis maps to [-0.5, 0.5], leaving physical sizing to the canvas.
Shape2 svgShape(const std::string & path);

}  // namespace wit_rebot_ht_shape_drawing

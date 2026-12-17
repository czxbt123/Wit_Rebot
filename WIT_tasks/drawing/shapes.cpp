#include "shapes.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H
#include <libxml/parser.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string_view>

namespace wit_rebot_ht_shape_drawing
{

constexpr double kPi = 3.14159265358979323846;

Shape2 heartShape(int point_count)
{
  if (point_count < 20 || point_count > 4096) {
    throw std::invalid_argument("heart_points must be between 20 and 4096");
  }
  Stroke2 raw;
  raw.reserve(static_cast<std::size_t>(point_count + 1));
  for (int index = 0; index <= point_count; ++index) {
    const double t = 2.0 * kPi * static_cast<double>(index) / point_count;
    const double x = 16.0 * std::pow(std::sin(t), 3);
    const double y =
      13.0 * std::cos(t) - 5.0 * std::cos(2.0 * t) -
      2.0 * std::cos(3.0 * t) - std::cos(4.0 * t);
    raw.emplace_back(x, y);
  }

  const auto [min_x, max_x] = std::minmax_element(
    raw.begin(), raw.end(), [](const Point2 & lhs, const Point2 & rhs) {
      return lhs.first < rhs.first;
    });
  const auto [min_y, max_y] = std::minmax_element(
    raw.begin(), raw.end(), [](const Point2 & lhs, const Point2 & rhs) {
      return lhs.second < rhs.second;
    });
  const double x_mid = (min_x->first + max_x->first) * 0.5;
  const double y_mid = (min_y->second + max_y->second) * 0.5;
  const double x_span = max_x->first - min_x->first;
  const double y_span = max_y->second - min_y->second;
  for (auto & point : raw) {
    point.first = (point.first - x_mid) / x_span;
    point.second = (point.second - y_mid) / y_span;
  }
  return {raw};
}

Stroke2 ellipticArc(
  double center_x, double center_y, double radius_x, double radius_y,
  double start_angle, double end_angle, int segments = 32)
{
  segments = std::max(segments, 32);
  Stroke2 stroke;
  stroke.reserve(static_cast<std::size_t>(segments + 1));
  for (int index = 0; index <= segments; ++index) {
    const double ratio = static_cast<double>(index) / segments;
    const double angle = start_angle + ratio * (end_angle - start_angle);
    stroke.emplace_back(
      center_x + radius_x * std::cos(angle),
      center_y + radius_y * std::sin(angle));
  }
  return stroke;
}

void appendStroke(Stroke2 & target, const Stroke2 & source);

Stroke2 roundedRectangleGlyph()
{
  Stroke2 stroke{{0.25, 0.5}, {0.75, 0.5}};
  appendStroke(stroke, ellipticArc(0.75, 0.25, 0.25, 0.25, kPi / 2, 0, 6));
  stroke.emplace_back(1.0, -0.25);
  appendStroke(stroke, ellipticArc(0.75, -0.25, 0.25, 0.25, 0, -kPi / 2, 6));
  stroke.emplace_back(0.25, -0.5);
  appendStroke(stroke, ellipticArc(0.25, -0.25, 0.25, 0.25, -kPi / 2, -kPi, 6));
  stroke.emplace_back(0.0, 0.25);
  appendStroke(stroke, ellipticArc(0.25, 0.25, 0.25, 0.25, kPi, kPi / 2, 6));
  return stroke;
}

void appendStroke(Stroke2 & target, const Stroke2 & source)
{
  if (source.empty()) {
    return;
  }
  const std::size_t first = target.empty() ? 0 : 1;
  target.insert(target.end(), source.begin() + static_cast<std::ptrdiff_t>(first), source.end());
}

void appendCubic(
  Stroke2 & stroke, const Point2 & start, const Point2 & control1,
  const Point2 & control2, const Point2 & end, int segments = 24)
{
  segments = std::max(segments, 24);
  if (stroke.empty()) {
    stroke.push_back(start);
  }
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double one_minus_t = 1.0 - t;
    const double x =
      one_minus_t * one_minus_t * one_minus_t * start.first +
      3.0 * one_minus_t * one_minus_t * t * control1.first +
      3.0 * one_minus_t * t * t * control2.first +
      t * t * t * end.first;
    const double y =
      one_minus_t * one_minus_t * one_minus_t * start.second +
      3.0 * one_minus_t * one_minus_t * t * control1.second +
      3.0 * one_minus_t * t * t * control2.second +
      t * t * t * end.second;
    stroke.emplace_back(x, y);
  }
}

Shape2 letterGlyph(char letter)
{
  switch (letter) {
    case 'A': return {{{0, -0.5}, {0.5, 0.5}, {1, -0.5}}, {{0.25, 0}, {0.75, 0}}};
    case 'B': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 0.9, 0.25, kPi / 2, -kPi / 2));
        appendStroke(stroke, ellipticArc(0, -0.25, 0.95, 0.25, kPi / 2, -kPi / 2));
        return {stroke};
      }
    case 'C': return {ellipticArc(0.5, 0, 0.5, 0.5, kPi / 4, 7 * kPi / 4, 24)};
    case 'D': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0, 1.0, 0.5, kPi / 2, -kPi / 2, 24));
        return {stroke};
      }
    case 'E': return {{{1, 0.5}, {0, 0.5}, {0, -0.5}, {1, -0.5}}, {{0, 0}, {0.75, 0}}};
    case 'F': return {{{0, -0.5}, {0, 0.5}, {1, 0.5}}, {{0, 0}, {0.75, 0}}};
    case 'G': {
        auto curve = ellipticArc(0.5, 0, 0.5, 0.5, kPi / 4, 7 * kPi / 4, 24);
        curve.emplace_back(1, 0);
        curve.emplace_back(0.55, 0);
        return {curve};
      }
    case 'H': return {{{0, -0.5}, {0, 0.5}}, {{1, -0.5}, {1, 0.5}}, {{0, 0}, {1, 0}}};
    case 'I': return {{{0, 0.5}, {1, 0.5}}, {{0.5, 0.5}, {0.5, -0.5}},
        {{0, -0.5}, {1, -0.5}}};
    case 'J': {
        Stroke2 stroke{{0, 0.5}, {1, 0.5}, {1, -0.2}};
        appendCubic(stroke, {1, -0.2}, {1, -0.45}, {0.75, -0.5}, {0.5, -0.5});
        appendCubic(stroke, {0.5, -0.5}, {0.2, -0.5}, {0, -0.4}, {0, -0.2});
        return {stroke};
      }
    case 'K': return {{{0, -0.5}, {0, 0.5}}, {{1, 0.5}, {0, -0.05}, {1, -0.5}}};
    case 'L': return {{{0, 0.5}, {0, -0.5}, {1, -0.5}}};
    case 'M': return {{{0, -0.5}, {0, 0.5}, {0.5, -0.4}, {1, 0.5}, {1, -0.5}}};
    case 'N': return {{{0, -0.5}, {0, 0.5}, {1, -0.5}, {1, 0.5}}};
    case 'O': return {roundedRectangleGlyph()};
    case 'P': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 1.0, 0.25, kPi / 2, -kPi / 2, 20));
        return {stroke};
      }
    case 'Q': return {roundedRectangleGlyph(), {{0.6, -0.2}, {1, -0.55}}};
    case 'R': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 1.0, 0.25, kPi / 2, -kPi / 2, 20));
        return {stroke, {{0.55, 0}, {1, -0.5}}};
      }
    case 'S': {
        Stroke2 stroke;
        appendCubic(stroke, {1, 0.4}, {0.8, 0.55}, {0.15, 0.55}, {0.05, 0.25}, 10);
        appendCubic(stroke, {0.05, 0.25}, {-0.05, 0}, {0.25, 0}, {0.5, 0}, 8);
        appendCubic(stroke, {0.5, 0}, {0.8, 0}, {1.05, 0}, {0.95, -0.25}, 8);
        appendCubic(stroke, {0.95, -0.25}, {0.85, -0.55}, {0.2, -0.55}, {0, -0.4}, 10);
        return {stroke};
      }
    case 'T': return {{{0, 0.5}, {1, 0.5}}, {{0.5, 0.5}, {0.5, -0.5}}};
    case 'U': {
        Stroke2 stroke{{0, 0.5}, {0, -0.2}};
        appendStroke(stroke, ellipticArc(0.5, -0.2, 0.5, 0.3, kPi, 2 * kPi, 20));
        stroke.emplace_back(1, 0.5);
        return {stroke};
      }
    case 'V': return {{{0, 0.5}, {0.5, -0.5}, {1, 0.5}}};
    case 'W': return {{{0, 0.5}, {0.2, -0.5}, {0.5, 0}, {0.8, -0.5}, {1, 0.5}}};
    case 'X': return {{{0, 0.5}, {1, -0.5}}, {{1, 0.5}, {0, -0.5}}};
    case 'Y': return {{{0, 0.5}, {0.5, 0}, {1, 0.5}}, {{0.5, 0}, {0.5, -0.5}}};
    case 'Z': return {{{0, 0.5}, {1, 0.5}, {0, -0.5}, {1, -0.5}}};
    default: return {};
  }
}

Shape2 lowercaseGlyph(char letter)
{
  const auto loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi / 2, kPi / 2 - 2 * kPi, 48);
    };
  const auto open_loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi / 4, 7 * kPi / 4, 20);
    };
  const auto right_loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi, -kPi, 48);
    };

  switch (letter) {
    // Stroke 1: top start, one clockwise closed ellipse. Stroke 2: a separate
    // straight downstroke on its right, matching standard single-line writing.
    case 'a': return {loop(), {{0.9, 0.2}, {0.9, -0.36}}};
    case 'b': return {{{0.1, 0.5}, {0.1, -0.36}}, right_loop()};
    case 'c': return {open_loop()};
    case 'd': return {loop(), {{0.9, 0.5}, {0.9, -0.36}}};
    case 'e': {
        // Narrow, regular printed e: a short middle bar followed by one clean
        // outer arc. The upper counter is closed and the lower-right stays open.
        Stroke2 outer = ellipticArc(
          0.5, -0.07, 0.3, 0.29, 0.0, 7.0 * kPi / 4.0, 48);
        return {{{0.2, -0.07}, {0.8, -0.07}}, outer};
      }
    case 'f': {
        // The short top bar and perfectly straight stem are one continuous
        // first stroke. The shorter middle bar is the second stroke.
        return {{{0.68, 0.5}, {0.4, 0.5}, {0.4, -0.36}},
          {{0.2, 0.12}, {0.62, 0.12}}};
      }
    case 'g': {
        // A narrow regular upper bowl and a distinct lower descender. Stroke 1
        // omits the right joining arc; stroke 2 supplies it exactly once and
        // continues into the closed-looking lower hook without retracing.
        constexpr double center_y = -0.06;
        constexpr double radius_x = 0.3;
        constexpr double radius_y = 0.28;

        Stroke2 body = ellipticArc(
          0.5, center_y, radius_x, radius_y,
          -kPi / 3.0, -5.0 * kPi / 3.0, 48);

        Stroke2 hook = ellipticArc(
          0.5, center_y, radius_x, radius_y,
          kPi / 3.0, -kPi / 3.0, 32);
        const Point2 arc_end = hook.back();
        appendCubic(
          hook, arc_end, {0.79, -0.34}, {0.8, -0.52}, {0.64, -0.56}, 32);
        appendCubic(
          hook, {0.64, -0.56}, {0.51, -0.61}, {0.29, -0.57}, {0.22, -0.43}, 32);
        return {body, hook};
      }
    case 'h': {
        // Straight ascender plus a compact shoulder; avoid the former round n.
        Stroke2 arch;
        appendCubic(arch, {0.28, 0.12}, {0.38, 0.23}, {0.67, 0.23}, {0.72, 0.07}, 28);
        arch.emplace_back(0.72, -0.36);
        return {{{0.28, 0.5}, {0.28, -0.36}}, arch};
      }
    case 'i': return {{{0.5, 0.2}, {0.5, -0.36}}, {{0.5, 0.4}, {0.5, 0.46}}};
    case 'j': {
        Stroke2 hook{{0.62, 0.2}, {0.62, -0.3}};
        appendCubic(hook, {0.62, -0.3}, {0.6, -0.43}, {0.34, -0.46}, {0.24, -0.34}, 28);
        return {hook, {{0.62, 0.4}, {0.62, 0.46}}};
      }
    case 'k': return {
        {{0.28, 0.5}, {0.28, -0.36}},
        {{0.75, 0.2}, {0.28, -0.05}, {0.77, -0.36}}};
    case 'l': return {{{0.5, 0.5}, {0.5, -0.36}}};
    case 'm': {
        // Three non-overlapping straight strokes form two crisp shoulders.
        return {{{0.18, 0.2}, {0.18, -0.36}},
          {{0.18, 0.2}, {0.34, 0.2}, {0.45, 0.04}, {0.45, -0.36}},
          {{0.45, 0.2}, {0.61, 0.2}, {0.72, 0.04}, {0.72, -0.36}}};
      }
    case 'n': {
        return {{{0.2, 0.2}, {0.2, -0.36}},
          {{0.2, 0.2}, {0.42, 0.2}, {0.7, 0.02}, {0.7, -0.36}}};
      }
    case 'o': return {loop()};
    case 'p': {
        Stroke2 stem{{0.1, 0.2}, {0.1, -0.5}};
        return {stem, right_loop()};
      }
    case 'q': return {loop(), {{0.9, 0.2}, {0.9, -0.5}}};
    case 'r': {
        Stroke2 shoulder;
        appendCubic(shoulder, {0.12, 0.08}, {0.28, 0.25}, {0.65, 0.25}, {0.8, 0.08});
        return {{{0.12, 0.2}, {0.12, -0.36}}, shoulder};
      }
    case 's': {
        Stroke2 stroke;
        appendCubic(stroke, {0.86, 0.14}, {0.68, 0.26}, {0.18, 0.25}, {0.12, 0.08}, 8);
        appendCubic(stroke, {0.12, 0.08}, {0.05, -0.08}, {0.85, -0.05}, {0.88, -0.22}, 8);
        appendCubic(stroke, {0.88, -0.22}, {0.82, -0.42}, {0.25, -0.43}, {0.08, -0.3}, 8);
        return {stroke};
      }
    case 't': return {{{0.5, 0.48}, {0.5, -0.25}, {0.65, -0.36}, {0.85, -0.3}},
        {{0.18, 0.15}, {0.82, 0.15}}};
    case 'u': {
        Stroke2 stroke{{0.1, 0.2}, {0.1, -0.18}};
        appendCubic(stroke, {0.1, -0.18}, {0.1, -0.43}, {0.82, -0.43}, {0.88, -0.18});
        stroke.emplace_back(0.88, 0.2);
        return {stroke};
      }
    case 'v': return {{{0.05, 0.2}, {0.5, -0.36}, {0.95, 0.2}}};
    case 'w': return {{{0.02, 0.2}, {0.24, -0.36}, {0.5, 0.05}, {0.76, -0.36}, {0.98, 0.2}}};
    case 'x': return {{{0.08, 0.2}, {0.92, -0.36}}, {{0.92, 0.2}, {0.08, -0.36}}};
    case 'y': return {{{0.05, 0.2}, {0.5, -0.3}, {0.95, 0.2}}, {{0.5, -0.3}, {0.32, -0.5}}};
    case 'z': return {{{0.08, 0.2}, {0.92, 0.2}, {0.08, -0.36}, {0.92, -0.36}}};
    default: return {};
  }
}

Shape2 textShape(
  const std::string & input,
  std::vector<TextStrokeLabel> * stroke_labels)
{
  if (input.empty() || input.size() > 12) {
    throw std::invalid_argument("enter 1 to 12 English letters/spaces");
  }
  constexpr double glyph_width = 1.0;
  constexpr double gap = 0.18;
  const double total_width = input.size() * glyph_width + (input.size() - 1) * gap;
  Shape2 result;
  double cursor = 0.0;
  for (const unsigned char raw : input) {
    if (raw == ' ') {
      cursor += glyph_width + gap;
      continue;
    }
    auto glyph = std::islower(raw) ?
      lowercaseGlyph(static_cast<char>(raw)) : letterGlyph(static_cast<char>(raw));
    if (glyph.empty()) {
      throw std::invalid_argument("only English letters and spaces are supported");
    }
    for (std::size_t stroke_index = 0; stroke_index < glyph.size(); ++stroke_index) {
      auto stroke = std::move(glyph[stroke_index]);
      for (auto & point : stroke) {
        point.first = (cursor + point.first) / total_width - 0.5;
      }
      result.push_back(std::move(stroke));
      if (stroke_labels) {
        stroke_labels->push_back(
            {
              static_cast<char>(raw), stroke_index + 1});
      }
    }
    cursor += glyph_width + gap;
  }
  if (result.empty() || result.size() > static_cast<std::size_t>(kMaximumStrokeMarkers)) {
    throw std::invalid_argument("text has too many strokes");
  }
  return result;
}

Shape2 alphabetInspectionShape()
{
  constexpr double glyph_width = 1.0;
  constexpr double gap = 0.22;
  constexpr double row_scale = 0.30;
  constexpr double upper_row_y = 0.22;
  constexpr double lower_row_y = -0.22;
  const std::string uppercase = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  const std::string lowercase = "abcdefghijklmnopqrstuvwxyz";
  const double total_width =
    uppercase.size() * glyph_width + (uppercase.size() - 1) * gap;
  Shape2 result;

  const auto append_row = [&](const std::string & letters, double row_y) {
      double cursor = 0.0;
      for (const unsigned char raw : letters) {
        auto glyph = std::islower(raw) ?
          lowercaseGlyph(static_cast<char>(raw)) : letterGlyph(static_cast<char>(raw));
        for (auto stroke : glyph) {
          for (auto & point : stroke) {
            point.first = (cursor + point.first) / total_width - 0.5;
            point.second = row_y + row_scale * point.second;
          }
          result.push_back(std::move(stroke));
        }
        cursor += glyph_width + gap;
      }
    };
  append_row(uppercase, upper_row_y);
  append_row(lowercase, lower_row_y);
  if (result.empty() || result.size() > static_cast<std::size_t>(kMaximumStrokeMarkers)) {
    throw std::runtime_error("alphabet inspection sheet has too many strokes");
  }
  return result;
}

struct FontOutlineContext
{
  Shape2 strokes;
  Stroke2 current;
  double offset_x{0.0};
};

void finishFontContour(FontOutlineContext & context)
{
  if (context.current.size() >= 2) {
    if (context.current.front() != context.current.back()) {
      context.current.push_back(context.current.front());
    }
    context.strokes.push_back(std::move(context.current));
  }
  context.current.clear();
}

int fontMoveTo(const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  finishFontContour(context);
  context.current.emplace_back(context.offset_x + to->x, to->y);
  return 0;
}

int fontLineTo(const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  context.current.emplace_back(context.offset_x + to->x, to->y);
  return 0;
}

int fontConicTo(const FT_Vector * control, const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  const Point2 start = context.current.back();
  const Point2 control_point(context.offset_x + control->x, control->y);
  const Point2 end(context.offset_x + to->x, to->y);
  constexpr int segments = 20;
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double u = 1.0 - t;
    context.current.emplace_back(
      u * u * start.first + 2.0 * u * t * control_point.first + t * t * end.first,
      u * u * start.second + 2.0 * u * t * control_point.second + t * t * end.second);
  }
  return 0;
}

int fontCubicTo(
  const FT_Vector * control1, const FT_Vector * control2,
  const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  const Point2 start = context.current.back();
  const Point2 first(context.offset_x + control1->x, control1->y);
  const Point2 second(context.offset_x + control2->x, control2->y);
  const Point2 end(context.offset_x + to->x, to->y);
  constexpr int segments = 24;
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double u = 1.0 - t;
    context.current.emplace_back(
      u * u * u * start.first + 3.0 * u * u * t * first.first +
      3.0 * u * t * t * second.first + t * t * t * end.first,
      u * u * u * start.second + 3.0 * u * u * t * first.second +
      3.0 * u * t * t * second.second + t * t * t * end.second);
  }
  return 0;
}

Shape2 trueTypeTextShape(const std::string & input, const std::string & font_path)
{
  if (input.empty() || input.size() > 12) {
    throw std::invalid_argument("enter 1 to 12 English letters/spaces");
  }
  for (const unsigned char character : input) {
    if (character != ' ' && !std::isalpha(character)) {
      throw std::invalid_argument("only English letters and spaces are supported");
    }
  }

  FT_Library library = nullptr;
  if (FT_Init_FreeType(&library) != 0) {
    throw std::runtime_error("failed to initialize FreeType");
  }
  FT_Face face = nullptr;
  if (FT_New_Face(library, font_path.c_str(), 0, &face) != 0) {
    FT_Done_FreeType(library);
    throw std::runtime_error("failed to load font: " + font_path);
  }

  FontOutlineContext context;
  double pen_x = 0.0;
  FT_Outline_Funcs functions{};
  functions.move_to = fontMoveTo;
  functions.line_to = fontLineTo;
  functions.conic_to = fontConicTo;
  functions.cubic_to = fontCubicTo;
  functions.shift = 0;
  functions.delta = 0;

  bool failed = false;
  for (const unsigned char character : input) {
    if (FT_Load_Char(face, character, FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP) != 0) {
      failed = true;
      break;
    }
    context.offset_x = pen_x;
    if (face->glyph->format == FT_GLYPH_FORMAT_OUTLINE) {
      if (FT_Outline_Decompose(&face->glyph->outline, &functions, &context) != 0) {
        failed = true;
        break;
      }
      finishFontContour(context);
    }
    // With FT_LOAD_NO_SCALE, horiAdvance is consistently expressed in font
    // units and preserves the font's designed spacing between glyphs.
    pen_x += face->glyph->metrics.horiAdvance;
  }

  double cap_height = 0.0;
  if (FT_Load_Char(face, 'H', FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP) == 0) {
    FT_BBox box;
    FT_Outline_Get_CBox(&face->glyph->outline, &box);
    cap_height = static_cast<double>(box.yMax);
  }
  FT_Done_Face(face);
  FT_Done_FreeType(library);
  if (failed || context.strokes.empty() || cap_height <= 0.0) {
    throw std::runtime_error("failed to extract TrueType letter outlines");
  }

  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  for (const auto & stroke : context.strokes) {
    for (const auto & point : stroke) {
      min_x = std::min(min_x, point.first);
      max_x = std::max(max_x, point.first);
    }
  }
  const double width = max_x - min_x;
  if (width <= 1e-9) {
    throw std::runtime_error("font outline has zero width");
  }
  for (auto & stroke : context.strokes) {
    for (auto & point : stroke) {
      point.first = (point.first - min_x) / width - 0.5;
      point.second = point.second / cap_height - 0.5;
    }
  }
  return context.strokes;
}

SolidText filledTextShape(const Shape2 & contours, double physical_width, double physical_height)
{
  if (contours.empty() || physical_width <= 0.0 || physical_height <= 0.0) {
    throw std::invalid_argument("cannot fill empty text contours");
  }

  double minimum_y = std::numeric_limits<double>::infinity();
  double maximum_y = -std::numeric_limits<double>::infinity();
  for (const auto & contour : contours) {
    for (const auto & point : contour) {
      minimum_y = std::min(minimum_y, point.second);
      maximum_y = std::max(maximum_y, point.second);
    }
  }
  if (!(maximum_y > minimum_y)) {
    throw std::runtime_error("font contours have zero height");
  }

  // A 0.12 mm row height is below a visible pixel at normal RViz viewing
  // distances, so curved DejaVu Sans edges remain smooth. Short horizontal
  // cells let the physical TCP progressively recolor only the touched area.
  constexpr double target_row_height = 0.00012;
  constexpr double target_cell_width = 0.00050;
  const int row_count = std::max(
    1, static_cast<int>(std::ceil(
      (maximum_y - minimum_y) * physical_height / target_row_height)));
  const double row_height = (maximum_y - minimum_y) / row_count;
  const double maximum_cell_width = target_cell_width / physical_width;

  SolidText result;
  std::vector<double> intersections;
  for (int row = 0; row < row_count; ++row) {
    const double bottom = minimum_y + row * row_height;
    const double top = bottom + row_height;
    const double scan_y = 0.5 * (bottom + top);
    intersections.clear();
    for (const auto & contour : contours) {
      for (std::size_t index = 1; index < contour.size(); ++index) {
        const auto & first = contour[index - 1];
        const auto & second = contour[index];
        // Half-open edge test avoids counting a contour vertex twice.
        if (!((first.second <= scan_y && second.second > scan_y) ||
          (second.second <= scan_y && first.second > scan_y)))
        {
          continue;
        }
        const double ratio =
          (scan_y - first.second) / (second.second - first.second);
        intersections.push_back(first.first + ratio * (second.first - first.first));
      }
    }
    std::sort(intersections.begin(), intersections.end());
    // TrueType contours use non-zero winding, but DejaVu Sans contours do not
    // self-intersect; even/odd scanline pairs correctly preserve counters in
    // letters such as a, b, d, e, o, p and q.
    for (std::size_t index = 1; index < intersections.size(); index += 2) {
      const double left = intersections[index - 1];
      const double right = intersections[index];
      if (right - left <= 1e-9) {
        continue;
      }
      const int column_count = std::max(
        1, static_cast<int>(std::ceil((right - left) / maximum_cell_width)));
      const double cell_width = (right - left) / column_count;
      for (int column = 0; column < column_count; ++column) {
        const double cell_left = left + column * cell_width;
        const double cell_right = cell_left + cell_width;
        result.push_back(
          {{
            Point2{cell_left, bottom}, Point2{cell_right, bottom},
            Point2{cell_right, top}, Point2{cell_left, top}},
            Point2{0.5 * (cell_left + cell_right), scan_y}});
      }
    }
  }
  if (result.empty()) {
    throw std::runtime_error("failed to rasterize filled TrueType text");
  }
  return result;
}

Shape2 filledTextMotionShape(
  const Shape2 & contours, double physical_height, double brush_radius)
{
  if (contours.empty() || physical_height <= 0.0 || brush_radius <= 0.0) {
    throw std::invalid_argument("cannot create a filled text motion path");
  }

  double minimum_y = std::numeric_limits<double>::infinity();
  double maximum_y = -std::numeric_limits<double>::infinity();
  for (const auto & contour : contours) {
    for (const auto & point : contour) {
      minimum_y = std::min(minimum_y, point.second);
      maximum_y = std::max(maximum_y, point.second);
    }
  }
  const double physical_span = (maximum_y - minimum_y) * physical_height;
  if (physical_span <= 0.0) {
    throw std::runtime_error("font contours have zero height");
  }

  // Adjacent passes overlap their visual brush footprints. This makes the TCP
  // sweep through the glyph interior instead of tracing its two boundaries.
  const int row_count = std::max(
    1, static_cast<int>(std::ceil(physical_span / (brush_radius * 1.35))));
  const double row_height = (maximum_y - minimum_y) / row_count;
  Shape2 result;
  std::vector<std::pair<double, double>> intervals;
  std::vector<double> intersections;
  for (int row = 0; row < row_count; ++row) {
    const double scan_y = minimum_y + (static_cast<double>(row) + 0.5) * row_height;
    intersections.clear();
    for (const auto & contour : contours) {
      for (std::size_t index = 1; index < contour.size(); ++index) {
        const auto & first = contour[index - 1];
        const auto & second = contour[index];
        if (!((first.second <= scan_y && second.second > scan_y) ||
          (second.second <= scan_y && first.second > scan_y)))
        {
          continue;
        }
        const double ratio =
          (scan_y - first.second) / (second.second - first.second);
        intersections.push_back(first.first + ratio * (second.first - first.first));
      }
    }
    std::sort(intersections.begin(), intersections.end());
    intervals.clear();
    for (std::size_t index = 1; index < intersections.size(); index += 2) {
      if (intersections[index] - intersections[index - 1] > 1e-9) {
        intervals.emplace_back(intersections[index - 1], intersections[index]);
      }
    }

    // Alternate both interval order and travel direction to reduce pen-up
    // repositioning while never drawing across a letter hole or between glyphs.
    if (row % 2 == 0) {
      for (const auto & interval : intervals) {
        result.push_back(
            {
              Point2{interval.first, scan_y}, Point2{interval.second, scan_y}});
      }
    } else {
      for (auto interval = intervals.rbegin(); interval != intervals.rend(); ++interval) {
        result.push_back(
            {
              Point2{interval->second, scan_y}, Point2{interval->first, scan_y}});
      }
    }
  }
  if (result.empty()) {
    throw std::runtime_error("failed to create filled text motion paths");
  }
  return result;
}

namespace
{

constexpr std::size_t kMaxSvgBytes = 64 * 1024;
constexpr std::size_t kMaxSvgPoints = 4096;

// Parse an ordered centerline path, with one pen lift per moveto. Unsupported
// commands fail the whole job so a partial drawing can never be executed.
class SvgPath
{
public:
  explicit SvgPath(std::string_view data) : data_(data) {}

  void appendTo(Shape2 & shape, std::size_t & point_count)
  {
    char command = 0;
    Point2 cursor{};
    Stroke2 stroke;
    auto finish = [&]() {
        stroke.erase(std::unique(stroke.begin(), stroke.end()), stroke.end());
        if (stroke.size() < 2 || shape.size() >= kMaximumStrokeMarkers) {
          throw std::invalid_argument("SVG contains an empty stroke or exceeds 128 strokes");
        }
        shape.push_back(std::move(stroke));
        stroke.clear();
      };

    skipSpaces();
    if (data_.empty()) {
      throw std::invalid_argument("SVG path has no data");
    }
    while (!data_.empty()) {
      if (std::isalpha(static_cast<unsigned char>(data_.front()))) {
        command = data_.front();
        data_.remove_prefix(1);
        allow_comma_ = false;
      }
      const bool relative = std::islower(static_cast<unsigned char>(command));
      const int op = std::toupper(static_cast<unsigned char>(command));
      if (stroke.empty() && op != 'M') {
        throw std::invalid_argument("SVG subpath must begin with M or m");
      }
      const auto point = [&]() {
          Point2 p{number(), number()};
          if (relative) {
            p.first += cursor.first;
            p.second += cursor.second;
          }
          return p;
        };
      if (op == 'M' && !stroke.empty()) {finish();}
      const auto count_before = stroke.size();
      switch (op) {
        case 'M':
          command = relative ? 'l' : 'L';  // Additional coordinate pairs imply lineto.
          [[fallthrough]];
        case 'L': stroke.push_back(point()); break;
        case 'H':
          stroke.emplace_back(number() + (relative ? cursor.first : 0.0), cursor.second);
          break;
        case 'V':
          stroke.emplace_back(cursor.first, number() + (relative ? cursor.second : 0.0));
          break;
        case 'Q':
        case 'C': {
            auto a = point();
            auto b = point();
            auto end = b;
            if (op == 'Q') {
              // Degree elevation preserves the quadratic exactly.
              b = {(2 * a.first + end.first) / 3, (2 * a.second + end.second) / 3};
              a = {(2 * a.first + cursor.first) / 3, (2 * a.second + cursor.second) / 3};
            } else {
              end = point();
            }
            appendCubic(stroke, cursor, a, b, end);
            break;
          }
        case 'Z':
          stroke.push_back(stroke.front());
          command = 0;
          break;
        default: throw std::invalid_argument("SVG supports M L H V C Q Z and relative forms only");
      }
      point_count += stroke.size() - count_before;
      if (point_count > kMaxSvgPoints) {
        throw std::invalid_argument("SVG exceeds 4096 sampled points");
      }
      cursor = stroke.back();
      if (op == 'Z') {finish();}
      skipSpaces();
    }
    if (!stroke.empty()) {finish();}
  }

private:
  void skipSpaces()
  {
    const auto offset = data_.find_first_not_of(" \r\n\t");
    data_.remove_prefix(std::min(offset, data_.size()));
  }

  double number()
  {
    skipSpaces();
    if (allow_comma_ && data_.starts_with(',')) {
      data_.remove_prefix(1);
      skipSpaces();
    }
    allow_comma_ = true;
    if (data_.starts_with('+')) {
      data_.remove_prefix(1);
      if (data_.starts_with('-')) {throw std::invalid_argument("Invalid SVG number");}
    }
    double value = 0;
    const auto result = std::from_chars(data_.data(), data_.data() + data_.size(), value);
    if (result.ec != std::errc{} || !std::isfinite(value) || std::abs(value) > 1e6) {
      throw std::invalid_argument("Missing or out-of-range SVG coordinate");
    }
    data_.remove_prefix(result.ptr - data_.data());
    return value;
  }

  std::string_view data_;
  bool allow_comma_ = false;
};

void readSvgPaths(xmlNode * node, Shape2 & shape, std::size_t & points, unsigned depth = 0)
{
  if (depth > 8 ||
    (node->ns && !xmlStrEqual(node->ns->href, BAD_CAST "http://www.w3.org/2000/svg")))
  {
    throw std::invalid_argument("Unsupported SVG namespace or nesting depth");
  }
  const std::string_view tag(reinterpret_cast<const char *>(node->name));
  if (depth == 0 ? tag != "svg" : (tag != "path" && tag != "g")) {
    throw std::invalid_argument("Only svg, g and path elements are supported");
  }
  for (auto * attr = node->properties; attr; attr = attr->next) {
    const std::string_view key(reinterpret_cast<const char *>(attr->name));
    if (attr->ns || !(key == "id" || key == "fill" || key == "stroke" || key == "stroke-width" ||
      (tag == "path" && key == "d") ||
      (depth == 0 && (key == "viewBox" || key == "width" || key == "height" || key == "version"))))
    {
      throw std::invalid_argument("Flatten SVG transforms and styles before drawing");
    }
  }
  if (tag == "path") {
    std::unique_ptr<xmlChar, xmlFreeFunc> data(xmlGetProp(node, BAD_CAST "d"), xmlFree);
    if (!data || node->children) {throw std::invalid_argument("Invalid SVG path element");}
    SvgPath(reinterpret_cast<const char *>(data.get())).appendTo(shape, points);
    return;
  }
  for (auto * child = node->children; child; child = child->next) {
    if (child->type == XML_COMMENT_NODE) {continue;}
    if (child->type != XML_ELEMENT_NODE) {throw std::invalid_argument("Invalid SVG child");}
    readSvgPaths(child, shape, points, depth + 1);
  }
}

}  // namespace

Shape2 svgShape(const std::string & path)
{
  if (!std::filesystem::is_regular_file(path)) {
    throw std::invalid_argument("SVG must be a local file");
  }
  std::ifstream stream(path, std::ios::binary);
  std::string data(kMaxSvgBytes + 1, '\0');
  stream.read(data.data(), data.size());
  data.resize(stream.gcount());
  // Read bounded text ourselves so the XML library never opens a URI, expands
  // compressed input, or processes an external document definition.
  if (!stream.eof() || data.empty() || data.size() > kMaxSvgBytes ||
    data.find('\0') != std::string::npos || data.find("<!DOCTYPE") != std::string::npos)
  {
    throw std::invalid_argument("SVG must be UTF-8 without DTD and at most 64 KiB");
  }
  std::unique_ptr<xmlDoc, decltype(&xmlFreeDoc)> doc(
    xmlReadMemory(data.data(), static_cast<int>(data.size()), nullptr, "UTF-8",
      XML_PARSE_NONET | XML_PARSE_NOBLANKS | XML_PARSE_NOERROR | XML_PARSE_NOWARNING), xmlFreeDoc);
  auto * root = doc ? xmlDocGetRootElement(doc.get()) : nullptr;
  if (!root || doc->intSubset || doc->extSubset) {
    throw std::invalid_argument("Invalid SVG document");
  }

  Shape2 shape;
  std::size_t points = 0;
  readSvgPaths(root, shape, points);
  if (shape.empty()) {throw std::invalid_argument("SVG has no drawable paths");}

  auto [left, top] = shape.front().front();
  double right = left, bottom = top;
  for (const auto & stroke : shape) {
    for (const auto & [x, y] : stroke) {
      left = std::min(x, left);
      right = std::max(x, right);
      top = std::min(y, top);
      bottom = std::max(y, bottom);
    }
  }
  // Invert the screen Y axis. Keep a purely horizontal or vertical line centered.
  for (auto & stroke : shape) {
    for (auto & [x, y] : stroke) {
      x = right > left ? (x - left) / (right - left) - 0.5 : 0.0;
      y = bottom > top ? 0.5 - (y - top) / (bottom - top) : 0.0;
    }
  }
  return shape;
}

}  // namespace wit_rebot_ht_shape_drawing

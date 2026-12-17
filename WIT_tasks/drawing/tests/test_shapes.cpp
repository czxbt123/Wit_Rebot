#include "../shapes.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <unistd.h>

namespace draw = wit_rebot_ht_shape_drawing;
namespace fs = std::filesystem;

namespace
{

void check(bool ok, const std::string & message)
{
  if (!ok) {throw std::runtime_error(message);}
}

template<class Function>
void rejected(Function input)
{
  try {
    input();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("invalid drawing was accepted");
}

struct Sample
{
  std::string path = (fs::temp_directory_path() / "wit-drawing-XXXXXX").string();

  Sample()
  {
    int fd = mkstemp(path.data());
    check(fd >= 0, "unable to create temporary SVG");
    close(fd);
  }
  ~Sample() {std::error_code error; fs::remove(path, error);}

  draw::Shape2 read(const std::string & svg) const
  {
    std::ofstream(path) << svg;
    return draw::svgShape(path);
  }
};

}  // namespace

int main()
{
  const auto heart = draw::heartShape(80);
  check(heart.size() == 1 && heart.front().size() == 81, "heart resolution");
  rejected([] {draw::heartShape(19);});
  rejected([] {draw::heartShape(4097);});
  std::vector<draw::TextStrokeLabel> labels;
  auto wit = draw::textShape("WIT", &labels);
  check(wit.size() == 6 && labels.size() == 6 && labels.back().letter == 'T', "WIT strokes");
  check(draw::alphabetInspectionShape().size() >= 52, "incomplete alphabet");
  rejected([] {draw::textShape("WIT123");});

  const fs::path logo = fs::path(__FILE__).parent_path().parent_path() / "wit_logo.svg";
  const auto strokes = draw::svgShape(logo.string());
  check(strokes.size() == 6, "logo stroke count");
  for (const auto & stroke : strokes) {
    check(stroke.front() == stroke.back(), "logo must have closed contours");
    for (const auto & [x, y] : stroke) {
      check(std::abs(x) <= .5 && std::abs(y) <= .5, "logo outside canvas");
    }
  }
  const Sample sample;
  auto rectangle = sample.read("<svg><g><path d='m0,0 10,0 v4 h-10 z M0 0 L10 4'/></g></svg>");
  check(rectangle == draw::Shape2{
      {{-.5,.5}, {.5,.5}, {.5,-.5}, {-.5,-.5}, {-.5,.5}}, {{-.5,.5}, {.5,-.5}}},
    "SVG coordinates, closure or stroke order");
  auto curves = sample.read("<svg><path d='M+1 1e0 q2 -2 4 0 c2,0 1,2 4,0'/></svg>");
  check(curves.size() == 1 && curves.front().size() == 49 &&
    curves.front()[12].second > 0 && curves.front()[36].second < 0, "curve sampling and Y inversion");
  check(sample.read("<svg><path d='M1 2 V 3'/></svg>") == draw::Shape2{{{0,.5}, {0,-.5}}},
    "vertical line");
  check(sample.read("<svg><path d='M0 1 H2'/></svg>") == draw::Shape2{{{-.5,0}, {.5,0}}},
    "horizontal line");

  for (const auto * bad : {
      "", "<svg/>", "<svg><path d='L0 0'/></svg>", "<svg><path d='M0 0 L0 0'/></svg>",
      "<svg><path d='M0 0 L1'/></svg>", "<svg><path d='M0 0 H1e999'/></svg>",
      "<svg><path d='M0 0 H-Inf'/></svg>", "<svg><path d='M0 0 H1 A2 2 0 0 1 7 8'/></svg>",
      "<svg><path d='M0 0 H1'/><rect/></svg>", "<svg><path d='M0 0 H1' transform='scale(2)'/></svg>",
      "<svg><script/></svg>", "<!DOCTYPE svg><svg><path d='M0 0 H1'/></svg>"})
  {
    rejected([&]() {sample.read(bad);});
  }
  rejected([&]() {sample.read("<svg><path d='M0 0 H1'/>" + std::string(65536, ' ') + "</svg>");});
  std::string many = "<svg><path d='";
  for (int i = 0; i < 129; ++i) {many += "M0 0 H1 ";}
  rejected([&]() {sample.read(many + "'/></svg>");});
  many = "<svg><path d='M0 0 ";
  for (int i = 0; i < 171; ++i) {many += "q1 2 3 4 ";}
  rejected([&]() {sample.read(many + "'/></svg>");});
  std::cout << "Drawing shapes and SVG checks passed\n";
}

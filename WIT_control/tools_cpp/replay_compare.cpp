#include "wit/control/gravity/gravity_feedforward.hpp"
#ifdef WIT_WITH_PINOCCHIO
#include "wit/pinocchio/gravity_model.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::vector<std::string> parseCsvLine(const std::string& line) {
  std::vector<std::string> fields;
  std::string field;
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char ch = line[i];
    if (ch == '"') {
      if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
        field.push_back('"');
        ++i;
      } else {
        quoted = !quoted;
      }
    } else if (ch == ',' && !quoted) {
      fields.push_back(field);
      field.clear();
    } else {
      field.push_back(ch);
    }
  }
  if (quoted) {
    throw std::runtime_error("unterminated CSV quote");
  }
  fields.push_back(field);
  return fields;
}

std::vector<double> parseVector(std::string value) {
  value.erase(std::remove_if(value.begin(), value.end(), [](unsigned char c) {
    return c == '(' || c == ')' || c == '[' || c == ']' || c == ' ';
  }), value.end());
  if (value.empty()) {
    return {};
  }
  std::vector<double> output;
  std::stringstream stream(value);
  std::string token;
  while (std::getline(stream, token, ',')) {
    output.push_back(std::stod(token));
  }
  return output;
}

std::vector<double> defaultLimits(std::size_t axes) {
  switch (axes) {
    case 6: return {6.0, 9.0, 9.0, 3.0, 3.0, 3.0};   // J1..J6
    case 5: return {9.0, 9.0, 3.0, 3.0, 3.0};        // J2..J6
    case 4: return {9.0, 9.0, 3.0, 3.0};             // J2..J5
    case 3: return {9.0, 9.0, 3.0};                  // J2..J4
    case 2: return {9.0, 3.0};                       // J3..J4
    case 1: return {3.0};                            // J4
    default: throw std::runtime_error("unsupported replay axis count");
  }
}

std::size_t defaultJ4Index(std::size_t axes) {
  switch (axes) {
    case 6: return 3;
    case 5: return 2;
    case 4: return 2;
    case 3: return 2;
    case 2: return 1;
    case 1: return 0;
    default: throw std::runtime_error("unsupported replay axis count");
  }
}

std::string jsonEscape(const std::string& value) {
  std::string output;
  for (const auto ch : value) {
    if (ch == '\\' || ch == '"') output.push_back('\\');
    output.push_back(ch);
  }
  return output;
}

void printVector(const std::vector<double>& values) {
  std::cout << '[';
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) std::cout << ',';
    std::cout << std::setprecision(12) << values[i];
  }
  std::cout << ']';
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: wit_replay_compare CSV [--tolerance VALUE] "
                 "[--urdf PATH]\n";
    return 2;
  }
  const std::string csv_path = argv[1];
  double tolerance = 1e-10;
  std::string urdf_path;
  for (int index = 2; index < argc; ++index) {
    const std::string option = argv[index];
    if (index + 1 >= argc) {
      std::cerr << "missing value for option: " << option << '\n';
      return 2;
    }
    if (option == "--tolerance") {
      tolerance = std::stod(argv[++index]);
    } else if (option == "--urdf") {
      urdf_path = argv[++index];
    } else {
      std::cerr << "unknown option: " << option << '\n';
      return 2;
    }
  }

  try {
    std::ifstream input(csv_path);
    if (!input) {
      throw std::runtime_error("cannot open replay CSV");
    }
    std::string line;
    if (!std::getline(input, line)) {
      throw std::runtime_error("replay CSV is empty");
    }
    const auto header = parseCsvLine(line);
    std::map<std::string, std::size_t> columns;
    for (std::size_t i = 0; i < header.size(); ++i) columns[header[i]] = i;
    for (const auto* required : {
             "model_torques_nm", "command_torques_nm", "applied_tau_scales",
             "j4_effective_torque_bias_nm", "j4_hold_integral_nm"}) {
      if (columns.count(required) == 0) {
        throw std::runtime_error(std::string("missing CSV column: ") + required);
      }
    }

    std::size_t samples = 0;
    std::size_t axes = 0;
    std::size_t mismatches = 0;
    std::size_t invalid_rows = 0;
    std::vector<double> max_error;
    std::vector<double> squared_error;
    std::vector<double> max_recorded_abs;
    std::vector<double> min_scale;
    std::vector<double> max_scale;
    std::size_t hold_samples = 0;
    std::unique_ptr<wit::control::GravityFeedforwardController> controller;
    std::vector<double> previous_positions;
    std::size_t gravity_samples = 0;
    std::size_t gravity_mismatch_rows = 0;
    std::vector<double> gravity_max_error;
    std::vector<double> gravity_squared_error;
#ifdef WIT_WITH_PINOCCHIO
    std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model;
    if (!urdf_path.empty()) {
      gravity_model =
          std::make_unique<wit::pinocchio::PinocchioGravityModel>(urdf_path);
    }
#else
    if (!urdf_path.empty()) {
      throw std::runtime_error(
          "this replay binary was built without WIT_WITH_PINOCCHIO");
    }
#endif

    while (std::getline(input, line)) {
      if (line.empty()) continue;
      const auto fields = parseCsvLine(line);
      if (fields.size() != header.size()) {
        ++invalid_rows;
        continue;
      }
      const auto gravity = parseVector(fields[columns.at("model_torques_nm")]);
      const auto recorded = parseVector(fields[columns.at("command_torques_nm")]);
      const auto scales = parseVector(fields[columns.at("applied_tau_scales")]);
      const auto positions = columns.count("positions_rad") != 0
                                 ? parseVector(fields[columns.at("positions_rad")])
                                 : std::vector<double>{};
      if (!controller) {
        axes = gravity.size();
        controller = std::make_unique<wit::control::GravityFeedforwardController>(
            defaultLimits(axes), defaultJ4Index(axes));
        max_error.assign(axes, 0.0);
        squared_error.assign(axes, 0.0);
        max_recorded_abs.assign(axes, 0.0);
        min_scale.assign(axes, std::numeric_limits<double>::infinity());
        max_scale.assign(axes, -std::numeric_limits<double>::infinity());
        gravity_max_error.assign(axes, 0.0);
        gravity_squared_error.assign(axes, 0.0);
      }
      if (gravity.size() != axes || recorded.size() != axes ||
          scales.size() != axes) {
        ++invalid_rows;
        continue;
      }
      const auto bias = std::stod(
          fields[columns.at("j4_effective_torque_bias_nm")]);
      const auto integral = std::stod(
          fields[columns.at("j4_hold_integral_nm")]);
      const auto replayed = controller->compute(gravity, scales, bias, integral);
      bool row_mismatch = false;
      for (std::size_t i = 0; i < axes; ++i) {
        const auto error = std::abs(replayed[i] - recorded[i]);
        max_error[i] = std::max(max_error[i], error);
        squared_error[i] += error * error;
        max_recorded_abs[i] = std::max(max_recorded_abs[i], std::abs(recorded[i]));
        min_scale[i] = std::min(min_scale[i], scales[i]);
        max_scale[i] = std::max(max_scale[i], scales[i]);
        row_mismatch = row_mismatch || error > tolerance;
      }
      if (columns.count("j4_hold_active") != 0) {
        const auto& active = fields[columns.at("j4_hold_active")];
        if (active == "True" || active == "true" || active == "1") {
          ++hold_samples;
        }
      }

#ifdef WIT_WITH_PINOCCHIO
      // The Python loop computes g(q) from the previous feedback snapshot,
      // sends the MIT command, then logs the newly received position. Thus
      // row N's gravity must be compared against row N-1's positions.
      if (gravity_model && axes == 6 && previous_positions.size() == 6) {
        std::vector<double> q(gravity_model->degreesOfFreedom(), 0.0);
        if (q.size() < 6) {
          throw std::runtime_error("Pinocchio model has fewer than six arm axes");
        }
        std::copy(previous_positions.begin(), previous_positions.end(), q.begin());
        const auto cpp_gravity = gravity_model->gravity(q);
        bool gravity_row_mismatch = false;
        for (std::size_t i = 0; i < axes; ++i) {
          const auto error = std::abs(cpp_gravity[i] - gravity[i]);
          gravity_max_error[i] = std::max(gravity_max_error[i], error);
          gravity_squared_error[i] += error * error;
          gravity_row_mismatch = gravity_row_mismatch || error > tolerance;
        }
        if (gravity_row_mismatch) ++gravity_mismatch_rows;
        ++gravity_samples;
      }
#endif
      if (positions.size() == axes) previous_positions = positions;
      if (row_mismatch) ++mismatches;
      ++samples;
    }
    if (!controller || samples == 0) {
      throw std::runtime_error("replay CSV contains no valid samples");
    }
    std::vector<double> rmse(axes);
    std::vector<double> gravity_rmse(axes, 0.0);
    for (std::size_t i = 0; i < axes; ++i) {
      rmse[i] = std::sqrt(squared_error[i] / static_cast<double>(samples));
      if (gravity_samples > 0) {
        gravity_rmse[i] = std::sqrt(
            gravity_squared_error[i] / static_cast<double>(gravity_samples));
      }
    }
    const auto global_max = *std::max_element(max_error.begin(), max_error.end());

    std::cout << "{\n"
              << "  \"source\": \"" << jsonEscape(csv_path) << "\",\n"
              << "  \"samples\": " << samples << ",\n"
              << "  \"axes\": " << axes << ",\n"
              << "  \"invalid_rows\": " << invalid_rows << ",\n"
              << "  \"tolerance_nm\": " << std::setprecision(12) << tolerance << ",\n"
              << "  \"mismatch_rows\": " << mismatches << ",\n"
              << "  \"global_max_abs_error_nm\": " << global_max << ",\n"
              << "  \"max_abs_error_nm\": ";
    printVector(max_error);
    std::cout << ",\n  \"rmse_nm\": ";
    printVector(rmse);
    std::cout << ",\n  \"gravity_replay_samples\": " << gravity_samples
              << ",\n  \"gravity_mismatch_rows\": "
              << gravity_mismatch_rows
              << ",\n  \"gravity_max_abs_error_nm\": ";
    printVector(gravity_max_error);
    std::cout << ",\n  \"gravity_rmse_nm\": ";
    printVector(gravity_rmse);
    std::cout << ",\n  \"max_recorded_abs_command_nm\": ";
    printVector(max_recorded_abs);
    std::cout << ",\n  \"min_applied_scale\": ";
    printVector(min_scale);
    std::cout << ",\n  \"max_applied_scale\": ";
    printVector(max_scale);
    std::cout << ",\n  \"j4_hold_samples\": " << hold_samples << ",\n"
              << "  \"pass\": "
              << (mismatches == 0 && gravity_mismatch_rows == 0
                      ? "true" : "false")
              << "\n}\n";
    return mismatches == 0 && gravity_mismatch_rows == 0 ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "replay comparison failed: " << error.what() << '\n';
    return 2;
  }
}

#include "wit/core/backend/mujoco_motor_client.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <iomanip>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>

#ifdef _WIN32
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
static void closeSocket(SocketHandle socket) { closesocket(socket); }
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
static void closeSocket(SocketHandle socket) { ::close(socket); }
#endif

namespace wit::core {
namespace {

constexpr std::size_t kMaximumLineBytes = 1024 * 1024;

std::string jsonString(const std::string& value)
{
  std::ostringstream output;
  output << '"';
  for (const auto character : value)
  {
    if (character == '"' || character == '\\') output << '\\';
    output << character;
  }
  output << '"';
  return output.str();
}

std::size_t fieldValueStart(const std::string& json, const std::string& field)
{
  const auto marker = '"' + field + '"';
  const auto position = json.find(marker);
  if (position == std::string::npos)
  {
    throw std::runtime_error("MuJoCo response is missing field " + field);
  }
  const auto colon = json.find(':', position + marker.size());
  if (colon == std::string::npos)
  {
    throw std::runtime_error("MuJoCo response has malformed field " + field);
  }
  return json.find_first_not_of(" \t\r\n", colon + 1);
}

std::string stringField(const std::string& json, const std::string& field)
{
  const auto begin = fieldValueStart(json, field);
  if (begin == std::string::npos || json[begin] != '"')
  {
    throw std::runtime_error("MuJoCo response field " + field + " is not a string");
  }
  std::string value;
  bool escaped = false;
  for (auto index = begin + 1; index < json.size(); ++index)
  {
    const auto character = json[index];
    if (escaped)
    {
      value.push_back(character);
      escaped = false;
    }
    else if (character == '\\')
    {
      escaped = true;
    }
    else if (character == '"')
    {
      return value;
    }
    else
    {
      value.push_back(character);
    }
  }
  throw std::runtime_error("MuJoCo response has unterminated string field " + field);
}

double numberField(const std::string& json, const std::string& field)
{
  const auto begin = fieldValueStart(json, field);
  if (begin == std::string::npos)
  {
    throw std::runtime_error("MuJoCo response has empty field " + field);
  }
  char* end = nullptr;
  const auto value = std::strtod(json.c_str() + begin, &end);
  if (end == json.c_str() + begin || !std::isfinite(value))
  {
    throw std::runtime_error("MuJoCo response field " + field + " is not finite");
  }
  return value;
}

bool boolField(const std::string& json, const std::string& field)
{
  const auto begin = fieldValueStart(json, field);
  if (json.compare(begin, 4, "true") == 0) return true;
  if (json.compare(begin, 5, "false") == 0) return false;
  throw std::runtime_error("MuJoCo response field " + field + " is not boolean");
}

std::vector<double> numberArrayField(
    const std::string& json, const std::string& field)
{
  auto position = fieldValueStart(json, field);
  if (position == std::string::npos || json[position] != '[')
  {
    throw std::runtime_error("MuJoCo response field " + field + " is not an array");
  }
  ++position;
  std::vector<double> values;
  while (position < json.size())
  {
    position = json.find_first_not_of(" \t\r\n,", position);
    if (position == std::string::npos)
    {
      break;
    }
    if (json[position] == ']') return values;
    char* end = nullptr;
    const auto value = std::strtod(json.c_str() + position, &end);
    if (end == json.c_str() + position || !std::isfinite(value))
    {
      throw std::runtime_error(
          "MuJoCo response array " + field + " contains a non-finite number");
    }
    values.push_back(value);
    position = static_cast<std::size_t>(end - json.c_str());
  }
  throw std::runtime_error("MuJoCo response array " + field + " is unterminated");
}

bool waitReadable(SocketHandle socket, long milliseconds)
{
  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(socket, &read_set);
  timeval timeout{milliseconds / 1000, (milliseconds % 1000) * 1000};
#ifdef _WIN32
  return select(0, &read_set, nullptr, nullptr, &timeout) > 0;
#else
  return select(socket + 1, &read_set, nullptr, nullptr, &timeout) > 0;
#endif
}

void sendAll(SocketHandle socket, const std::string& message)
{
#ifdef MSG_NOSIGNAL
  constexpr int flags = MSG_NOSIGNAL;
#else
  constexpr int flags = 0;
#endif
  std::size_t sent = 0;
  while (sent < message.size())
  {
    const auto count = ::send(
        socket, message.data() + sent,
        static_cast<int>(message.size() - sent), flags);
    if (count <= 0) throw std::runtime_error("MuJoCo bridge send failed");
    sent += static_cast<std::size_t>(count);
  }
}

const char* modeName(ControlMode mode)
{
  switch (mode)
  {
    case ControlMode::mit: return "mit";
    case ControlMode::position_velocity: return "position_velocity";
    case ControlMode::velocity: return "velocity";
    case ControlMode::disabled: return "disabled";
  }
  return "disabled";
}

}  // namespace

struct MujocoMotorClient::Impl
{
  Impl(
      std::string requested_simulator,
      std::string requested_host,
      std::uint16_t requested_port,
      std::string requested_product,
      std::vector<MujocoMotorMapping> requested_mappings)
      : simulator_name(std::move(requested_simulator)),
        host(std::move(requested_host)),
        port(requested_port),
        product_id(std::move(requested_product))
  {
    if (simulator_name != "mujoco" && simulator_name != "gazebo" &&
        simulator_name != "isaac")
    {
      throw std::invalid_argument(
          "simulator motor bridge must be mujoco, gazebo or isaac");
    }
    if (host != "127.0.0.1" && host != "localhost")
    {
      throw std::invalid_argument("simulator motor bridge must use localhost");
    }
    if (port == 0 || product_id.empty() || requested_mappings.empty())
    {
      throw std::invalid_argument("simulator motor bridge configuration is incomplete");
    }
    for (const auto& mapping : requested_mappings)
    {
      if (mapping.motor_id == 0 ||
          (mapping.direction != -1 && mapping.direction != 1) ||
          !std::isfinite(mapping.zero_offset_rad) ||
          !mappings.emplace(mapping.motor_id, mapping).second)
      {
        throw std::invalid_argument("simulator motor mapping is invalid or duplicated");
      }
    }
    connect();
    const auto response = request(
        "{\"command\":\"hello\",\"schema_version\":1,\"product_id\":" +
        jsonString(product_id) + "}");
    const auto protocol = stringField(response, "protocol");
    if (!boolField(response, "ok") ||
        (protocol != "WIT_SIMULATOR/1" && protocol != "WIT_MUJOCO/1") ||
        stringField(response, "product_id") != product_id)
    {
      throw std::runtime_error("simulator motor bridge handshake failed");
    }
    worker = std::thread([this]() { workerLoop(); });
  }

  ~Impl()
  {
    stopWorker();
    disconnect();
  }

  void connect()
  {
#ifdef _WIN32
    WSADATA data{};
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0)
    {
      throw std::runtime_error("WSAStartup failed for MuJoCo bridge");
    }
    network_initialized = true;
#endif
    socket = ::socket(AF_INET, SOCK_STREAM, 0);
    if (socket == kInvalidSocket)
    {
      throw std::runtime_error("could not create simulator bridge socket");
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(socket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0)
    {
      disconnect();
      throw std::runtime_error(
          "could not connect to " + simulator_name + " motor bridge " + host + ':' +
          std::to_string(port));
    }
    int no_delay = 1;
    (void)::setsockopt(
        socket, IPPROTO_TCP, TCP_NODELAY,
#ifdef _WIN32
        reinterpret_cast<const char*>(&no_delay),
#else
        &no_delay,
#endif
        sizeof(no_delay));
    open = true;
  }

  void disconnect() noexcept
  {
    if (socket != kInvalidSocket)
    {
      closeSocket(socket);
      socket = kInvalidSocket;
    }
    open = false;
#ifdef _WIN32
    if (network_initialized)
    {
      WSACleanup();
      network_initialized = false;
    }
#endif
  }

  std::string request(std::string message)
  {
    if (!open) throw std::runtime_error("simulator motor bridge is closed");
    message.push_back('\n');
    sendAll(socket, message);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(1000);
    while (true)
    {
      const auto boundary = receive_buffer.find('\n');
      if (boundary != std::string::npos)
      {
        auto line = receive_buffer.substr(0, boundary);
        receive_buffer.erase(0, boundary + 1);
        if (!boolField(line, "ok"))
        {
          std::string error = "simulator motor bridge rejected the request";
          try { error = stringField(line, "error"); } catch (...) {}
          throw std::runtime_error(error);
        }
        return line;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline || !waitReadable(
              socket,
              std::max<long>(1, std::chrono::duration_cast<std::chrono::milliseconds>(
                  deadline - now).count())))
      {
        throw std::runtime_error("simulator motor bridge response timed out");
      }
      std::array<char, 8192> chunk{};
      const auto count = ::recv(socket, chunk.data(), static_cast<int>(chunk.size()), 0);
      if (count <= 0)
      {
        disconnect();
        throw std::runtime_error("simulator motor bridge disconnected");
      }
      receive_buffer.append(chunk.data(), static_cast<std::size_t>(count));
      if (receive_buffer.size() > kMaximumLineBytes)
      {
        throw std::runtime_error("simulator motor bridge response exceeds 1 MiB");
      }
    }
  }

  const MujocoMotorMapping& mapping(std::uint8_t motor_id) const
  {
    const auto found = mappings.find(motor_id);
    if (found == mappings.end())
    {
      throw std::out_of_range("simulator has no mapping for motor J" +
                              std::to_string(static_cast<int>(motor_id)));
    }
    return found->second;
  }

  JointCommand toModelCommand(const JointCommand& raw) const
  {
    auto result = raw;
    const auto& item = mapping(raw.motor_id);
    if (raw.mode != ControlMode::velocity)
    {
      result.position = item.direction * (raw.position - item.zero_offset_rad);
    }
    if (raw.mode != ControlMode::position_velocity)
    {
      result.velocity = item.direction * raw.velocity;
    }
    if (raw.mode == ControlMode::mit)
    {
      result.torque_ff = item.direction * raw.torque_ff;
    }
    return result;
  }

  std::deque<MotionFeedback> parseResponse(const std::string& response) const
  {
    const auto ids = numberArrayField(response, "motor_ids");
    const auto positions = numberArrayField(response, "positions");
    const auto velocities = numberArrayField(response, "velocities");
    const auto efforts = numberArrayField(response, "efforts");
    const auto statuses = numberArrayField(response, "statuses");
    if (positions.size() != ids.size() || velocities.size() != ids.size() ||
        efforts.size() != ids.size() || statuses.size() != ids.size())
    {
      throw std::runtime_error("simulator motor feedback arrays have inconsistent sizes");
    }
    std::deque<MotionFeedback> parsed;
    const auto sample_time = numberField(response, "simulation_time");
    for (std::size_t index = 0; index < ids.size(); ++index)
    {
      const auto motor_id = static_cast<std::uint8_t>(std::lround(ids[index]));
      const auto& item = mapping(motor_id);
      const auto raw_position =
          item.zero_offset_rad + item.direction * positions[index];
      const auto raw_velocity = item.direction * velocities[index];
      const auto raw_effort = item.direction * efforts[index];
      parsed.push_back(MotionFeedback{
          motor_id,
          static_cast<std::uint8_t>(std::lround(statuses[index])),
          raw_position,
          raw_velocity,
          raw_effort,
          25.0,
          25.0,
          sample_time});
    }
    return parsed;
  }

  void submit(std::string message, bool replace_pending)
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    if (!transport_error.empty()) throw std::runtime_error(transport_error);
    if (!open) throw std::runtime_error("MuJoCo motor bridge is closed");
    if (replace_pending || !pending_request.has_value())
    {
      pending_request = std::move(message);
      request_cv.notify_one();
    }
  }

  void workerLoop() noexcept
  {
    while (true)
    {
      std::string message;
      {
        std::unique_lock<std::mutex> lock(state_mutex);
        request_cv.wait(lock, [this]() {
          return stop_requested || pending_request.has_value();
        });
        if (!pending_request.has_value())
        {
          if (stop_requested) return;
          continue;
        }
        message = std::move(*pending_request);
        pending_request.reset();
      }

      try
      {
        auto parsed = parseResponse(request(std::move(message)));
        {
          std::lock_guard<std::mutex> lock(state_mutex);
          // Only the newest complete simulated sample is useful to the real-time
          // loop.  Keeping old samples would add artificial feedback latency.
          feedback = std::move(parsed);
        }
        feedback_cv.notify_all();
      }
      catch (const std::exception& error)
      {
        {
          std::lock_guard<std::mutex> lock(state_mutex);
          transport_error = error.what();
          pending_request.reset();
        }
        feedback_cv.notify_all();
        return;
      }
      catch (...)
      {
        {
          std::lock_guard<std::mutex> lock(state_mutex);
          transport_error = "unknown simulator motor bridge failure";
          pending_request.reset();
        }
        feedback_cv.notify_all();
        return;
      }

      std::lock_guard<std::mutex> lock(state_mutex);
      if (stop_requested && !pending_request.has_value()) return;
    }
  }

  void stopWorker() noexcept
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      stop_requested = true;
    }
    request_cv.notify_all();
    feedback_cv.notify_all();
    if (worker.joinable()) worker.join();
  }

  std::string simulator_name;
  std::string host;
  std::uint16_t port{};
  std::string product_id;
  SocketHandle socket{kInvalidSocket};
  std::atomic_bool open{false};
#ifdef _WIN32
  bool network_initialized{false};
#endif
  std::string receive_buffer;
  std::map<std::uint8_t, MujocoMotorMapping> mappings;
  std::map<std::uint8_t, MotionLimits> limits;
  std::map<std::uint8_t, JointCommand> commands;
  std::set<std::uint8_t> enabled;
  std::mutex state_mutex;
  std::condition_variable request_cv;
  std::condition_variable feedback_cv;
  std::optional<std::string> pending_request;
  std::deque<MotionFeedback> feedback;
  std::string transport_error;
  bool stop_requested{false};
  std::thread worker;
  std::uint64_t sequence{};
};

MujocoMotorClient::MujocoMotorClient(
    std::string simulator_name,
    std::string host,
    std::uint16_t port,
    std::string product_id,
    std::vector<MujocoMotorMapping> mappings)
    : impl_(std::make_unique<Impl>(
          std::move(simulator_name), std::move(host), port,
          std::move(product_id), std::move(mappings)))
{
}

MujocoMotorClient::MujocoMotorClient(
    std::string host,
    std::uint16_t port,
    std::string product_id,
    std::vector<MujocoMotorMapping> mappings)
    : MujocoMotorClient(
          "mujoco", std::move(host), port, std::move(product_id),
          std::move(mappings))
{
}

MujocoMotorClient::~MujocoMotorClient() { close(); }

bool MujocoMotorClient::isOpen() const noexcept
{
  return impl_ != nullptr && impl_->open;
}

MotorBackendCapabilities MujocoMotorClient::capabilities() const
{
  return MotorBackendCapabilities{
      impl_->simulator_name, "wit_simulator_motor_bridge", "simulation", true, true,
      true, false, true, true};
}

void MujocoMotorClient::configureMotor(
    std::uint8_t motor_id,
    std::uint16_t feedback_id,
    const MotionLimits& limits)
{
  (void)impl_->mapping(motor_id);
  if (feedback_id != motor_id || !std::isfinite(limits.position_max) ||
      !std::isfinite(limits.velocity_max) || !std::isfinite(limits.torque_max) ||
      limits.position_max <= 0.0 || limits.velocity_max <= 0.0 ||
      limits.torque_max <= 0.0)
  {
    throw std::invalid_argument("simulator motor configuration is invalid");
  }
  impl_->limits[motor_id] = limits;
}

void MujocoMotorClient::enable(std::uint8_t motor_id)
{
  (void)impl_->mapping(motor_id);
  impl_->enabled.insert(motor_id);
}

void MujocoMotorClient::disable(std::uint8_t motor_id)
{
  (void)impl_->mapping(motor_id);
  impl_->enabled.erase(motor_id);
}

void MujocoMotorClient::clearError(std::uint8_t motor_id)
{
  (void)impl_->mapping(motor_id);
}

void MujocoMotorClient::setZero(std::uint8_t)
{
  throw std::logic_error("motor zero cannot be written in a simulator");
}

void MujocoMotorClient::storeParameters(std::uint8_t)
{
  throw std::logic_error("motor parameters cannot be stored in a simulator");
}

void MujocoMotorClient::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  (void)limits;
  (void)impl_->mapping(motor_id);
  impl_->commands[motor_id] = command;
}

void MujocoMotorClient::sendPositionVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  (void)impl_->mapping(motor_id);
  impl_->commands[motor_id] = command;
}

void MujocoMotorClient::sendVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  (void)impl_->mapping(motor_id);
  impl_->commands[motor_id] = command;
}

void MujocoMotorClient::flushCommands()
{
  if (!isOpen()) throw std::runtime_error("simulator motor bridge is closed");
  std::ostringstream request;
  request << std::setprecision(17)
          << "{\"command\":\"motor_exchange\",\"schema_version\":1,"
          << "\"product_id\":" << jsonString(impl_->product_id)
          << ",\"sequence\":" << ++impl_->sequence << ",\"commands\":[";
  bool first = true;
  for (const auto& [motor_id, mapping] : impl_->mappings)
  {
    (void)mapping;
    if (impl_->limits.find(motor_id) == impl_->limits.end()) continue;
    if (!first) request << ',';
    first = false;
    const auto enabled = impl_->enabled.count(motor_id) != 0;
    JointCommand command;
    command.motor_id = motor_id;
    command.mode = ControlMode::disabled;
    const auto found = impl_->commands.find(motor_id);
    if (enabled && found != impl_->commands.end()) command = found->second;
    const auto model = impl_->toModelCommand(command);
    const auto& limits = impl_->limits.at(motor_id);
    const auto torque_limit = command.posvel_torque_limit_nm.value_or(limits.torque_max);
    request << "{\"id\":" << static_cast<int>(motor_id)
            << ",\"enabled\":" << (enabled ? "true" : "false")
            << ",\"mode\":" << jsonString(modeName(model.mode))
            << ",\"position\":" << model.position
            << ",\"velocity\":" << model.velocity
            << ",\"kp\":" << model.kp
            << ",\"kd\":" << model.kd
            << ",\"torque_ff\":" << model.torque_ff
            << ",\"torque_limit\":" << torque_limit << '}';
  }
  request << "]}";
  // The network exchange is deliberately asynchronous.  MuJoCo's GUI render
  // synchronization can pause its main thread at the display refresh rate;
  // that must never block witd's 200 Hz control loop.
  impl_->submit(request.str(), true);
}

void MujocoMotorClient::requestFeedback()
{
  {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    if (!impl_->transport_error.empty())
      throw std::runtime_error(impl_->transport_error);
    if (!impl_->feedback.empty() || impl_->pending_request.has_value()) return;
  }
  impl_->submit(
      "{\"command\":\"motor_state\",\"schema_version\":1,\"product_id\":" +
          jsonString(impl_->product_id) + "}",
      false);
}

std::optional<MotionFeedback> MujocoMotorClient::receiveFeedback(
    std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(impl_->state_mutex);
  if (impl_->feedback.empty() && timeout.count() > 0)
  {
    impl_->feedback_cv.wait_for(lock, timeout, [this]() {
      return !impl_->feedback.empty() || !impl_->transport_error.empty() ||
             !impl_->open;
    });
  }
  if (!impl_->transport_error.empty())
    throw std::runtime_error(impl_->transport_error);
  if (impl_->feedback.empty()) return std::nullopt;
  auto result = impl_->feedback.front();
  impl_->feedback.pop_front();
  return result;
}

void MujocoMotorClient::close() noexcept
{
  if (impl_)
  {
    impl_->stopWorker();
    impl_->disconnect();
  }
}

}  // namespace wit::core

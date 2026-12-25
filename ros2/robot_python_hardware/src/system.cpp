#include <pybind11/embed.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <dlfcn.h>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <sys/file.h>
#include <unistd.h>
#include <vector>
#include <hardware_interface/system_interface.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace py = pybind11;
namespace robot_python_hardware {
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Switch = controller_manager_msgs::srv::SwitchController;
using Bool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;

// One embedded interpreter per process. Never finalize it while SDK receiver
// threads or a second hardware instance may still be alive. ROS shutdown exits
// the process normally; each adapter closes its own hardware deterministically.
void interpreter() {
  static std::mutex lock;
  std::lock_guard<std::mutex> guard(lock);
  // pluginlib loads this library locally. NumPy/SciPy extension modules need
  // CPython symbols globally visible when they are subsequently dlopened.
  static void * library = dlopen(ROBOT_PYTHON_LIBRARY, RTLD_NOW | RTLD_GLOBAL);
  if (!library) throw std::runtime_error(dlerror());
  if (!Py_IsInitialized()) { py::initialize_interpreter(); PyEval_SaveThread(); }
}
double now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class System final : public hardware_interface::SystemInterface {
  using Vector = std::vector<double>;
  std::recursive_mutex mutex_;
  Vector position_, velocity_, effort_, command_, held_, lower_, upper_;
  bool configured_{false}, active_{false}, connected_{false}, enabled_{false}, ready_{false};
  bool armed_{false}, claimed_{false}, stopping_{false}, switch_pending_{false};
  bool maintenance_{false}, idle_{false}, passive_observer_{false};
  bool stop_recovery_supported_{false}, recovery_pending_{false};
  bool watchdog_{false}; uint64_t generation_{0};
  double heartbeat_{0.}, last_read_{0.}, rate_{0.}, cap_{0.};
  double write_period_{.005}, last_write_{0.}, command_rate_{0.};
  std::string fault_, namespace_, trajectory_, forward_;
  int identity_fd_{-1};
  py::object backend_, snapshot_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_, freedrive_, watchdog_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr heartbeat_sub_;
  rclcpp::Client<Switch>::SharedPtr switch_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  void validate_parameter_array(const py::dict & spec, const Vector & values) const {
    const bool bounded = spec.contains("max_length");
    const auto count = bounded ? spec["max_length"].cast<size_t>() : info_.joints.size();
    if (!count || count > 65536 || (bounded ? values.size() > count : values.size() != count) ||
        std::any_of(values.begin(), values.end(), [](double v) { return !std::isfinite(v); }))
      throw std::invalid_argument("Runtime array length or finite-value constraint violated");
  }

  void declare_parameters() {
    py::gil_scoped_acquire gil;
    if (!py::hasattr(backend_, "parameter_schema")) return;
    const auto schema = backend_.attr("parameter_schema")().cast<py::dict>();
    for (const auto & item : schema) {
      const auto name = item.first.cast<std::string>();
      const auto spec = item.second.cast<py::dict>();
      const auto values = spec["value"].cast<Vector>();
      validate_parameter_array(spec, values);
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = name + " in " + spec["unit"].cast<std::string>();
      descriptor.additional_constraints = spec.contains("max_length")
        ? "Bounded finite array; adapter validates the complete signed payload"
        : "One finite value per joint in joint_names order; adapter validates the entire batch";
      rcl_interfaces::msg::FloatingPointRange range;
      range.from_value = spec["minimum"].cast<double>();
      range.to_value = spec["maximum"].cast<double>();
      descriptor.floating_point_range.push_back(range);
      node_->declare_parameter<Vector>(name, values, descriptor);
    }
    if (py::len(schema) == 0) return;
    parameters_callback_ = node_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        rcl_interfaces::msg::SetParametersResult result;
        try {
          const bool recovering = !fault_.empty();
          if (recovering) recovery_pending_ = false;
          if (!connected_ || now() - last_read_ >= .2 ||
              (recovering && (!stop_recovery_supported_ || armed_ || claimed_ ||
                              stopping_ || switch_pending_ || !active_ || parameters.empty())))
            throw std::runtime_error("Healthy fresh feedback required before tuning");
          py::gil_scoped_acquire gil;
          const auto schema = backend_.attr("parameter_schema")().cast<py::dict>();
          py::dict changes;
          for (const auto & parameter : parameters) {
            const auto & name = parameter.get_name();
            if (!schema.contains(name.c_str()) || changes.contains(name.c_str()))
              throw std::invalid_argument("Unsupported or duplicate runtime parameter: " + name);
            const auto values = parameter.as_double_array();
            validate_parameter_array(schema[name.c_str()].cast<py::dict>(), values);
            changes[name.c_str()] = values;
          }
          // Adapter must validate the complete batch before changing a profile;
          // this callback may not send commands, enable, or switch modes.
          if (recovering) {
            // Opt-in only. The adapter must accept a recovery proof and
            // reject every other batch. Never clear a fault from a parameter.
            auto accepted = backend_.attr("configure_stop_recovery")(changes);
            if (!accepted.is_none() && accepted.ptr() != Py_True)
              throw std::runtime_error("Stop recovery authorization rejected");
            recovery_pending_ = true;
          } else {
            backend_.attr("configure_parameters")(changes);
          }
          result.successful = true;
        } catch (const std::exception & e) { result.successful = false; result.reason = e.what(); }
        return result;
      });
  }

  std::string param(const std::string & key, const std::string & fallback = "") const {
    const auto item = info_.hardware_parameters.find(key);
    return item == info_.hardware_parameters.end() ? fallback : item->second;
  }
  size_t own(const std::vector<std::string> & keys) const {
    size_t count = 0;
    for (const auto & key : keys) for (const auto & joint : info_.joints)
      if (key == joint.name + "/position") ++count;
    return count;
  }
  void inhibit(const std::string & error = "") {
    recovery_pending_ = false;
    armed_ = false; stopping_ = true;
    if (!error.empty()) fault_ = error;
    held_ = position_;
    py::gil_scoped_acquire gil;
    backend_.attr("stop")();
  }
  void sample() {
    py::gil_scoped_acquire gil;
    auto incoming = backend_.attr("read")();
    const auto data = incoming.cast<py::dict>();
    const auto names = data["joint_names"].cast<std::vector<std::string>>();
    if (names.size() != info_.joints.size())
      throw std::runtime_error("Hardware joint identity does not match configured joints");
    for (size_t i = 0; i < names.size(); ++i)
      if (names[i] != info_.joints[i].name)
        throw std::runtime_error("Hardware joint identity/order does not match configured joints");
    auto vector = [&](const char * name) {
      const auto values = data[name].cast<Vector>();
      if (values.size() != position_.size() ||
          std::any_of(values.begin(), values.end(), [](double v) { return !std::isfinite(v); }))
        throw std::runtime_error(std::string("Invalid hardware feedback: ") + name);
      return values;
    };
    const auto position = vector("positions"), velocity = vector("velocities"), effort = vector("efforts");
    const auto age = data["feedback_age"].cast<double>();
    if (!std::isfinite(age) || age < 0.) throw std::runtime_error("Invalid hardware feedback age");
    const bool connected = data["connected"].cast<bool>() && age < .2;
    const bool enabled = data["enabled"].cast<bool>(), ready = data["command_ready"].cast<bool>();
    const auto errors = data["errors"].cast<std::vector<std::string>>();
    // Validate the entire sample before replacing any previously measured axis.
    // Exported interfaces hold pointers into these vectors: keep their storage.
    std::copy(position.begin(), position.end(), position_.begin());
    std::copy(velocity.begin(), velocity.end(), velocity_.begin());
    std::copy(effort.begin(), effort.end(), effort_.begin());
    snapshot_ = std::move(incoming);
    connected_ = connected; enabled_ = enabled; ready_ = ready;
    if (!connected_ || ready_) recovery_pending_ = false;
    if (armed_ && (!connected_ || !enabled_ || !ready_ || !errors.empty()))
      inhibit("Hardware command authority lost; explicit recovery required");
  }
  void explicit_stop() {
    // inhibit() can also run during a controller switch, watchdog fault or
    // shutdown. Only a service request may consume a proof and lift the latch.
    const bool recovering = stop_recovery_supported_ && !fault_.empty();
    const bool authorized = recovering && recovery_pending_ && connected_ && active_ &&
      now() - last_read_ < .2 && !armed_ && !claimed_ && !stopping_ && !switch_pending_;
    inhibit();
    if (!recovering) return;
    if (!authorized)
      throw std::runtime_error("Fault latched; explicit stop recovery authorization required");
    py::gil_scoped_acquire gil;
    sample();
    const auto data = snapshot_.cast<py::dict>();
    if (!connected_ || armed_ || claimed_ || switch_pending_ || ready_ ||
        py::len(data["errors"]) ||
        (data.contains("stop_unconfirmed") && data["stop_unconfirmed"].ptr() != Py_False) ||
        (data.contains("recovery_required") && data["recovery_required"].ptr() != Py_False) ||
        backend_.attr("consume_stop_recovery")().ptr() != Py_True)
      throw std::runtime_error("Stop recovery not confirmed by fresh inactive feedback");
    fault_.clear();
    command_ = held_ = position_;
  }
  void publish() {
    if (!snapshot_) return;
    py::gil_scoped_acquire gil;
    auto data = py::module_::import("builtins").attr("dict")(snapshot_).cast<py::dict>();
    std::vector<std::string> names;
    for (const auto & joint : info_.joints) names.push_back(joint.name);
    data["joint_names"] = names; data["target_positions"] = held_;
    const bool fresh = connected_ && now() - last_read_ < .2;
    data["connected"] = fresh; data["command_ready"] = armed_ && fresh && ready_ && fault_.empty();
    data["mode"] = !fault_.empty() ? "fault" : (claimed_ ? "ros2_control" : "idle");
    data["control_rate_hz"] = rate_;
    data["command_rate_hz"] = command_rate_;
    auto errors = data["errors"].cast<std::vector<std::string>>();
    if (!fault_.empty()) errors.push_back(fault_);
    data["errors"] = errors;
    py::dict manager;
    manager["claimed"] = claimed_; manager["armed"] = armed_;
    manager["stopping"] = stopping_ || switch_pending_; manager["application_watchdog"] = watchdog_;
    if (stop_recovery_supported_) manager["verified_stop_recovery"] = true;
    data["ros2_control"] = manager;
    std_msgs::msg::String msg;
    msg.data = py::module_::import("json").attr("dumps")(data, py::arg("allow_nan") = false).cast<std::string>();
    publisher_->publish(msg);
  }
  void stop_controllers() {
    if (!stopping_ || switch_pending_ || !switch_client_->service_is_ready()) return;
    if (!claimed_) { stopping_ = false; return; }
    auto req = std::make_shared<Switch::Request>();
    req->deactivate_controllers = {trajectory_, forward_};
    req->strictness = Switch::Request::BEST_EFFORT; req->timeout.sec = 2;
    switch_pending_ = true;
    switch_client_->async_send_request(req, [this](rclcpp::Client<Switch>::SharedFuture result) {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      switch_pending_ = false;
      if (result.get()->ok && !claimed_) stopping_ = false;
    });
  }
  void close() {
    if (executor_) executor_->cancel();
    if (thread_.joinable()) thread_.join();
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    configured_ = active_ = armed_ = false;
    if (backend_) {
      py::gil_scoped_acquire gil;
      try { backend_.attr("close")(); }
      catch (const std::exception & e) { RCLCPP_ERROR(rclcpp::get_logger("python_hardware"), "%s", e.what()); }
      snapshot_ = py::object(); backend_ = py::object();
    }
    parameters_callback_.reset();
    timer_.reset(); enable_.reset(); stop_service_.reset(); freedrive_.reset(); watchdog_service_.reset();
    heartbeat_sub_.reset(); switch_client_.reset(); publisher_.reset(); executor_.reset(); node_.reset();
    if (identity_fd_ >= 0) { ::close(identity_fd_); identity_fd_ = -1; }
  }

public:
  ~System() override { close(); }
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    try {
      if (info_.joints.empty()) throw std::invalid_argument("No configured joints");
      for (const auto & joint : info_.joints) {
        if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != "position")
          throw std::invalid_argument("Position command interface required");
        lower_.push_back(std::stod(joint.command_interfaces[0].min));
        upper_.push_back(std::stod(joint.command_interfaces[0].max));
        if (!std::isfinite(lower_.back()) || !std::isfinite(upper_.back()) || lower_.back() >= upper_.back())
          throw std::invalid_argument("Invalid joint limits");
        for (const auto & name : {"position", "velocity", "effort"})
          if (std::none_of(joint.state_interfaces.begin(), joint.state_interfaces.end(),
              [&](const auto & item) { return item.name == name; })) throw std::invalid_argument("Missing state interface");
      }
      const size_t count = info_.joints.size();
      for (auto * values : {&position_, &velocity_, &effort_, &command_, &held_}) values->resize(count, 0.);
      namespace_ = param("namespace");
      if (namespace_.empty() || namespace_[0] != '/') throw std::invalid_argument("Absolute namespace required");
      trajectory_ = param("trajectory_controller", "joint_trajectory_controller");
      forward_ = param("position_controller", "forward_position_controller");
      cap_ = std::stod(param("max_velocity", "0"));
      if (!std::isfinite(cap_) || cap_ < 0.) throw std::invalid_argument("Invalid velocity limit");
      const auto command_rate = std::stod(param("command_rate_hz", "200"));
      if (!std::isfinite(command_rate) || command_rate <= 0.) throw std::invalid_argument("Invalid command rate");
      write_period_ = 1. / command_rate;
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(rclcpp::get_logger("python_hardware"), "%s", e.what()); return CallbackReturn::ERROR;
    }
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    try {
      armed_ = claimed_ = stopping_ = switch_pending_ = watchdog_ = recovery_pending_ = false;
      last_write_ = command_rate_ = 0.;
      fault_.clear(); ++generation_;
      std::string identity = namespace_;
      std::replace(identity.begin(), identity.end(), '/', '_');
      const auto domain = std::getenv("ROS_DOMAIN_ID");
      const auto path = "/tmp/python_ros2_control_" + std::string(domain ? domain : "0") + identity + ".lock";
      identity_fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
      if (identity_fd_ < 0 || ::flock(identity_fd_, LOCK_EX | LOCK_NB))
        throw std::runtime_error("Another controller owns this namespace");
      interpreter();
      {
        py::gil_scoped_acquire gil;
        const auto json = py::module_::import("json");
        for (const auto & path : py::module_::import("builtins").attr("reversed")(json.attr("loads")(param("python_paths", "[]"))))
          py::module_::import("sys").attr("path").attr("insert")(0, path);
        backend_ = py::module_::import(param("backend_module").c_str()).attr("Backend")(
          json.attr("loads")(param("backend_config", "{}")));
        maintenance_ = py::hasattr(backend_, "maintenance");
        idle_ = py::hasattr(backend_, "idle");
        // A lifetime property of this adapter, never inferred from a transient
        // lack of ownership, an idle controller, or a disconnected sample.
        passive_observer_ = py::getattr(backend_, "passive_observer", py::none()).ptr() == Py_True;
        stop_recovery_supported_ =
          py::getattr(backend_, "stop_recovery_supported", py::none()).ptr() == Py_True &&
          py::hasattr(backend_, "configure_stop_recovery") &&
          py::hasattr(backend_, "consume_stop_recovery");
      }
      const double deadline = now() + 2.;
      do { sample(); if (connected_) break; std::this_thread::sleep_for(std::chrono::milliseconds(5)); } while (now() < deadline);
      if (!connected_) throw std::runtime_error("Fresh complete robot feedback required");
      command_ = held_ = position_;
      rclcpp::NodeOptions options; options.use_global_arguments(false);
      node_ = std::make_shared<rclcpp::Node>("hardware", namespace_, options);
      declare_parameters();
      publisher_ = node_->create_publisher<std_msgs::msg::String>("hardware/state", 1);
      enable_ = node_->create_service<Bool>("hardware/enable", [this](const std::shared_ptr<Bool::Request> req, std::shared_ptr<Bool::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try {
          if (passive_observer_) throw std::runtime_error("Read-only observer cannot change enable state");
          if (claimed_ || switch_pending_) throw std::runtime_error("Deactivate motion controllers first");
          if (stop_recovery_supported_ && !fault_.empty())
            throw std::runtime_error("Explicit stop recovery required before changing enable state");
          py::gil_scoped_acquire gil;
          if (py::hasattr(backend_, "enable_observed")) {
            // Optional cooperative observation during blocking diagnostics.
            // The backend must invoke this synchronously on this service
            // thread; every publication comes from a new backend.read().
            // No command gate or freshness threshold is changed.
            auto observe = py::cpp_function([this]() {
              sample(); last_read_ = now(); publish();
            });
            backend_.attr("enable_observed")(req->data, observe);
          } else {
            backend_.attr("enable")(req->data);
          }
          sample();
          if (req->data && (!connected_ || !enabled_ || !ready_)) throw std::runtime_error("Enable not confirmed");
          fault_.clear(); command_ = held_ = position_; armed_ = req->data; stopping_ = false; heartbeat_ = now();
          res->success = true;
        } catch (const std::exception & e) { res->success = false; res->message = e.what(); }
      });
      freedrive_ = node_->create_service<Bool>("hardware/freedrive", [](const std::shared_ptr<Bool::Request>, std::shared_ptr<Bool::Response> res) {
        res->success = false; res->message = "This position-only hardware adapter does not provide freedrive";
      });
      stop_service_ = node_->create_service<Trigger>("hardware/stop", [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try { explicit_stop(); res->success = true; }
        catch (const std::exception & e) { res->success = false; res->message = e.what(); }
      });
      watchdog_service_ = node_->create_service<Bool>("hardware/application_watchdog", [this](const std::shared_ptr<Bool::Request> req, std::shared_ptr<Bool::Response> res) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (claimed_) { res->success = false; res->message = "Stop before changing ownership"; return; }
        watchdog_ = req->data; heartbeat_ = now(); ++generation_;
        res->success = true; res->message = std::to_string(generation_);
      });
      heartbeat_sub_ = node_->create_subscription<std_msgs::msg::String>("hardware/application_heartbeat", 1, [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (watchdog_ && msg->data == std::to_string(generation_)) heartbeat_ = now();
      });
      switch_client_ = node_->create_client<Switch>("controller_manager/switch_controller");
      timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        try { publish(); stop_controllers(); }
        catch (const std::exception & e) { recovery_pending_ = false; armed_ = false; stopping_ = true; fault_ = e.what(); }
      });
      executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(); executor_->add_node(node_);
      configured_ = true; thread_ = std::thread([this] { executor_->spin(); });
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(rclcpp::get_logger("python_hardware"), "Configure: %s", e.what()); close(); return CallbackReturn::ERROR;
    }
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    active_ = true; return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    try {
      // Detaching a passive reader does not stop an externally controlled device.
      // Explicit stop requests always go through explicit_stop(), including here.
      if (!passive_observer_ || armed_ || claimed_ || ready_ || switch_pending_) inhibit();
      active_ = false;
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(rclcpp::get_logger("python_hardware"), "Deactivate: %s", e.what());
      return CallbackReturn::ERROR;
    } catch (...) {
      RCLCPP_ERROR(rclcpp::get_logger("python_hardware"), "Deactivate: unknown stop failure");
      return CallbackReturn::ERROR;
    }
  }
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override { close(); return CallbackReturn::SUCCESS; }
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override { close(); return CallbackReturn::SUCCESS; }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> result;
    for (size_t i = 0; i < position_.size(); ++i) {
      result.emplace_back(info_.joints[i].name, "position", &position_[i]);
      result.emplace_back(info_.joints[i].name, "velocity", &velocity_[i]);
      result.emplace_back(info_.joints[i].name, "effort", &effort_[i]);
    } return result;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for (size_t i = 0; i < command_.size(); ++i) result.emplace_back(info_.joints[i].name, "position", &command_[i]);
    return result;
  }
  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!configured_) return return_type::ERROR;
    const double current = now();
    if (last_read_ > 0.) rate_ = .95 * rate_ + .05 / std::max(.000001, current - last_read_);
    last_read_ = current;
    try {
      sample();
      if (watchdog_ && armed_ && current - heartbeat_ > .75) {
        watchdog_ = false; ++generation_; inhibit("Application heartbeat expired; explicit recovery required");
      }
    } catch (const std::exception & e) {
      // The adapter decides whether fresh, owned feedback permits a hold. Never
      // construct a command from a rejected/partially decoded feedback sample.
      if (armed_) { try { inhibit(); } catch (...) {} }
      recovery_pending_ = armed_ = connected_ = ready_ = false; stopping_ = true; fault_ = e.what();
    }
    return return_type::OK;
  }
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!configured_ || !active_) return return_type::OK;
    // Humble controller_manager can run immediate catch-up iterations after a
    // blocking mode/enable service. Never turn those into a CAN output burst.
    // The tiny tolerance accommodates normal timer jitter, not missed cycles.
    const double current = now(), elapsed = last_write_ > 0. ? current - last_write_ : write_period_;
    if (elapsed < write_period_ * .99) return return_type::OK;
    last_write_ = current;
    command_rate_ = .95 * command_rate_ + .05 / std::max(.000001, elapsed);
    try {
      // Optional, explicitly configured adapter maintenance (e.g. identical
      // target hold adoption). This is still the sole hardware write cycle.
      if (maintenance_) { py::gil_scoped_acquire gil; backend_.attr("maintenance")(); }
      if (!armed_ || !fault_.empty()) return return_type::OK;
      if (!claimed_) {
        if (idle_ && connected_ && ready_) { py::gil_scoped_acquire gil; backend_.attr("idle")(); }
        return return_type::OK;
      }
      for (size_t i = 0; i < command_.size(); ++i) {
        if (!std::isfinite(command_[i]) || command_[i] < std::min(lower_[i], held_[i]) - 1e-8 ||
            command_[i] > std::max(upper_[i], held_[i]) + 1e-8) throw std::runtime_error("Invalid joint target");
      }
      for (size_t i = 0; i < command_.size(); ++i) {
        const double step = cap_ * std::clamp(elapsed, 0., .05);
        held_[i] = cap_ > 0. ? held_[i] + std::clamp(command_[i] - held_[i], -step, step) : command_[i];
      }
      py::gil_scoped_acquire gil; backend_.attr("command")(held_);
    } catch (const std::exception & e) {
      try { inhibit(e.what()); } catch (...) { armed_ = false; stopping_ = true; fault_ = e.what(); }
    } return return_type::OK;
  }
  return_type prepare_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto incoming = own(start), outgoing = own(stop), count = position_.size();
    if ((incoming && incoming != count) || (outgoing && outgoing != count)) return return_type::ERROR;
    if (incoming && (!armed_ || !enabled_ || !connected_ || !ready_ || !fault_.empty() || stopping_ ||
                     (claimed_ && outgoing != count))) return return_type::ERROR;
    return return_type::OK;
  }
  return_type perform_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop) override {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    try {
      if (own(stop)) {
        claimed_ = false; held_ = position_; py::gil_scoped_acquire gil;
        // A controller handover captures the pose without necessarily changing
        // the hardware mode. A stop/fault uses inhibit() and the stronger stop().
        backend_.attr(py::hasattr(backend_, "hold_reference") ? "hold_reference" : "stop")();
      }
      if (own(start)) {
        if (prepare_command_mode_switch(start, {}) != return_type::OK) return return_type::ERROR;
        command_ = held_ = position_; claimed_ = true;
      } return return_type::OK;
    } catch (const std::exception & e) { armed_ = false; fault_ = e.what(); return return_type::ERROR; }
  }
};
}  // namespace robot_python_hardware
PLUGINLIB_EXPORT_CLASS(robot_python_hardware::System, hardware_interface::SystemInterface)

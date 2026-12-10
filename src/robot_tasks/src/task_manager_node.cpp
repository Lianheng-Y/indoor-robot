#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <robot_interfaces/action/navigate_to_pose.hpp>
#include <robot_interfaces/action/navigate_waypoints.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "robot_tasks/task_policy.hpp"

using namespace std::chrono_literals;
using robot_tasks::State;

namespace {
bool finite_pose(const geometry_msgs::msg::Pose & p) {
  return std::isfinite(p.position.x) && std::isfinite(p.position.y) && std::isfinite(p.position.z) &&
         std::isfinite(p.orientation.x) && std::isfinite(p.orientation.y) &&
         std::isfinite(p.orientation.z) && std::isfinite(p.orientation.w);
}
}

class TaskManager final : public rclcpp::Node {
public:
  using Nav = robot_interfaces::action::NavigateToPose;
  using Waypoints = robot_interfaces::action::NavigateWaypoints;
  using NavClient = rclcpp_action::Client<Nav>;
  using NavHandle = NavClient::GoalHandle;
  using TaskHandle = rclcpp_action::ServerGoalHandle<Waypoints>;

  TaskManager() : Node("task_manager") {
    xs_ = declare_parameter<std::vector<double>>("waypoint_x", {1.0, 1.0, 0.0});
    ys_ = declare_parameter<std::vector<double>>("waypoint_y", {0.0, 1.0, 0.0});
    frame_ = declare_parameter("frame_id", "odom");
    auto_start_ = declare_parameter("auto_start", false);
    timeout_ = declare_parameter("waypoint_timeout", 60.0);
    max_retries_ = declare_parameter("max_retries", 2);
    skip_failed_ = declare_parameter("skip_on_failure", false);
    battery_threshold_ = declare_parameter("battery_threshold", 0.20);
    state_file_ = declare_parameter("state_file", "/tmp/robot_task_state");
    resume_on_start_ = declare_parameter("resume_on_start", false);
    if (xs_.empty() || xs_.size() != ys_.size() || timeout_ <= 0.0 || max_retries_ < 0 ||
      battery_threshold_ < 0.0 || battery_threshold_ > 1.0) {
      throw std::invalid_argument("invalid task parameters");
    }
    for (std::size_t i = 0; i < xs_.size(); ++i) {
      if (!std::isfinite(xs_[i]) || !std::isfinite(ys_[i])) {
        throw std::invalid_argument("waypoints must be finite");
      }
    }

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "task_status", rclcpp::QoS(1).transient_local());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "task_markers", rclcpp::QoS(1).transient_local());
    command_sub_ = create_subscription<std_msgs::msg::String>(
      "task_command", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) { command(m->data); });
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "battery_state", 10,
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr m) { on_battery(*m); });
    nav_client_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    task_server_ = rclcpp_action::create_server<Waypoints>(
      this, "navigate_waypoints",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Waypoints::Goal> g) {
        return validate_goal(*g);
      },
      [this](std::shared_ptr<TaskHandle> h) {
        return h == task_handle_ ? rclcpp_action::CancelResponse::ACCEPT
                                 : rclcpp_action::CancelResponse::REJECT;
      },
      [this](std::shared_ptr<TaskHandle> h) { start_action(h); });
    timer_ = create_wall_timer(100ms, [this]() { tick(); });
    publish("idle");
    if (auto_start_) {
      bt_state_client_ = create_client<lifecycle_msgs::srv::GetState>("bt_navigator/get_state");
      publish("waiting_nav2");
      startup_timer_ = create_wall_timer(500ms, [this]() { poll_auto_start(); });
    }
  }

private:
  void poll_auto_start() {
    if (auto_started_ || state_query_pending_) return;
    if (!bt_state_client_->service_is_ready()) return;
    state_query_pending_ = true;
    auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    bt_state_client_->async_send_request(
      request,
      [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture fut) {
        state_query_pending_ = false;
        if (auto_started_) return;
        if (fut.get()->current_state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) return;
        auto_started_ = true;
        if (startup_timer_) startup_timer_->cancel();
        if (resume_on_start_ && load()) {
          state_ = State::PATROL;
          publish("resuming");
          send();
        } else {
          start_patrol();
        }
      });
  }

  rclcpp_action::GoalResponse validate_goal(const Waypoints::Goal & g) {
    if (g.waypoints.empty() ||
      (!g.dwell_times.empty() && g.dwell_times.size() != g.waypoints.size())) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    for (std::size_t i = 0; i < g.waypoints.size(); ++i) {
      if ((!g.waypoints[i].header.frame_id.empty() && g.waypoints[i].header.frame_id != frame_) ||
        !finite_pose(g.waypoints[i].pose) ||
        (!g.dwell_times.empty() &&
          (!std::isfinite(g.dwell_times[i]) || g.dwell_times[i] < 0.0F))) {
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void on_battery(const sensor_msgs::msg::BatteryState & m) {
    if (std::isfinite(m.percentage) && m.percentage >= 0.0 && m.percentage <= battery_threshold_ &&
      state_ != State::RETURNING_HOME) {
      RCLCPP_WARN(get_logger(), "Low battery; returning home");
      home();
    }
  }

  void command(const std::string & c) {
    if (c == "patrol") {
      if (state_ == State::PATROL || state_ == State::PAUSED) publish("patrol_ignored");
      else start_patrol();
    } else if (c == "pause") {
      pause();
    } else if (c == "resume") {
      resume();
    } else if (c == "home") {
      home();
    } else if (c == "stop") {
      stop("stopped by operator");
    } else {
      publish("invalid_command");
    }
  }

  void start_patrol() {
    abort_task("preempted by patrol");
    cancel_nav();
    build_configured_waypoints();
    state_ = State::PATROL;
    index_ = completed_ = retries_ = 0;
    loop_ = false;
    persist();
    publish("patrolling");
    send();
  }

  void home() {
    abort_task("preempted by return-home");
    cancel_nav();
    waypoints_.clear();
    dwell_ = {0.0F};
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = frame_;
    p.pose.orientation.w = 1.0;
    waypoints_.push_back(p);
    state_ = State::RETURNING_HOME;
    index_ = completed_ = retries_ = 0;
    loop_ = false;
    publish("returning_home");
    send();
  }

  void build_configured_waypoints() {
    waypoints_.clear();
    dwell_.assign(xs_.size(), 0.0F);
    for (std::size_t i = 0; i < xs_.size(); ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = frame_;
      p.pose.position.x = xs_[i];
      p.pose.position.y = ys_[i];
      p.pose.orientation.w = 1.0;
      waypoints_.push_back(p);
    }
  }

  void start_action(std::shared_ptr<TaskHandle> h) {
    abort_task("preempted by newer waypoint task");
    cancel_nav();
    task_handle_ = h;
    const auto g = h->get_goal();
    waypoints_ = g->waypoints;
    dwell_ = g->dwell_times.empty() ? std::vector<float>(waypoints_.size(), 0.0F) : g->dwell_times;
    loop_ = g->loop;
    state_ = State::PATROL;
    index_ = completed_ = retries_ = 0;
    persist();
    publish("patrolling");
    send();
  }

  void pause() {
    if (state_ != State::PATROL) {
      publish("pause_ignored");
      return;
    }
    cancel_nav();
    state_ = State::PAUSED;
    persist();
    publish("paused");
  }

  void resume() {
    if (state_ != State::PAUSED) {
      publish("resume_ignored");
      return;
    }
    state_ = State::PATROL;
    publish("patrolling");
    send();
  }

  void stop(const std::string & why) {
    cancel_nav();
    abort_task(why);
    state_ = State::IDLE;
    persist();
    publish("stopped");
  }

  void send() {
    if (state_ == State::IDLE || state_ == State::PAUSED || index_ >= waypoints_.size()) return;
    if (!nav_client_->wait_for_action_server(1s)) {
      failure("navigation unavailable");
      return;
    }
    Nav::Goal g;
    g.target_pose = waypoints_[index_];
    g.target_pose.header.stamp = now();
    const auto token = ++nav_token_;
    started_ = std::chrono::steady_clock::now();
    auto options = NavClient::SendGoalOptions();
    options.goal_response_callback = [this, token](std::shared_ptr<NavHandle> h) {
      if (token != nav_token_) return;
      nav_goal_ = h;
      if (!h) failure("navigation goal rejected");
    };
    options.result_callback = [this, token](const NavClient::WrappedResult & r) {
      if (token != nav_token_) return;
      nav_goal_.reset();
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && r.result->success) {
        dwell_until_ = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<int>(dwell_[index_] * 1000.0F));
      } else {
        failure(r.result ? r.result->message : "navigation failed");
      }
    };
    nav_client_->async_send_goal(g, options);
  }

  void tick() {
    feedback();
    publish_markers();
    if (task_handle_ && task_handle_->is_canceling()) {
      cancel_nav();
      auto r = std::make_shared<Waypoints::Result>();
      r->success = false;
      r->completed_waypoints = completed_;
      r->message = "canceled by client";
      task_handle_->canceled(r);
      task_handle_.reset();
      state_ = State::IDLE;
      persist();
      publish("canceled");
      return;
    }
    if (state_ == State::IDLE || state_ == State::PAUSED) return;
    const auto now = std::chrono::steady_clock::now();
    if (nav_goal_ && now - started_ > to_steady_duration(timeout_)) {
      cancel_nav();
      failure("waypoint timeout");
      return;
    }
    if (dwell_pending() && now >= dwell_until_) {
      dwell_until_ = {};
      ++completed_;
      retries_ = 0;
      handle_advance();
    }
  }

  void handle_advance() {
    switch (robot_tasks::advance_after_dwell(index_, waypoints_.size(), loop_)) {
      case robot_tasks::WaypointAdvance::Next:
        ++index_;
        persist();
        send();
        break;
      case robot_tasks::WaypointAdvance::Loop:
        index_ = 0;
        persist();
        send();
        break;
      case robot_tasks::WaypointAdvance::Complete:
        finish(true, state_ == State::RETURNING_HOME ? "home" : "completed");
        break;
    }
  }

  bool dwell_pending() const { return dwell_until_.time_since_epoch().count() != 0; }

  static std::chrono::steady_clock::duration to_steady_duration(double seconds) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
  }

  void failure(const std::string & reason) {
    ++retries_;
    switch (robot_tasks::failure_action(retries_, max_retries_, skip_failed_, index_ + 1 < waypoints_.size())) {
      case robot_tasks::FailureAction::Retry:
        publish("retrying_waypoint");
        send();
        break;
      case robot_tasks::FailureAction::Skip:
        ++index_;
        retries_ = 0;
        publish("skipping_waypoint");
        persist();
        send();
        break;
      case robot_tasks::FailureAction::Finish:
        finish(false, reason);
        break;
    }
  }

  void finish(bool ok, const std::string & msg) {
    cancel_nav();
    if (task_handle_ && task_handle_->is_active()) {
      auto r = std::make_shared<Waypoints::Result>();
      r->success = ok;
      r->completed_waypoints = completed_;
      r->message = msg;
      if (ok) task_handle_->succeed(r);
      else task_handle_->abort(r);
    }
    task_handle_.reset();
    state_ = State::IDLE;
    persist();
    publish(ok ? "completed" : "failed: " + msg);
  }

  void abort_task(const std::string & msg) {
    if (task_handle_ && task_handle_->is_active()) {
      auto r = std::make_shared<Waypoints::Result>();
      r->success = false;
      r->completed_waypoints = completed_;
      r->message = msg;
      task_handle_->abort(r);
    }
    task_handle_.reset();
  }

  void cancel_nav() {
    ++nav_token_;
    if (nav_goal_) nav_client_->async_cancel_goal(nav_goal_);
    nav_goal_.reset();
    dwell_until_ = {};
  }

  void feedback() {
    if (!task_handle_ || !task_handle_->is_active()) return;
    auto f = std::make_shared<Waypoints::Feedback>();
    f->current_waypoint = static_cast<uint32_t>(std::min(index_, waypoints_.size()));
    f->completion_percentage = waypoints_.empty() ? 100.0F : 100.0F * completed_ / waypoints_.size();
    f->state = state_ == State::PAUSED ? "paused"
      : (state_ == State::RETURNING_HOME ? "returning_home" : "patrolling");
    task_handle_->publish_feedback(f);
  }

  void publish_markers() {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    if (!waypoints_.empty()) {
      visualization_msgs::msg::Marker header_sample;
      header_sample.header.frame_id = frame_;
      header_sample.header.stamp = now();
      const auto header = header_sample.header;
      const auto color = marker_color();

      visualization_msgs::msg::Marker spheres;
      spheres.header = header;
      spheres.ns = "waypoints";
      spheres.id = 0;
      spheres.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      spheres.action = visualization_msgs::msg::Marker::ADD;
      spheres.pose.orientation.w = 1.0;
      spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.16;
      spheres.color = color;
      for (const auto & p : waypoints_) spheres.points.push_back(p.pose.position);
      markers.markers.push_back(spheres);

      if (waypoints_.size() >= 2) {
        visualization_msgs::msg::Marker line;
        line.header = header;
        line.ns = "path";
        line.id = 1;
        line.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.pose.orientation.w = 1.0;
        line.scale.x = 0.04;
        line.color = color;
        line.color.a = 0.55F;
        for (const auto & p : waypoints_) line.points.push_back(p.pose.position);
        if (loop_ && waypoints_.size() > 2) {
          line.points.push_back(waypoints_.front().pose.position);
        }
        markers.markers.push_back(line);
      }

      for (std::size_t i = 0; i < waypoints_.size(); ++i) {
        visualization_msgs::msg::Marker text;
        text.header = header;
        text.ns = "labels";
        text.id = static_cast<int32_t>(i + 10);
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::msg::Marker::ADD;
        text.pose = waypoints_[i].pose;
        text.pose.position.z += 0.25;
        text.scale.z = 0.18;
        text.color = color;
        text.text = std::to_string(i + 1);
        markers.markers.push_back(text);
      }

      if (index_ < waypoints_.size()) {
        visualization_msgs::msg::Marker current;
        current.header = header;
        current.ns = "current";
        current.id = 2;
        current.type = visualization_msgs::msg::Marker::SPHERE;
        current.action = visualization_msgs::msg::Marker::ADD;
        current.pose = waypoints_[index_].pose;
        current.scale.x = current.scale.y = current.scale.z = 0.28;
        current.color.r = 1.0F;
        current.color.g = 0.25F;
        current.color.b = 0.25F;
        current.color.a = 1.0F;
        markers.markers.push_back(current);
      }
    }
    marker_pub_->publish(markers);
  }

  std_msgs::msg::ColorRGBA marker_color() const {
    std_msgs::msg::ColorRGBA c;
    c.a = 1.0F;
    if (state_ == State::RETURNING_HOME) {
      c.r = 1.0F; c.g = 0.55F; c.b = 0.0F;
    } else if (state_ == State::PAUSED) {
      c.r = 1.0F; c.g = 0.9F; c.b = 0.1F;
    } else {
      c.r = 0.15F; c.g = 0.8F; c.b = 1.0F;
    }
    return c;
  }

  void publish(const std::string & s) {
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "Task status: %s", s.c_str());
  }

  void persist() {
    std::ofstream f(state_file_, std::ios::trunc);
    if (f) f << static_cast<int>(state_) << ' ' << index_ << ' ' << completed_ << '\n';
  }

  bool load() {
    std::ifstream f(state_file_);
    int s;
    if (!(f >> s >> index_ >> completed_) || s != static_cast<int>(State::PATROL) ||
      index_ >= xs_.size()) {
      return false;
    }
    build_configured_waypoints();
    return true;
  }

  State state_{State::IDLE};
  std::vector<double> xs_, ys_;
  std::vector<geometry_msgs::msg::PoseStamped> waypoints_;
  std::vector<float> dwell_;
  std::string frame_, state_file_;
  bool auto_start_{}, resume_on_start_{}, loop_{}, skip_failed_{};
  double timeout_{60.0}, battery_threshold_{0.2};
  int max_retries_{2}, retries_{};
  std::size_t index_{}, completed_{};
  uint64_t nav_token_{};
  std::chrono::steady_clock::time_point started_, dwell_until_;
  NavClient::SharedPtr nav_client_;
  NavHandle::SharedPtr nav_goal_;
  std::shared_ptr<TaskHandle> task_handle_;
  rclcpp_action::Server<Waypoints>::SharedPtr task_server_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::TimerBase::SharedPtr timer_, startup_timer_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr bt_state_client_;
  bool auto_started_{false};
  bool state_query_pending_{false};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TaskManager>());
  rclcpp::shutdown();
  return 0;
}

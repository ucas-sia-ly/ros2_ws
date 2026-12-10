/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <explore/explore.h>
#include <explore/costmap_tools.h>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <tf2/utils.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace explore
{
namespace
{
double monotonic()
{
  return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<class Client, class Handle>
void cancelGoal(Client& client, const Handle& handle)
{
  if (!handle || !rclcpp::ok()) return;
  try { client->async_cancel_goal(handle); }
  catch (const std::exception&) {
    // Foxy may already have removed a completed goal from the client.
  }
}
}

Explore::Explore()
  : Node("explore_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_),
    costmap_client_(*this, &tf_buffer_), goal_costmap_client_(*this, &tf_buffer_, "goal_")
{
  const bool autostart = declare_parameter<bool>("autostart", false);
  const auto footprint = declare_parameter<std::string>("footprint",
      "[[-0.28,-0.21],[-0.28,0.21],[0.22,0.21],[0.22,-0.21]]");
  if (!nav2_costmap_2d::makeFootprintFromString(footprint, footprint_))
    throw std::runtime_error("Invalid explorer footprint");
  const double padding = declare_parameter<double>("footprint_padding", 0.02);
  planner_frequency_ = declare_parameter<double>("planner_frequency", 0.5);
  progress_timeout_ = declare_parameter<double>("progress_timeout", 60.0);
  visualize_ = declare_parameter<bool>("visualize", false);
  const double potential_scale = declare_parameter<double>("potential_scale", 1e-3);
  const double gain_scale = declare_parameter<double>("gain_scale", 1.0);
  const double min_frontier_size = declare_parameter<double>("min_frontier_size", 0.5);
  if (!std::isfinite(padding) || padding < 0 || !std::isfinite(planner_frequency_) ||
      planner_frequency_ <= 0 || planner_frequency_ > 10 ||
      !std::isfinite(progress_timeout_) || progress_timeout_ <= 0)
    throw std::runtime_error("Invalid exploration timing or footprint padding");
  nav2_costmap_2d::padFootprint(footprint_, padding);
  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
      potential_scale, gain_scale, min_frontier_size);
  navigation_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose");
  planning_client_ = rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
      this, "compute_path_to_pose");
  if (visualize_) marker_array_publisher_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("explore/frontiers", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("explore/status", 10);
  status_timer_ = create_wall_timer(std::chrono::milliseconds(500),
      [this]() { publishStatus(status_state_); });
  resume_subscription_ = create_subscription<std_msgs::msg::Bool>("explore/resume", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) resume(); else stop();
      });
  exploring_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / planner_frequency_)),
      [this]() { makePlan(); });
  exploring_timer_->cancel();
  publishStatus("idle");
  if (autostart) resume();
}

Explore::~Explore()
{
  if (rclcpp::ok()) stop();
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  std_msgs::msg::ColorRGBA blue;
  blue.r = 0;
  blue.g = 0;
  blue.b = 1.0;
  blue.a = 1.0;
  std_msgs::msg::ColorRGBA green;
  green.r = 0;
  green.g = 1.0;
  green.b = 0;
  green.a = 1.0;

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());
  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // lives forever
  m.lifetime = rclcpp::Duration::from_seconds(0);
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = int(id);
    m.pose.position = geometry_msgs::msg::Point{};
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    m.color = blue;
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.initial;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = frontier.cost == 0 ? 0.5 :
        std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

void Explore::makePlan()
{
  if (!running_) return;
  const double now = monotonic();
  const auto pose = costmap_client_.getRobotPose();
  unsigned int robot_x, robot_y;
  if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
      !std::isfinite(pose.orientation.w) || !std::isfinite(pose.orientation.z) ||
      pose.orientation.w * pose.orientation.w + pose.orientation.z * pose.orientation.z < 0.9 ||
      !costmap_client_.getCostmap()->worldToMap(
          pose.position.x, pose.position.y, robot_x, robot_y)) {
    empty_since_ = 0;
    if (planning_ || goal_active_) cancelRequests();
    publishStatus("waiting");
    return;
  }
  // Keep upstream frontier detection and ranking; an active Nav2 goal is stable.
  const auto frontiers = search_.searchFrom(pose.position);
  frontier_count_ = frontiers.size();
  if (visualize_) visualizeFrontiers(frontiers);
  if (goal_active_) {
    const double distance = std::hypot(pose.position.x - active_target_pose_.position.x,
                                      pose.position.y - active_target_pose_.position.y);
    if (prev_distance_ - distance > 0.025) {
      last_progress_ = now;
      prev_distance_ = distance;
    }
    if ((!navigation_goal_handle_ && now - phase_started_ > plan_timeout_) ||
        now - last_progress_ > progress_timeout_) {
      deferCurrent();
    } else {
      publishStatus("navigating");
    }
    return;
  }
  if (planning_) {
    if (now - phase_started_ > plan_timeout_) deferCurrent();
    return;
  }
  if (frontiers.empty()) {
    if (!empty_since_) empty_since_ = now;
    if (now - empty_since_ >= completion_timeout_) {
      stop(true);
      publishStatus("complete");
    } else {
      publishStatus("waiting");
    }
    return;
  }
  empty_since_ = 0;
  if (!planning_client_->action_server_is_ready() ||
      !navigation_client_->action_server_is_ready()) {
    publishStatus("waiting");
    return;
  }
  for (const auto& frontier : frontiers) {
    geometry_msgs::msg::Point target;
    if (!observationGoal(frontier, pose, target)) continue;
    auto target_pose = pose;
    target_pose.position = target;
    checkPath(target_pose);
    return;
  }
  // Temporary failures are not evidence that exploration has finished.
  publishStatus("waiting");
}

void Explore::checkPath(const geometry_msgs::msg::Pose& target)
{
  active_target_pose_ = target;
  planning_ = true;
  phase_started_ = monotonic();
  const unsigned generation = ++generation_;
  nav2_msgs::action::ComputePathToPose::Goal goal;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();
  goal.pose.pose = target;
  goal.planner_id = "GridBased";
  auto options = rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SendGoalOptions();
  options.goal_response_callback = [this, generation](
      std::shared_future<PlanningGoalHandle::SharedPtr> future) {
    PlanningGoalHandle::SharedPtr handle;
    try { handle = future.get(); }
    catch (const std::exception&) {
      if (running_ && generation == generation_) deferCurrent();
      return;
    }
    if (!running_ || generation != generation_) {
      cancelGoal(planning_client_, handle);
    } else if (!handle) {
      deferCurrent();
    } else {
      planning_goal_handle_ = handle;
    }
  };
  options.result_callback = [this, generation](const PlanningGoalHandle::WrappedResult& result) {
    if (!running_ || generation != generation_) return;
    planning_goal_handle_.reset();
    bool valid = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                 result.result && !result.result->path.poses.empty();
    if (valid) {
      const auto& points = result.result->path.poses;
      valid = std::all_of(points.begin(), points.end(), [](const auto& p) {
        return std::isfinite(p.pose.position.x) && std::isfinite(p.pose.position.y);
      });
      const auto& end = points.back().pose.position;
      valid = valid && std::hypot(end.x - active_target_pose_.position.x,
          end.y - active_target_pose_.position.y) <= 0.05;
    }
    if (valid) navigate(generation); else deferCurrent();
  };
  publishStatus("planning");
  try { planning_client_->async_send_goal(goal, options); }
  catch (const std::exception&) { deferCurrent(); }
}

void Explore::navigate(unsigned generation)
{
  planning_ = false;
  planning_goal_handle_.reset();
  goal_active_ = true;
  phase_started_ = last_progress_ = monotonic();
  const auto pose = costmap_client_.getRobotPose();
  prev_distance_ = std::hypot(pose.position.x - active_target_pose_.position.x,
                             pose.position.y - active_target_pose_.position.y);
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();
  goal.pose.pose = active_target_pose_;
  auto options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  options.goal_response_callback = [this, generation](
      std::shared_future<NavigationGoalHandle::SharedPtr> future) {
    NavigationGoalHandle::SharedPtr handle;
    try { handle = future.get(); }
    catch (const std::exception&) {
      if (running_ && generation == generation_) deferCurrent();
      return;
    }
    if (!running_ || generation != generation_) {
      cancelGoal(navigation_client_, handle);
    } else if (!handle) {
      deferCurrent();
    } else {
      navigation_goal_handle_ = handle;
    }
  };
  options.result_callback = [this, generation](const NavigationGoalHandle::WrappedResult& result) {
    if (running_ && generation == generation_) {
      navigation_goal_handle_.reset();
      reachedGoal(result);
    }
  };
  publishStatus("navigating");
  try { navigation_client_->async_send_goal(goal, options); }
  catch (const std::exception&) { deferCurrent(); }
}

void Explore::reachedGoal(const NavigationGoalHandle::WrappedResult& result)
{
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    deferCurrent();
    return;
  }
  goal_active_ = false;
  navigation_goal_handle_.reset();
  ++generation_;
  ++visited_count_;
  publishStatus("planning");
}

bool Explore::deferred(const geometry_msgs::msg::Point& point) const
{
  return retries_.contains(point, monotonic(),
      std::max(0.20, 2 * costmap_client_.getCostmap()->getResolution()));
}

void Explore::deferCurrent()
{
  retries_.defer(active_target_pose_.position, monotonic(),
      std::max(0.20, 2 * costmap_client_.getCostmap()->getResolution()));
  ++failed_count_;
  cancelRequests();
  publishStatus("waiting");
}

void Explore::cancelRequests()
{
  ++generation_;
  planning_ = goal_active_ = false;
  cancelGoal(planning_client_, planning_goal_handle_);
  cancelGoal(navigation_client_, navigation_goal_handle_);
  planning_goal_handle_.reset();
  navigation_goal_handle_.reset();
}

// Car integration only: use Nav2's existing footprint collision checker to
// stand back from an upstream frontier, rather than navigating into unknown cells.
bool Explore::observationGoal(const frontier_exploration::Frontier& frontier,
    const geometry_msgs::msg::Pose& pose, geometry_msgs::msg::Point& target)
{
  auto* map = goal_costmap_client_.getCostmap();
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> checker(map);
  // Reuse upstream's nearest-cell BFS with a Nav2 footprint predicate.
  // A 2D neighbourhood is needed at door jambs: backing up only along the
  // robot-to-frontier ray can keep choosing points on the wrong side of a wall.
  for (const auto& edge : {frontier.centroid, frontier.middle}) {
    unsigned int sx, sy, found;
    if (!map->worldToMap(edge.x, edge.y, sx, sy)) continue;
    const bool valid = frontier_exploration::nearestCellMatching(found,
        map->getIndex(sx, sy), [&](unsigned int index) {
          if (map->getCharMap()[index] >= 253) return false;
          unsigned int mx, my; double x, y;
          map->indexToCells(index, mx, my); map->mapToWorld(mx, my, x, y);
          geometry_msgs::msg::Point candidate;
          candidate.x = x; candidate.y = y;
          if (deferred(candidate)) return false;
          if (std::hypot(x-edge.x, y-edge.y) > 1.0 ||
              std::hypot(x-pose.position.x, y-pose.position.y) < 0.12) return false;
          const double cost = checker.footprintCostAtPose(x, y,
              tf2::getYaw(pose.orientation), footprint_);
          return cost >= 0 && cost < 254;
        }, *map);
    if (valid) {
      unsigned int mx, my; map->indexToCells(found, mx, my);
      map->mapToWorld(mx, my, target.x, target.y); return true;
    }
  }
  return false;
}

void Explore::publishStatus(const std::string& state)
{
  status_state_ = state;
  const double now = monotonic();
  std::ostringstream json;
  json << std::setprecision(10) << "{\"state\":\"" << state
       << "\",\"message\":\"" << state << "\",\"frontier_count\":" << frontier_count_
       << ",\"visited_count\":" << visited_count_ << ",\"failed_count\":" << failed_count_
       << ",\"deferred_count\":" << retries_.size(now)
       << ",\"retry_after\":" << retries_.retryAfter(now);
  if (goal_active_ || planning_) json << ",\"goal\":[" << active_target_pose_.position.x
      << "," << active_target_pose_.position.y << "," << tf2::getYaw(active_target_pose_.orientation) << "]";
  json << "}";
  std_msgs::msg::String msg; msg.data = json.str(); status_pub_->publish(msg);
}

void Explore::stop(bool finished)
{
  running_ = false;
  cancelRequests();
  exploring_timer_->cancel();
  if (!finished) publishStatus("paused");
}

void Explore::resume()
{
  if (running_) return;
  retries_.clear();
  empty_since_ = 0;
  running_ = true;
  publishStatus("planning");
  exploring_timer_->reset();
  makePlan();
}
}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<explore::Explore>());
  rclcpp::shutdown();
  return 0;
}

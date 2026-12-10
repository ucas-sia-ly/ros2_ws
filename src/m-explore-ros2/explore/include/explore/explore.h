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
#ifndef NAV_EXPLORE_H_
#define NAV_EXPLORE_H_

#include <explore/costmap_client.h>
#include <explore/frontier_search.h>
#include <explore/retry_queue.h>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace explore
{
// Upstream frontier search plus Nav2 path checking and explicit start/stop.
class Explore : public rclcpp::Node
{
public:
  Explore();
  ~Explore();
  void stop(bool finished = false);
  void resume();

private:
  using NavigationGoalHandle =
      rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
  using PlanningGoalHandle =
      rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>;

  void makePlan();
  void checkPath(const geometry_msgs::msg::Pose& target);
  void navigate(unsigned generation);
  void reachedGoal(const NavigationGoalHandle::WrappedResult& result);
  void deferCurrent();
  void cancelRequests();
  bool deferred(const geometry_msgs::msg::Point& point) const;
  void visualizeFrontiers(
      const std::vector<frontier_exploration::Frontier>& frontiers);
  void publishStatus(const std::string& state);
  bool observationGoal(const frontier_exploration::Frontier& frontier,
                       const geometry_msgs::msg::Pose& pose,
                       geometry_msgs::msg::Point& target);

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_, exploring_timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr resume_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher_;
  rclcpp::Logger logger_ = rclcpp::get_logger("ExploreNode");
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  Costmap2DClient costmap_client_, goal_costmap_client_;
  frontier_exploration::FrontierSearch search_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigation_client_;
  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr planning_client_;
  NavigationGoalHandle::SharedPtr navigation_goal_handle_;
  PlanningGoalHandle::SharedPtr planning_goal_handle_;

  std::string status_state_{"idle"};
  bool running_{false}, planning_{false}, goal_active_{false}, visualize_{false};
  unsigned generation_{0}, visited_count_{0}, failed_count_{0};
  size_t frontier_count_{0}, last_markers_count_{0};
  RetryQueue retries_;
  std::vector<geometry_msgs::msg::Point> footprint_;
  geometry_msgs::msg::Pose active_target_pose_;
  double prev_distance_{0}, last_progress_{0}, phase_started_{0}, empty_since_{0};
  double planner_frequency_, progress_timeout_;
  static constexpr double plan_timeout_ = 8.0;
  static constexpr double completion_timeout_ = 10.0;
};
}  // namespace explore
#endif

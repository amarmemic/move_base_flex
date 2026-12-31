/*
 *  Copyright 2018, Magazino GmbH, Sebastian Pütz, Jorge Santos Simón
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  planner_action.cpp
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#include <sstream>

#include "mbf_abstract_nav/planner_action.hpp"

namespace mbf_abstract_nav
{

PlannerAction::PlannerAction(
    const rclcpp::Node::SharedPtr& node,
    const std::string &name,
    const mbf_utility::RobotInformation::ConstPtr &robot_info)
  : AbstractActionBase(node, name, robot_info)
{
  // informative topics: current navigation goal
  current_goal_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("~/current_goal", 1);

  using State = AbstractPlannerExecution;
  using Result = mbf_msgs::action::GetPath::Result;

  state_results_ = {
    {State::INITIALIZED,    PlannerStateResult(Completion::NONE, true)},
    {State::STARTED,        PlannerStateResult(Completion::NONE, true)},
    {State::PLANNING,       PlannerStateResult(Completion::NONE, true)},
    {State::FOUND_PLAN,     PlannerStateResult(Completion::SUCCEED, false, 0, "", true, true)},
    {State::STOPPED,        PlannerStateResult(Completion::ABORT, false, Result::STOPPED,
                                               "Global planner has been stopped!")},
    {State::CANCELED,       PlannerStateResult(Completion::ABORT, false, Result::CANCELED,
                                               "Global planner has been canceled!")},
    {State::NO_PLAN_FOUND,  PlannerStateResult(Completion::ABORT, false, 0, "", true)},
    {State::MAX_RETRIES,    PlannerStateResult(Completion::ABORT, false, 0, "", true)},
    {State::PAT_EXCEEDED,   PlannerStateResult(Completion::ABORT, false, Result::PAT_EXCEEDED,
                                               "Global planner exceeded the patience time")},
    {State::INTERNAL_ERROR, PlannerStateResult(Completion::ABORT, false, Result::INTERNAL_ERROR,
                                               "Internal error: Unknown error thrown by the plugin!")},
    {State::TF_ERROR,       PlannerStateResult(Completion::ABORT, false, Result::TF_ERROR,
                                               "Could not transform the plan to the global frame!")},
    {State::EMPTY_PATH,     PlannerStateResult(Completion::ABORT, false, Result::EMPTY_PATH,
                                               "Global planner returned an empty path!")},
  };
}

void PlannerAction::runImpl(const GoalHandlePtr &goal_handle, AbstractPlannerExecution &execution)
{
  const mbf_msgs::action::GetPath::Goal& goal = *(goal_handle->get_goal().get());

  mbf_msgs::action::GetPath::Result::SharedPtr result = std::make_shared<mbf_msgs::action::GetPath::Result>();
  geometry_msgs::msg::PoseStamped start_pose;

  result->path.header.frame_id = robot_info_->getGlobalFrame();

  double tolerance = goal.tolerance;
  bool use_start_pose = goal.use_start_pose;
  current_goal_pub_->publish(goal.target_pose);

  if(use_start_pose)
  {
    start_pose = goal.start_pose;
    const geometry_msgs::msg::Point& p = start_pose.pose.position;
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger(name_), "Use the given start pose (" << p.x << ", " << p.y << "), " << p.z << ").");
  }
  else
  {
    // get the current robot pose
    if (!robot_info_->getRobotPose(start_pose))
    {
      result->outcome = mbf_msgs::action::GetPath::Result::TF_ERROR;
      result->message = "Could not get the current robot pose!";
      goal_handle->abort(result);
      RCLCPP_ERROR_STREAM(rclcpp::get_logger(name_), result->message << " Canceling the action call.");
      return;
    }
    else
    {
      const geometry_msgs::msg::Point& p = start_pose.pose.position;
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger(name_), "Got the current robot pose at ("
          << p.x << ", " << p.y << ", " << p.z << ").");
    }
  }

  using Result = mbf_msgs::action::GetPath::Result;

  // TODO: INITIALIZED / start failure is handled separately
  if (!execution.start(start_pose, goal.target_pose, tolerance))
  {
    result->outcome = Result::INTERNAL_ERROR;
    result->message = "Another thread is still planning!";
    goal_handle->abort(result);
    RCLCPP_ERROR_STREAM(rclcpp::get_logger(name_), result->message << " Canceling the action call.");
    return;
  }

  while (rclcpp::ok())
  {
    if (!handleClientCancel(goal_handle, execution))
    {
      // stop thread as client canceled 
      return;
    }

    // get the current state of the planning thread
    const AbstractPlannerExecution::PlanningState state = execution.getState();

    // cancel execution if watchdod timer exceeded 
    cancelOnPatienceExceeded(state, execution);

    // notify goal based on state and stop thread if terminal state
    if (!notifyGoal(goal_handle, getStateResult(state), execution))
    {
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger(name_), "\"" << name_ << "\" action ended properly.");
      return;
    }

    // poll the execution state; also bounds the reaction time to client cancel and patience exceeded
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  RCLCPP_ERROR_STREAM(rclcpp::get_logger(name_), "\"" << name_ << "\" action has been stopped!");
}

bool PlannerAction::handleClientCancel(const GoalHandlePtr &goal_handle, AbstractPlannerExecution &execution) const
{
  // action client requested to cancel the action and our server accepted that request
  if (!goal_handle->is_canceling())
  {
    return true;
  }

  execution.cancel();
  execution.stop();
  execution.join();
  return notifyGoal(goal_handle,
                    PlannerStateResult(Completion::CANCELED, false, mbf_msgs::action::GetPath::Result::CANCELED,
                                       "Canceled by action client"),
                    execution);
}

void PlannerAction::cancelOnPatienceExceeded(AbstractPlannerExecution::PlanningState state,
                                             AbstractPlannerExecution &execution) const
{
  if (state == AbstractPlannerExecution::PLANNING && execution.isPatienceExceeded())
  {
    RCLCPP_INFO_STREAM(rclcpp::get_logger(name_), "Global planner patience has been exceeded! Cancel planning...");
    execution.cancel();
  }
}

PlannerStateResult PlannerAction::getStateResult(AbstractPlannerExecution::PlanningState state) const
{
  const auto entry = state_results_.find(state);
  if (entry != state_results_.end())
  {
    return entry->second;
  }

  std::ostringstream ss;
  ss << "Internal error: Unknown state in a move base flex planner execution with the number: "
     << static_cast<int>(state);
  RCLCPP_FATAL_STREAM(rclcpp::get_logger(name_), ss.str());
  return PlannerStateResult(Completion::ABORT, false, mbf_msgs::action::GetPath::Result::INTERNAL_ERROR, ss.str());
}

bool PlannerAction::notifyGoal(const GoalHandlePtr &goal_handle,
                               const PlannerStateResult &state_result,
                               const AbstractPlannerExecution &execution) const
{
  if (state_result.active)
  {
    return true;
  }

  auto result = std::make_shared<mbf_msgs::action::GetPath::Result>();
  result->path.header.frame_id = robot_info_->getGlobalFrame();
  result->path.header.stamp = node_->now();

  if (state_result.use_execution_outcome)
  {
    result->outcome = execution.getOutcome();
    result->message = execution.getMessage();
  }
  else
  {
    result->outcome = state_result.outcome;
    result->message = state_result.message;
  }

  if (state_result.use_execution_plan)
  {
    if (const auto plan = execution.getPlan())
    {
      result->path.poses = *plan;
    }
    result->cost = execution.getCost();
  }

  if (state_result.completion == Completion::SUCCEED)
  {
    goal_handle->succeed(result);
  }
  else if (state_result.completion == Completion::ABORT)
  {
    goal_handle->abort(result);
  }
  else if (state_result.completion == Completion::CANCELED)
  {
    goal_handle->canceled(result);
  }
  return false;
}

} /* namespace mbf_abstract_nav */

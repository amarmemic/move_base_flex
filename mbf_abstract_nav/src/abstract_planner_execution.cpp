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
 *  abstract_planner_execution.cpp
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#include "mbf_abstract_nav/abstract_planner_execution.hpp"

namespace mbf_abstract_nav
{

AbstractPlannerExecution::AbstractPlannerExecution(const std::string& name,
                                                   const mbf_abstract_core::AbstractPlanner::Ptr& planner_ptr,
                                                   const mbf_utility::RobotInformation::ConstPtr& robot_info,
                                                   const rclcpp::Node::SharedPtr& node_handle)
  : AbstractExecutionBase(name, robot_info, node_handle)
  , planner_(planner_ptr)
  , state_(INITIALIZED)
  , max_retries_(0)
  , planning_(false)
  , has_new_start_(false)
  , has_new_goal_(false)
  , node_handle_(node_handle)
  , patience_(0, 0)
{
  auto param_desc = rcl_interfaces::msg::ParameterDescriptor{};
  if(!node_handle_->has_parameter("planner_frequency"))
  {
    param_desc.description = "The rate in Hz at which to run the planning loop";
    node_handle_->declare_parameter("planner_frequency", rclcpp::ParameterValue(0.0), param_desc);
  }
  if(!node_handle_->has_parameter("planner_patience"))
  {
    param_desc.description = "How long the planner will wait in seconds in an attempt to find a valid plan before giving up";
    node_handle_->declare_parameter("planner_patience", rclcpp::ParameterValue(5.0), param_desc);
  }
  if(!node_handle_->has_parameter("planner_max_retries"))
  {
    param_desc.description = "How many times we will recall the planner in an attempt to find a valid plan before giving up";
    node_handle_->declare_parameter("planner_max_retries", rclcpp::ParameterValue(-1), param_desc);
  }
  node_handle_->get_parameter("planner_frequency", frequency_);
  double patience;
  node_handle_->get_parameter("planner_patience", patience);
  patience_ = rclcpp::Duration::from_seconds(patience);
  node_handle_->get_parameter("planner_max_retries", max_retries_);

  // dynamically reconfigurable parameters
  dyn_params_handler_ = node_handle_->add_on_set_parameters_callback(
      std::bind(&AbstractPlannerExecution::reconfigure, this, std::placeholders::_1));
}

AbstractPlannerExecution::~AbstractPlannerExecution()
{
}

template <typename _Iter>
double sumDistance(_Iter _begin, _Iter _end)
{
  // helper function to get the distance of a path.
  // in C++11, we could add static_assert on the interator_type.
  double dist = 0.;

  // minimum length of the path is 2.
  if (std::distance(_begin, _end) < 2)
    return dist;

  // two pointer iteration
  for (_Iter next = _begin + 1; next != _end; ++_begin, ++next)
    dist += mbf_utility::distance(*_begin, *next);

  return dist;
}

double AbstractPlannerExecution::getCost() const
{
  return cost_;
}

rcl_interfaces::msg::SetParametersResult
AbstractPlannerExecution::reconfigure(std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<std::mutex> guard(configuration_mutex_);
  rcl_interfaces::msg::SetParametersResult result;

  for (const rclcpp::Parameter& param : parameters)
  {
    const auto& param_name = param.get_name();
    if (param_name == "planner_frequency")
    {
      frequency_ = param.as_double();
    }
    else if (param_name == "planner_patience")
    {
      try
      {
          patience_ = rclcpp::Duration::from_seconds(param.as_double());
      }
      catch (std::exception& ex)
      {
        RCLCPP_ERROR(rclcpp::get_logger("AbstractPlannerExecution"), "Failed to set planner_patience: %s",
                     ex.what());
        patience_ = rclcpp::Duration(0,0);
      }
    }
    else if (param_name == "planner_max_retries")
    {
      max_retries_ = param.as_int();
    }
  }
  result.successful = true;
  return result;
}


typename AbstractPlannerExecution::PlanningState AbstractPlannerExecution::getState() const
{
  return state_;
}

void AbstractPlannerExecution::setState(PlanningState state)
{
  state_ = state;
}


std::optional<rclcpp::Time> AbstractPlannerExecution::getLastValidPlanTime() const
{
  // TODO: clarify if still needed, see header
  if (state_ != FOUND_PLAN)
  {
    return std::nullopt;
  }
  return last_valid_plan_time_;
}


bool AbstractPlannerExecution::isPatienceExceeded() const
{
  // measured in wall time, see last_call_start_time_
  return !(patience_ == rclcpp::Duration(0, 0)) &&
         (rclcpp::Duration(std::chrono::steady_clock::now() - last_call_start_time_) > patience_);
}


std::optional<std::vector<geometry_msgs::msg::PoseStamped>> AbstractPlannerExecution::getPlan() const
{
  if (state_ != FOUND_PLAN)
  {
    return std::nullopt;
  }
  return plan_;
}


bool AbstractPlannerExecution::setNewGoal(const geometry_msgs::msg::PoseStamped &goal, double tolerance)
{
  const PlanningState state = getState();

  if ((state != STARTED) && (state != PLANNING))
  {
    return false;  // planning is not running, nobody would take the goal over or is initializing
  }

  if (has_new_goal_)
  {
    return false;  // previous goal not taken over yet, so reject until executor react on previous request
  }

  goal_ = goal;
  tolerance_ = tolerance;
  has_new_goal_ = true;
  return true;
}


bool AbstractPlannerExecution::setNewStart(const geometry_msgs::msg::PoseStamped &start)
{
  const PlanningState state = state_;
  if (state != STARTED && state != PLANNING)
  {
    return false;  // planning is not running, nobody would take the start over
  }
  if (has_new_start_)
  {
    return false;  // previous start not taken over yet
  }
  start_ = start;
  has_new_start_ = true;
  return true;
}

// TODO: check this 
bool AbstractPlannerExecution::setNewStartAndGoal(const geometry_msgs::msg::PoseStamped& start,
                                                  const geometry_msgs::msg::PoseStamped& goal,
                                                  double tolerance)
{
  const PlanningState state = state_;
  if (state != STARTED && state != PLANNING)
  {
    return false;  // planning is not running, nobody would take start and goal over
  }
  if (has_new_start_ || has_new_goal_)
  {
    return false;  // previous start or goal not taken over yet
  }
  start_ = start;
  goal_ = goal;
  tolerance_ = tolerance;
  has_new_start_ = true;
  has_new_goal_ = true;
  return true;
}

bool AbstractPlannerExecution::start(const geometry_msgs::msg::PoseStamped& start,
                                     const geometry_msgs::msg::PoseStamped& goal, double tolerance)
{
  // only one caller gets through; planning_ is reset when run() is left
  bool expected = false;
  if (!planning_.compare_exchange_strong(expected, true))
  {
    return false;  // already planning
  }
  start_ = start;
  goal_ = goal;
  tolerance_ = tolerance;

  const geometry_msgs::msg::Point& s = start.pose.position;
  const geometry_msgs::msg::Point& g = goal.pose.position;

  RCLCPP_DEBUG_STREAM(node_handle_->get_logger() ,"Start planning from the start pose: ("
                   << s.x << ", " << s.y << ", " << s.z << ")"
                   << " to the goal pose: (" << g.x << ", " << g.y << ", " << g.z << ")");

  return AbstractExecutionBase::start();
}


bool AbstractPlannerExecution::cancel()
{
  cancel_ = true; // force cancel immediately, as the call to cancel in the planner can take a while

  // returns false if cancel is not implemented or rejected by the planner (will run until completion)
  if (!planner_->cancel())
  {
    RCLCPP_DEBUG_STREAM(node_handle_->get_logger(),
                        "Cancel planning failed or is not supported by the plugin. "
                            << "Wait until the current planning finished!");

    return false;
  }
  return true;
}

uint32_t AbstractPlannerExecution::makePlan(const geometry_msgs::msg::PoseStamped& start,
                                            const geometry_msgs::msg::PoseStamped& goal, 
                                            double tolerance,
                                            std::vector<geometry_msgs::msg::PoseStamped>& plan, 
                                            double& cost,
                                            std::string& message)
{
  return planner_->makePlan(start, goal, tolerance, plan, cost, message);
}

void AbstractPlannerExecution::tryStoreAsGlobalPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan,
                                                    double cost)
{
  std::vector<geometry_msgs::msg::PoseStamped> global_plan;
  if (!transformPlanToGlobalFrame(plan, global_plan))
  {
    outcome_ = mbf_msgs::action::GetPath::Result::TF_ERROR;
    message_ = "Could not transform the plan to the global frame!";
    RCLCPP_ERROR_STREAM(node_handle_->get_logger(), message_);
    setState(TF_ERROR);
    return;
  }

  if (global_plan.empty())
  {
    outcome_ = mbf_msgs::action::GetPath::Result::EMPTY_PATH;
    message_ = "Global planner returned an empty path!";
    RCLCPP_ERROR_STREAM(node_handle_->get_logger(), message_);
    setState(EMPTY_PATH);
    return;
  }

  RCLCPP_DEBUG_STREAM(node_handle_->get_logger(), "Successfully found a plan.");

  plan_ = global_plan;
  cost_ = cost;
  // estimate the cost based on the distance if its zero.
  if (cost_ == 0)
    cost_ = sumDistance(plan_.begin(), plan_.end());

  last_valid_plan_time_ = node_handle_->now();
  setState(FOUND_PLAN);
}

bool AbstractPlannerExecution::transformPlanToGlobalFrame(const std::vector<geometry_msgs::msg::PoseStamped>& plan,
                                                          std::vector<geometry_msgs::msg::PoseStamped>& global_plan) const
{
  global_plan.clear();
  global_plan.reserve(plan.size());
  for (const geometry_msgs::msg::PoseStamped& pose : plan)
  {
    geometry_msgs::msg::PoseStamped global_pose;
    if (!mbf_utility::transformPose(node_handle_, robot_info_->getTransformListener(), robot_info_->getGlobalFrame(),
                                    robot_info_->getTfTimeout(), pose, global_pose))
    {
      RCLCPP_ERROR_STREAM(node_handle_->get_logger(), "Can not transform pose from the \"" << pose.header.frame_id
                          << "\" frame into the \"" << robot_info_->getGlobalFrame() << "\" frame !");
      return false;
    }
    global_plan.push_back(global_pose);
  }
  return true;
}

void AbstractPlannerExecution::updateStartAndGoalIfRequested(geometry_msgs::msg::PoseStamped& current_start,
                                                             geometry_msgs::msg::PoseStamped& current_goal,
                                                             double& current_tolerance)
{
  if (has_new_start_)
  {
    current_start = start_;
    RCLCPP_INFO_STREAM(node_handle_->get_logger(), "A new start pose is available. Planning "
                                                   "with the new start pose!");
    const geometry_msgs::msg::Point& s = start_.pose.position;
    RCLCPP_INFO_STREAM(node_handle_->get_logger(),
                       "New planning start pose: (" << s.x << ", " << s.y << ", " << s.z << ")");
  
    has_new_start_ = false;
  }
  if (has_new_goal_)
  {
    current_goal = goal_;
    current_tolerance = tolerance_;
    RCLCPP_INFO_STREAM(
        node_handle_->get_logger(),
        "A new goal pose is available. Planning with the new goal pose and the tolerance: " << current_tolerance);
    const geometry_msgs::msg::Point& g = goal_.pose.position;
    RCLCPP_INFO_STREAM(node_handle_->get_logger(),
                       "New goal pose: (" << g.x << ", " << g.y << ", " << g.z << ")");
    has_new_goal_ = false;
  }
}

void AbstractPlannerExecution::run()
{
  // TODO: delete planning_ forever (check start handling)
  int retries = 0;
  geometry_msgs::msg::PoseStamped current_start = start_;
  geometry_msgs::msg::PoseStamped current_goal = goal_;
  double current_tolerance = tolerance_;
  last_call_start_time_ = std::chrono::steady_clock::now();

  // TODO: why here valid because we start planning for first time ?
  last_valid_plan_time_ = node_handle_->now();

  // start our planning; only after the initial copy of start and goal, the setters are accepted from now on
  setState(STARTED);

  try
  {
    while (rclcpp::ok())
    {
      if (should_exit_)
      {
        // Early exit if should_exit_ is set
        handle_thread_interrupted();
        planning_ = false;
        return;
      }

      if (cancel_)
      {
        // Early exit if the planning has been canceled
        RCLCPP_INFO_STREAM(node_handle_->get_logger(), "The global planner has been canceled!");
        setState(CANCELED);
        planning_ = false;
        return;
      }

      // update start and goal at runtime
      updateStartAndGoalIfRequested(current_start, current_goal, current_tolerance);

      // call the planner
      std::vector<geometry_msgs::msg::PoseStamped> plan;
      double cost = 0.0;
      setState(PLANNING);
      outcome_ = makePlan(current_start, current_goal, current_tolerance, plan, cost, message_);
      const bool success = outcome_ < 10;

      // dont let reconfigure while testing patience
      std::lock_guard<std::mutex> guard(configuration_mutex_);

      if (cancel_ && !isPatienceExceeded())
      {
        // Early exit if the planning has been canceled while planning, but not due to patience exceeded
        RCLCPP_INFO_STREAM(node_handle_->get_logger(), "The planner \"" << name_ << "\" has been canceled!");
        setState(CANCELED);
        planning_ = false;
        return;
      }

      // if plan created then try to store to global plan; ends the planning in any case
      if (success)
      {
        tryStoreAsGlobalPlan(plan, cost);
        planning_ = false;
        return;
      }

      // check if max retries reached
      if (max_retries_ > 0 && ++retries > max_retries_)
      {
        RCLCPP_INFO_STREAM(node_handle_->get_logger(),
                           "Planning reached max retries! (" << max_retries_ << ")");
        setState(MAX_RETRIES);
        planning_ = false;
        return;
      }

      // check watchdog and leave if triggered
      if (isPatienceExceeded())
      {
        // Patience exceeded is handled at two levels: here to stop retrying planning when max_retries is
        // disabled, and on the navigation server when the planner doesn't return for more that patience seconds.
        // In the second case, the navigation server has tried to cancel planning (possibly without success, as
        // old nav_core-based planners do not support canceling), and we add here the fact to the log for info
        RCLCPP_INFO_STREAM(node_handle_->get_logger(),
                           "Planning patience (" << patience_.seconds() << "s) has been exceeded"
                                                 << (cancel_ ? "; planner canceled!" : ""));
        setState(PAT_EXCEEDED);
        planning_ = false;
        return;
      }

      // if retries are disabled then return with NO_PLAN_FOUND immediatly
      if (max_retries_ == 0)
      {
        RCLCPP_INFO_STREAM(node_handle_->get_logger(),"Planning could not find a plan!");
        setState(NO_PLAN_FOUND);
        planning_ = false;
        return;
      }

      RCLCPP_DEBUG_STREAM(node_handle_->get_logger(), "Planning could not find a plan! "
                                                                            "Trying again...");
    } // while (rclcpp::ok())
  }
  catch (...)
  {
    RCLCPP_WARN_STREAM(node_handle_->get_logger(), "Unknown error occurred.");
    setState(INTERNAL_ERROR);
  }
  planning_ = false;
}

void AbstractPlannerExecution::handle_thread_interrupted()
{
  // Planner thread interrupted; probably we have exceeded planner patience
  RCLCPP_WARN_STREAM(node_handle_->get_logger(), "Planner thread interrupted!");
  setState(STOPPED);
}

} /* namespace mbf_abstract_nav */


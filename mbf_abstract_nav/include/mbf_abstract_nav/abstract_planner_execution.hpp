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
 *  abstract_planner_execution.hpp
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#ifndef MBF_ABSTRACT_NAV__ABSTRACT_PLANNER_EXECUTION_HPP_
#define MBF_ABSTRACT_NAV__ABSTRACT_PLANNER_EXECUTION_HPP_

#include <atomic>
#include <chrono>
#include <map>
#include <string>
#include <vector>
#include <mutex>
#include <memory>
#include <optional>
#include <rclcpp/parameter.hpp>
#include "rclcpp/rclcpp.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <mbf_abstract_core/abstract_planner.hpp>

#include <mbf_msgs/action/get_path.hpp>

#include <mbf_utility/robot_information.hpp>
#include <mbf_utility/navigation_utility.hpp>

#include "mbf_abstract_nav/abstract_execution_base.hpp"

namespace mbf_abstract_nav
{

/**
 * @defgroup planner_execution Planner Execution Classes
 * @brief The planner execution classes are derived from the AbstractPlannerExecution and extend the functionality.
 *        The base planner execution code is located in the AbstractPlannerExecution.
 */

/**
 * @brief The AbstractPlannerExecution class loads and binds the global planner plugin. It contains a thread running
 *        the plugin in a cycle to plan and re-plan. An internal state is saved and will be pulled by the server, which
 *        controls the global planner execution. Due to a state change it wakes up all threads connected to the
 *        condition variable.
 *
 * @ingroup abstract_server planner_execution
 */
  class AbstractPlannerExecution : public AbstractExecutionBase
  {
  public:

    //! shared pointer type to the @ref planner_execution "planner execution".
    typedef std::shared_ptr<AbstractPlannerExecution > Ptr;

    /**
     * @brief Constructor
     * @param name Name of this execution
     * @param planner_ptr Pointer to the planner
     * @param robot_info Current robot state
     * @param config Initial configuration for this execution
     */
    AbstractPlannerExecution(const std::string& name, const mbf_abstract_core::AbstractPlanner::Ptr& planner_ptr,
                             const mbf_utility::RobotInformation::ConstPtr& robot_info,
                             const rclcpp::Node::SharedPtr& node_handle);

    /**
     * @brief Destructor
     */
    virtual ~AbstractPlannerExecution();
    
    /**
     * @brief Returns the plan found by the planning loop.
     * @return the plan in the global frame, or std::nullopt if the state is not FOUND_PLAN
     */
    std::optional<std::vector<geometry_msgs::msg::PoseStamped>> getPlan() const;

    /**
     * @brief Returns the time the plan was found.
     * @return time the plan was found, or std::nullopt if the state is not FOUND_PLAN
     * @todo Clarify if this is still needed: there is no caller, and last_valid_plan_time_ is also set at the start
     *       of run(), before any valid plan exists. Either move it together with plan_ and cost_ into one plan
     *       result or remove it.
     */
    std::optional<rclcpp::Time> getLastValidPlanTime() const;

    /**
     * @brief Checks whether the patience was exceeded.
     * @return true, if the patience duration was exceeded.
     */
    bool isPatienceExceeded() const;

    /**
     * @brief Internal states
     */
    enum PlanningState
    {
      INITIALIZED,  ///< Planner initialized.
      STARTED,      ///< Planner started.
      PLANNING,     ///< Executing the plugin.
      FOUND_PLAN,   ///< Found a valid plan.
      MAX_RETRIES,  ///< Exceeded the maximum number of retries without a valid command.
      PAT_EXCEEDED, ///< Exceeded the patience time without a valid command.
      NO_PLAN_FOUND,///< No plan has been found (MAX_RETRIES and PAT_EXCEEDED are 0).
      CANCELED,     ///< The planner has been canceled.
      STOPPED,      ///< The planner has been stopped.
      INTERNAL_ERROR,///< An internal error occurred.
      TF_ERROR,     ///< The plan could not be transformed to the global frame.
      EMPTY_PATH    ///< The planner returned an empty plan.
    };

    /**
     * @brief Returns the current internal state
     * @return the current internal state
     */
    PlanningState getState() const;

    /**
     * @brief Gets planning frequency
     */
    double getFrequency() const { return frequency_; };

    /**
     * @brief Gets computed costs
     * @return The costs of the computed path
     */
    double getCost() const;

    /**
     * @brief Cancel the planner execution. This calls the cancel method of the planner plugin.
     * This could be useful if the computation takes too much time, or if we are aborting the navigation.
     * @return true, if the planner plugin tries / tried to cancel the planning step.
     */
    virtual bool cancel();

    /**
     * @brief Sets a new goal pose for the planner execution; the planning loop takes it over in its next cycle.
     * @note Lock-free handover, see has_new_goal_: only a single thread may call the setters of this execution.
     * @param goal the new goal pose
     * @param tolerance tolerance to the goal for the planning
     * @return false if the planning is not running (state neither STARTED nor PLANNING) or the previous goal
     *         has not been taken over yet; the new goal is dropped in this case
     */
    bool setNewGoal(const geometry_msgs::msg::PoseStamped &goal, double tolerance);

    /**
     * @brief Sets a new start pose for the planner execution; the planning loop takes it over in its next cycle.
     * @note Lock-free handover, see has_new_start_: only a single thread may call the setters of this execution.
     * @param start new start pose
     * @return false if the planning is not running (state neither STARTED nor PLANNING) or the previous start
     *         has not been taken over yet; the new start is dropped in this case
     */
    bool setNewStart(const geometry_msgs::msg::PoseStamped &start);

    /**
     * @brief Sets a new start and goal pose for the planner execution.
     * @note Lock-free handover, see has_new_start_ and has_new_goal_: only a single thread may call the setters
     *       of this execution. Start and goal are handed over separately, so the planning loop may run one cycle
     *       with the new start and the previous goal.
     * @param start new start pose
     * @param goal new goal pose
     * @param tolerance tolerance to the new goal for the planning
     * @return false if the planning is not running (state neither STARTED nor PLANNING) or the previous start
     *         or goal has not been taken over yet; nothing is set in this case
     */
    bool setNewStartAndGoal(const geometry_msgs::msg::PoseStamped& start, const geometry_msgs::msg::PoseStamped& goal,
                            double tolerance);

    /**
     * @brief Starts the planner execution thread with the given parameters.
     * @param start start pose for the planning
     * @param goal goal pose for the planning
     * @param tolerance tolerance to the goal pose for the planning
     * @return true, if the planner thread has been started, false if the thread is already running.
     */
    bool start(const geometry_msgs::msg::PoseStamped& start, const geometry_msgs::msg::PoseStamped& goal,
               double tolerance);

    /**
     * @brief Is called by the server thread to reconfigure the controller execution, if a user uses dynamic reconfigure
     *        to reconfigure the current state.
     * @param parameters Vector parameters that are being reconfigured.
     */
    rcl_interfaces::msg::SetParametersResult reconfigure(std::vector<rclcpp::Parameter> parameters);

  protected:

    //! the local planer to calculate the robot trajectory
    mbf_abstract_core::AbstractPlanner::Ptr planner_;

    //! the name of the loaded planner plugin
    std::string plugin_name_;

    /**
     * @brief The main run method, a thread will execute this method. It contains the main planner execution loop.
     */
    virtual void run();

    //! Helper method for cleaning up the state when the planner thread was interrupted.
    void handle_thread_interrupted();

  private:

    /**
     * @brief calls the planner plugin to make a plan from the start pose to the goal pose with the given tolerance,
     *        if a goal tolerance is enabled in the planner plugin.
     * @param start The start pose for planning
     * @param goal The goal pose for planning
     * @param tolerance The goal tolerance
     * @param plan The computed plan by the plugin
     * @param cost The computed costs for the corresponding plan
     * @param message An optional message which should correspond with the returned outcome
     * @return An outcome number, see also the action definition in the GetPath.action file
     */
    virtual uint32_t makePlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal,
        double tolerance,
        std::vector<geometry_msgs::msg::PoseStamped> &plan,
        double &cost,
        std::string &message);

    /**
     * @brief Takes over a new start pose, goal pose and tolerance, if they have been set since the last call.
     * @param current_start Start pose used for planning; replaced if a new start pose is available.
     * @param current_goal Goal pose used for planning; replaced if a new goal pose is available.
     * @param current_tolerance Goal tolerance used for planning; replaced together with the goal pose.
     */
    void updateStartAndGoalIfRequested(geometry_msgs::msg::PoseStamped& current_start,
                                       geometry_msgs::msg::PoseStamped& current_goal,
                                       double& current_tolerance);

    /**
     * @brief Transforms a plan to the global frame of the robot information.
     * @param plan Input plan to be transformed.
     * @param global_plan Output plan in the global frame.
     * @return true, if the transformation succeeded, false otherwise
     */
    bool transformPlanToGlobalFrame(const std::vector<geometry_msgs::msg::PoseStamped>& plan,
                                    std::vector<geometry_msgs::msg::PoseStamped>& global_plan) const;

    /**
     * @brief Transforms the plan returned by the planner plugin to the global frame, checks it and stores it.
     *        Sets the final state: TF_ERROR if the transformation fails, EMPTY_PATH if the plan is empty,
     *        FOUND_PLAN otherwise. The planning loop ends after it in any case.
     * @param plan Plan returned by the planner plugin.
     * @param cost Cost returned by the planner plugin; estimated from the path length if zero.
     */
    void tryStoreAsGlobalPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan, double cost);

    /**
     * @brief Sets the internal state, thread communication safe
     * @param state the current state
     */
    void setState(PlanningState state);


    //! dynamic reconfigure mutex for a thread safe communication
    mutable std::mutex configuration_mutex_;

    /**
     * Lock-free handover of a new goal_ / tolerance_ from the setter thread to the planning loop:
     * false: goal_ and tolerance_ belong to the setter, which may write them and then sets the flag.
     * true:  they belong to the planning loop, which copies them and then resets the flag.
     * Assumption: there is only a single setter thread. This holds as each goal gets its own execution, which is
     * only used by the action thread of that goal. Concurrent setter calls from several threads are not supported.
     */
    std::atomic<bool> has_new_goal_;

    //! Lock-free handover of a new start_; same protocol and assumption as has_new_goal_.
    std::atomic<bool> has_new_start_;

    //! the last call start time, updated each cycle. Wall clock (steady), not the node clock: with sim time
    //! running faster than real time, the planner's compute time would otherwise eat up the patience
    std::chrono::steady_clock::time_point last_call_start_time_;

    //! the last time a valid plan has been computed.
    rclcpp::Time last_valid_plan_time_;

    /**
     * Global plan; written by the planning loop before it sets FOUND_PLAN and not written afterwards, so it is
     * only read once the state is FOUND_PLAN (see getPlan). The same holds for last_valid_plan_time_.
     * Assumption: start() is called only once per execution, as each goal gets its own execution. A second run
     * would write plan_ again while it may still be read.
     */
    std::vector<geometry_msgs::msg::PoseStamped> plan_;

    //! current global plan cost
    double cost_;

    //! the current start pose used for planning
    geometry_msgs::msg::PoseStamped start_;
    

    //! the current goal pose used for planning
    geometry_msgs::msg::PoseStamped goal_;

    //! optional goal tolerance, in meters
    double tolerance_;

    //! planning cycle frequency (used only when running full navigation; we store here for grouping parameters nicely)
    double frequency_;

    //! planning patience duration time
    rclcpp::Duration patience_;

    //! planning max retries
    int max_retries_;

    //! true from a successful start() until run() is left; start() claims it via compare_exchange, so only one
    //! caller gets through. start_, goal_ and tolerance_ written by start() are visible in run() via the thread
    //! creation in AbstractExecutionBase::start().
    std::atomic<bool> planning_;

    //! robot frame used for computing the current robot pose
    std::string robot_frame_;

    //! the global frame in which the planner needs to plan
    std::string global_frame_;

    //! current internal state
    std::atomic<PlanningState> state_;

    //! the node handle ptr
    rclcpp::Node::SharedPtr node_handle_;

    // dynamic configuration
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;
  };

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__ABSTRACT_PLANNER_EXECUTION_HPP_ */

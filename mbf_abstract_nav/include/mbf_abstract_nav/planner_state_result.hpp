#ifndef MBF_ABSTRACT_NAV__PLANNER_STATE_RESULT_HPP_
#define MBF_ABSTRACT_NAV__PLANNER_STATE_RESULT_HPP_

#include <cstdint>
#include <string>

namespace mbf_abstract_nav
{

//! How the goal handle is completed; NONE keeps the goal running
enum class Completion { NONE, SUCCEED, ABORT, CANCELED };

class PlannerStateResult
{
public:
  PlannerStateResult(Completion completion = Completion::NONE,
                     bool active = true,
                     uint8_t outcome = 0,
                     const std::string &message = "",
                     bool use_execution_outcome = false,
                     bool use_execution_plan = false)
    : completion(completion)
    , active(active)
    , outcome(outcome)
    , message(message)
    , use_execution_outcome(use_execution_outcome)
    , use_execution_plan(use_execution_plan)
  {}

  Completion completion;
  //! true keeps the planner active; false ends the planner action
  bool active;
  uint8_t outcome;
  std::string message;
  //! take outcome and message from the planner execution instead of the fields above
  bool use_execution_outcome;
  //! take plan and cost from the planner execution
  bool use_execution_plan;
};

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__PLANNER_STATE_RESULT_HPP_ */

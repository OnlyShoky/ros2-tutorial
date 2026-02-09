// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from simple_arm_interfaces:action/MoveArm.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "simple_arm_interfaces/action/move_arm.hpp"


#ifndef SIMPLE_ARM_INTERFACES__ACTION__DETAIL__MOVE_ARM__BUILDER_HPP_
#define SIMPLE_ARM_INTERFACES__ACTION__DETAIL__MOVE_ARM__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "simple_arm_interfaces/action/detail/move_arm__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_Goal_target_position
{
public:
  Init_MoveArm_Goal_target_position()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::simple_arm_interfaces::action::MoveArm_Goal target_position(::simple_arm_interfaces::action::MoveArm_Goal::_target_position_type arg)
  {
    msg_.target_position = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_Goal msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_Goal>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_Goal_target_position();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_Result_message
{
public:
  explicit Init_MoveArm_Result_message(::simple_arm_interfaces::action::MoveArm_Result & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_Result message(::simple_arm_interfaces::action::MoveArm_Result::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_Result msg_;
};

class Init_MoveArm_Result_success
{
public:
  Init_MoveArm_Result_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_Result_message success(::simple_arm_interfaces::action::MoveArm_Result::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_MoveArm_Result_message(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_Result msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_Result>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_Result_success();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_Feedback_current_position
{
public:
  Init_MoveArm_Feedback_current_position()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::simple_arm_interfaces::action::MoveArm_Feedback current_position(::simple_arm_interfaces::action::MoveArm_Feedback::_current_position_type arg)
  {
    msg_.current_position = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_Feedback msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_Feedback>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_Feedback_current_position();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_SendGoal_Request_goal
{
public:
  explicit Init_MoveArm_SendGoal_Request_goal(::simple_arm_interfaces::action::MoveArm_SendGoal_Request & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Request goal(::simple_arm_interfaces::action::MoveArm_SendGoal_Request::_goal_type arg)
  {
    msg_.goal = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Request msg_;
};

class Init_MoveArm_SendGoal_Request_goal_id
{
public:
  Init_MoveArm_SendGoal_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_SendGoal_Request_goal goal_id(::simple_arm_interfaces::action::MoveArm_SendGoal_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_MoveArm_SendGoal_Request_goal(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_SendGoal_Request>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_SendGoal_Request_goal_id();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_SendGoal_Response_stamp
{
public:
  explicit Init_MoveArm_SendGoal_Response_stamp(::simple_arm_interfaces::action::MoveArm_SendGoal_Response & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Response stamp(::simple_arm_interfaces::action::MoveArm_SendGoal_Response::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Response msg_;
};

class Init_MoveArm_SendGoal_Response_accepted
{
public:
  Init_MoveArm_SendGoal_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_SendGoal_Response_stamp accepted(::simple_arm_interfaces::action::MoveArm_SendGoal_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_MoveArm_SendGoal_Response_stamp(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_SendGoal_Response>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_SendGoal_Response_accepted();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_SendGoal_Event_response
{
public:
  explicit Init_MoveArm_SendGoal_Event_response(::simple_arm_interfaces::action::MoveArm_SendGoal_Event & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Event response(::simple_arm_interfaces::action::MoveArm_SendGoal_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Event msg_;
};

class Init_MoveArm_SendGoal_Event_request
{
public:
  explicit Init_MoveArm_SendGoal_Event_request(::simple_arm_interfaces::action::MoveArm_SendGoal_Event & msg)
  : msg_(msg)
  {}
  Init_MoveArm_SendGoal_Event_response request(::simple_arm_interfaces::action::MoveArm_SendGoal_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_MoveArm_SendGoal_Event_response(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Event msg_;
};

class Init_MoveArm_SendGoal_Event_info
{
public:
  Init_MoveArm_SendGoal_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_SendGoal_Event_request info(::simple_arm_interfaces::action::MoveArm_SendGoal_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_MoveArm_SendGoal_Event_request(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_SendGoal_Event msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_SendGoal_Event>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_SendGoal_Event_info();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_GetResult_Request_goal_id
{
public:
  Init_MoveArm_GetResult_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::simple_arm_interfaces::action::MoveArm_GetResult_Request goal_id(::simple_arm_interfaces::action::MoveArm_GetResult_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_GetResult_Request>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_GetResult_Request_goal_id();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_GetResult_Response_result
{
public:
  explicit Init_MoveArm_GetResult_Response_result(::simple_arm_interfaces::action::MoveArm_GetResult_Response & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_GetResult_Response result(::simple_arm_interfaces::action::MoveArm_GetResult_Response::_result_type arg)
  {
    msg_.result = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Response msg_;
};

class Init_MoveArm_GetResult_Response_status
{
public:
  Init_MoveArm_GetResult_Response_status()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_GetResult_Response_result status(::simple_arm_interfaces::action::MoveArm_GetResult_Response::_status_type arg)
  {
    msg_.status = std::move(arg);
    return Init_MoveArm_GetResult_Response_result(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_GetResult_Response>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_GetResult_Response_status();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_GetResult_Event_response
{
public:
  explicit Init_MoveArm_GetResult_Event_response(::simple_arm_interfaces::action::MoveArm_GetResult_Event & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_GetResult_Event response(::simple_arm_interfaces::action::MoveArm_GetResult_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Event msg_;
};

class Init_MoveArm_GetResult_Event_request
{
public:
  explicit Init_MoveArm_GetResult_Event_request(::simple_arm_interfaces::action::MoveArm_GetResult_Event & msg)
  : msg_(msg)
  {}
  Init_MoveArm_GetResult_Event_response request(::simple_arm_interfaces::action::MoveArm_GetResult_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_MoveArm_GetResult_Event_response(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Event msg_;
};

class Init_MoveArm_GetResult_Event_info
{
public:
  Init_MoveArm_GetResult_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_GetResult_Event_request info(::simple_arm_interfaces::action::MoveArm_GetResult_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_MoveArm_GetResult_Event_request(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_GetResult_Event msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_GetResult_Event>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_GetResult_Event_info();
}

}  // namespace simple_arm_interfaces


namespace simple_arm_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveArm_FeedbackMessage_feedback
{
public:
  explicit Init_MoveArm_FeedbackMessage_feedback(::simple_arm_interfaces::action::MoveArm_FeedbackMessage & msg)
  : msg_(msg)
  {}
  ::simple_arm_interfaces::action::MoveArm_FeedbackMessage feedback(::simple_arm_interfaces::action::MoveArm_FeedbackMessage::_feedback_type arg)
  {
    msg_.feedback = std::move(arg);
    return std::move(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_FeedbackMessage msg_;
};

class Init_MoveArm_FeedbackMessage_goal_id
{
public:
  Init_MoveArm_FeedbackMessage_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveArm_FeedbackMessage_feedback goal_id(::simple_arm_interfaces::action::MoveArm_FeedbackMessage::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_MoveArm_FeedbackMessage_feedback(msg_);
  }

private:
  ::simple_arm_interfaces::action::MoveArm_FeedbackMessage msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::simple_arm_interfaces::action::MoveArm_FeedbackMessage>()
{
  return simple_arm_interfaces::action::builder::Init_MoveArm_FeedbackMessage_goal_id();
}

}  // namespace simple_arm_interfaces

#endif  // SIMPLE_ARM_INTERFACES__ACTION__DETAIL__MOVE_ARM__BUILDER_HPP_

// generated from rosidl_typesupport_c/resource/idl__type_support.cpp.em
// with input from simple_arm_interfaces:action/MoveArm.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "simple_arm_interfaces/action/detail/move_arm__struct.h"
#include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
#include "simple_arm_interfaces/action/detail/move_arm__functions.h"
#include "rosidl_typesupport_c/identifier.h"
#include "rosidl_typesupport_c/message_type_support_dispatch.h"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_c/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_Goal_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_Goal_type_support_ids_t;

static const _MoveArm_Goal_type_support_ids_t _MoveArm_Goal_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_Goal_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_Goal_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_Goal_type_support_symbol_names_t _MoveArm_Goal_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_Goal)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_Goal)),
  }
};

typedef struct _MoveArm_Goal_type_support_data_t
{
  void * data[2];
} _MoveArm_Goal_type_support_data_t;

static _MoveArm_Goal_type_support_data_t _MoveArm_Goal_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_Goal_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_Goal_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_Goal_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_Goal_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_Goal_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_Goal_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_Goal__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_Goal__get_type_description,
  &simple_arm_interfaces__action__MoveArm_Goal__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_Goal)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_Goal_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_Result_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_Result_type_support_ids_t;

static const _MoveArm_Result_type_support_ids_t _MoveArm_Result_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_Result_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_Result_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_Result_type_support_symbol_names_t _MoveArm_Result_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_Result)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_Result)),
  }
};

typedef struct _MoveArm_Result_type_support_data_t
{
  void * data[2];
} _MoveArm_Result_type_support_data_t;

static _MoveArm_Result_type_support_data_t _MoveArm_Result_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_Result_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_Result_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_Result_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_Result_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_Result_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_Result_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_Result__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_Result__get_type_description,
  &simple_arm_interfaces__action__MoveArm_Result__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_Result)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_Result_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_Feedback_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_Feedback_type_support_ids_t;

static const _MoveArm_Feedback_type_support_ids_t _MoveArm_Feedback_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_Feedback_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_Feedback_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_Feedback_type_support_symbol_names_t _MoveArm_Feedback_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_Feedback)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_Feedback)),
  }
};

typedef struct _MoveArm_Feedback_type_support_data_t
{
  void * data[2];
} _MoveArm_Feedback_type_support_data_t;

static _MoveArm_Feedback_type_support_data_t _MoveArm_Feedback_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_Feedback_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_Feedback_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_Feedback_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_Feedback_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_Feedback_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_Feedback_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_Feedback__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_Feedback__get_type_description,
  &simple_arm_interfaces__action__MoveArm_Feedback__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_Feedback)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_Feedback_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_SendGoal_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_SendGoal_Request_type_support_ids_t;

static const _MoveArm_SendGoal_Request_type_support_ids_t _MoveArm_SendGoal_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_SendGoal_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_SendGoal_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_SendGoal_Request_type_support_symbol_names_t _MoveArm_SendGoal_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_SendGoal_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_SendGoal_Request)),
  }
};

typedef struct _MoveArm_SendGoal_Request_type_support_data_t
{
  void * data[2];
} _MoveArm_SendGoal_Request_type_support_data_t;

static _MoveArm_SendGoal_Request_type_support_data_t _MoveArm_SendGoal_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_SendGoal_Request_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_SendGoal_Request_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_SendGoal_Request_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_SendGoal_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_SendGoal_Request_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_SendGoal_Request_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Request__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Request__get_type_description,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_SendGoal_Request)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_SendGoal_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_SendGoal_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_SendGoal_Response_type_support_ids_t;

static const _MoveArm_SendGoal_Response_type_support_ids_t _MoveArm_SendGoal_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_SendGoal_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_SendGoal_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_SendGoal_Response_type_support_symbol_names_t _MoveArm_SendGoal_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_SendGoal_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_SendGoal_Response)),
  }
};

typedef struct _MoveArm_SendGoal_Response_type_support_data_t
{
  void * data[2];
} _MoveArm_SendGoal_Response_type_support_data_t;

static _MoveArm_SendGoal_Response_type_support_data_t _MoveArm_SendGoal_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_SendGoal_Response_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_SendGoal_Response_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_SendGoal_Response_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_SendGoal_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_SendGoal_Response_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_SendGoal_Response_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Response__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Response__get_type_description,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_SendGoal_Response)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_SendGoal_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_SendGoal_Event_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_SendGoal_Event_type_support_ids_t;

static const _MoveArm_SendGoal_Event_type_support_ids_t _MoveArm_SendGoal_Event_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_SendGoal_Event_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_SendGoal_Event_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_SendGoal_Event_type_support_symbol_names_t _MoveArm_SendGoal_Event_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_SendGoal_Event)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_SendGoal_Event)),
  }
};

typedef struct _MoveArm_SendGoal_Event_type_support_data_t
{
  void * data[2];
} _MoveArm_SendGoal_Event_type_support_data_t;

static _MoveArm_SendGoal_Event_type_support_data_t _MoveArm_SendGoal_Event_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_SendGoal_Event_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_SendGoal_Event_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_SendGoal_Event_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_SendGoal_Event_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_SendGoal_Event_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_SendGoal_Event_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Event__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Event__get_type_description,
  &simple_arm_interfaces__action__MoveArm_SendGoal_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_SendGoal_Event)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_SendGoal_Event_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
#include "rosidl_typesupport_c/service_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
#include "service_msgs/msg/service_event_info.h"
#include "builtin_interfaces/msg/time.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{
typedef struct _MoveArm_SendGoal_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_SendGoal_type_support_ids_t;

static const _MoveArm_SendGoal_type_support_ids_t _MoveArm_SendGoal_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_SendGoal_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_SendGoal_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_SendGoal_type_support_symbol_names_t _MoveArm_SendGoal_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_SendGoal)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_SendGoal)),
  }
};

typedef struct _MoveArm_SendGoal_type_support_data_t
{
  void * data[2];
} _MoveArm_SendGoal_type_support_data_t;

static _MoveArm_SendGoal_type_support_data_t _MoveArm_SendGoal_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_SendGoal_service_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_SendGoal_service_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_SendGoal_service_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_SendGoal_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t MoveArm_SendGoal_service_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_SendGoal_service_typesupport_map),
  rosidl_typesupport_c__get_service_typesupport_handle_function,
  &MoveArm_SendGoal_Request_message_type_support_handle,
  &MoveArm_SendGoal_Response_message_type_support_handle,
  &MoveArm_SendGoal_Event_message_type_support_handle,
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_CREATE_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    simple_arm_interfaces,
    action,
    MoveArm_SendGoal
  ),
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_DESTROY_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    simple_arm_interfaces,
    action,
    MoveArm_SendGoal
  ),
  &simple_arm_interfaces__action__MoveArm_SendGoal__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_SendGoal__get_type_description,
  &simple_arm_interfaces__action__MoveArm_SendGoal__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_SendGoal)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_SendGoal_service_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_GetResult_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_GetResult_Request_type_support_ids_t;

static const _MoveArm_GetResult_Request_type_support_ids_t _MoveArm_GetResult_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_GetResult_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_GetResult_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_GetResult_Request_type_support_symbol_names_t _MoveArm_GetResult_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_GetResult_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_GetResult_Request)),
  }
};

typedef struct _MoveArm_GetResult_Request_type_support_data_t
{
  void * data[2];
} _MoveArm_GetResult_Request_type_support_data_t;

static _MoveArm_GetResult_Request_type_support_data_t _MoveArm_GetResult_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_GetResult_Request_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_GetResult_Request_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_GetResult_Request_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_GetResult_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_GetResult_Request_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_GetResult_Request_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_GetResult_Request__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_GetResult_Request__get_type_description,
  &simple_arm_interfaces__action__MoveArm_GetResult_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_GetResult_Request)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_GetResult_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_GetResult_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_GetResult_Response_type_support_ids_t;

static const _MoveArm_GetResult_Response_type_support_ids_t _MoveArm_GetResult_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_GetResult_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_GetResult_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_GetResult_Response_type_support_symbol_names_t _MoveArm_GetResult_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_GetResult_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_GetResult_Response)),
  }
};

typedef struct _MoveArm_GetResult_Response_type_support_data_t
{
  void * data[2];
} _MoveArm_GetResult_Response_type_support_data_t;

static _MoveArm_GetResult_Response_type_support_data_t _MoveArm_GetResult_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_GetResult_Response_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_GetResult_Response_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_GetResult_Response_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_GetResult_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_GetResult_Response_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_GetResult_Response_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_GetResult_Response__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_GetResult_Response__get_type_description,
  &simple_arm_interfaces__action__MoveArm_GetResult_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_GetResult_Response)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_GetResult_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_GetResult_Event_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_GetResult_Event_type_support_ids_t;

static const _MoveArm_GetResult_Event_type_support_ids_t _MoveArm_GetResult_Event_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_GetResult_Event_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_GetResult_Event_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_GetResult_Event_type_support_symbol_names_t _MoveArm_GetResult_Event_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_GetResult_Event)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_GetResult_Event)),
  }
};

typedef struct _MoveArm_GetResult_Event_type_support_data_t
{
  void * data[2];
} _MoveArm_GetResult_Event_type_support_data_t;

static _MoveArm_GetResult_Event_type_support_data_t _MoveArm_GetResult_Event_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_GetResult_Event_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_GetResult_Event_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_GetResult_Event_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_GetResult_Event_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_GetResult_Event_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_GetResult_Event_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_GetResult_Event__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_GetResult_Event__get_type_description,
  &simple_arm_interfaces__action__MoveArm_GetResult_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_GetResult_Event)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_GetResult_Event_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/service_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "service_msgs/msg/service_event_info.h"
// already included above
// #include "builtin_interfaces/msg/time.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{
typedef struct _MoveArm_GetResult_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_GetResult_type_support_ids_t;

static const _MoveArm_GetResult_type_support_ids_t _MoveArm_GetResult_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_GetResult_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_GetResult_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_GetResult_type_support_symbol_names_t _MoveArm_GetResult_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_GetResult)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_GetResult)),
  }
};

typedef struct _MoveArm_GetResult_type_support_data_t
{
  void * data[2];
} _MoveArm_GetResult_type_support_data_t;

static _MoveArm_GetResult_type_support_data_t _MoveArm_GetResult_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_GetResult_service_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_GetResult_service_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_GetResult_service_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_GetResult_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t MoveArm_GetResult_service_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_GetResult_service_typesupport_map),
  rosidl_typesupport_c__get_service_typesupport_handle_function,
  &MoveArm_GetResult_Request_message_type_support_handle,
  &MoveArm_GetResult_Response_message_type_support_handle,
  &MoveArm_GetResult_Event_message_type_support_handle,
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_CREATE_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    simple_arm_interfaces,
    action,
    MoveArm_GetResult
  ),
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_DESTROY_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    simple_arm_interfaces,
    action,
    MoveArm_GetResult
  ),
  &simple_arm_interfaces__action__MoveArm_GetResult__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_GetResult__get_type_description,
  &simple_arm_interfaces__action__MoveArm_GetResult__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_GetResult)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_GetResult_service_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__struct.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace simple_arm_interfaces
{

namespace action
{

namespace rosidl_typesupport_c
{

typedef struct _MoveArm_FeedbackMessage_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _MoveArm_FeedbackMessage_type_support_ids_t;

static const _MoveArm_FeedbackMessage_type_support_ids_t _MoveArm_FeedbackMessage_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _MoveArm_FeedbackMessage_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _MoveArm_FeedbackMessage_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _MoveArm_FeedbackMessage_type_support_symbol_names_t _MoveArm_FeedbackMessage_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, simple_arm_interfaces, action, MoveArm_FeedbackMessage)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, simple_arm_interfaces, action, MoveArm_FeedbackMessage)),
  }
};

typedef struct _MoveArm_FeedbackMessage_type_support_data_t
{
  void * data[2];
} _MoveArm_FeedbackMessage_type_support_data_t;

static _MoveArm_FeedbackMessage_type_support_data_t _MoveArm_FeedbackMessage_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _MoveArm_FeedbackMessage_message_typesupport_map = {
  2,
  "simple_arm_interfaces",
  &_MoveArm_FeedbackMessage_message_typesupport_ids.typesupport_identifier[0],
  &_MoveArm_FeedbackMessage_message_typesupport_symbol_names.symbol_name[0],
  &_MoveArm_FeedbackMessage_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t MoveArm_FeedbackMessage_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_MoveArm_FeedbackMessage_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &simple_arm_interfaces__action__MoveArm_FeedbackMessage__get_type_hash,
  &simple_arm_interfaces__action__MoveArm_FeedbackMessage__get_type_description,
  &simple_arm_interfaces__action__MoveArm_FeedbackMessage__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace action

}  // namespace simple_arm_interfaces

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_FeedbackMessage)() {
  return &::simple_arm_interfaces::action::rosidl_typesupport_c::MoveArm_FeedbackMessage_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

#include "action_msgs/msg/goal_status_array.h"
#include "action_msgs/srv/cancel_goal.h"
#include "simple_arm_interfaces/action/move_arm.h"
// already included above
// #include "simple_arm_interfaces/action/detail/move_arm__type_support.h"

static rosidl_action_type_support_t _simple_arm_interfaces__action__MoveArm__typesupport_c = {
  NULL, NULL, NULL, NULL, NULL,
  &simple_arm_interfaces__action__MoveArm__get_type_hash,
  &simple_arm_interfaces__action__MoveArm__get_type_description,
  &simple_arm_interfaces__action__MoveArm__get_type_description_sources,
};

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_action_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__ACTION_SYMBOL_NAME(
  rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm)()
{
  // Thread-safe by always writing the same values to the static struct
  _simple_arm_interfaces__action__MoveArm__typesupport_c.goal_service_type_support =
    ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(
    rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_SendGoal)();
  _simple_arm_interfaces__action__MoveArm__typesupport_c.result_service_type_support =
    ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(
    rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_GetResult)();
  _simple_arm_interfaces__action__MoveArm__typesupport_c.cancel_service_type_support =
    ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(
    rosidl_typesupport_c, action_msgs, srv, CancelGoal)();
  _simple_arm_interfaces__action__MoveArm__typesupport_c.feedback_message_type_support =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c, simple_arm_interfaces, action, MoveArm_FeedbackMessage)();
  _simple_arm_interfaces__action__MoveArm__typesupport_c.status_message_type_support =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c, action_msgs, msg, GoalStatusArray)();

  return &_simple_arm_interfaces__action__MoveArm__typesupport_c;
}

#ifdef __cplusplus
}
#endif

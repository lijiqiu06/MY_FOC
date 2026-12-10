#ifndef PROJECT_FOC_COMPILE_LIMITS_OVERRIDE_H
#define PROJECT_FOC_COMPILE_LIMITS_OVERRIDE_H

/* Load local core checks, then set this project's runtime speed range. */
#include "../../../FOC_Core/include/LS_Config/foc_compile_limits.h"

#undef COMMAND_MANAGER_PARAM_SPEED_ONLY_MIN_RAD_S
#define COMMAND_MANAGER_PARAM_SPEED_ONLY_MIN_RAD_S (-700.0f)

#undef COMMAND_MANAGER_PARAM_SPEED_ONLY_MAX_RAD_S
#define COMMAND_MANAGER_PARAM_SPEED_ONLY_MAX_RAD_S (700.0f)

#endif /* PROJECT_FOC_COMPILE_LIMITS_OVERRIDE_H */

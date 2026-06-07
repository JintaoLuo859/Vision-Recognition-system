#include "errors.h"
#include <stddef.h>

static const char* s_error_strings[] = {
    [ERROR_NONE]                = "No Error",
    [ERROR_CAMERA_FAIL]         = "Camera Fail",
    [ERROR_RECOGNITION_TIMEOUT] = "Recognition Timeout",
    [ERROR_SERVO_FAULT]         = "Servo Fault",
    [ERROR_COMM_TIMEOUT]        = "Comm Timeout",
    [ERROR_TASK_TIMEOUT]        = "Task Timeout",
};

#define ERROR_STRING_COUNT \
    (sizeof(s_error_strings) / sizeof(s_error_strings[0]))

const char* Error_GetString(uint8_t error_code)
{
    if (error_code < ERROR_STRING_COUNT && s_error_strings[error_code] != NULL)
        return s_error_strings[error_code];
    return "Unknown Error";
}

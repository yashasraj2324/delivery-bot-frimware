#ifndef BUILTIN_INTERFACES_MSG_TIME_H_
#define BUILTIN_INTERFACES_MSG_TIME_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct builtin_interfaces__msg__Time {
    int32_t sec;
    uint32_t nanosec;
} builtin_interfaces__msg__Time;

#ifdef __cplusplus
}
#endif

#endif /* BUILTIN_INTERFACES_MSG_TIME_H_ */

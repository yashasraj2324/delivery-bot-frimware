#ifndef RCL_ERROR_HANDLING_H_
#define RCL_ERROR_HANDLING_H_

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcl_error_string_s {
    char str[256];
} rcl_error_string_t;

static inline void rcl_reset_error(void) {
}

static inline rcl_error_string_t rcl_get_error_string(void) {
    rcl_error_string_t s = {"stub"};
    return s;
}

#ifdef __cplusplus
}
#endif

#endif /* RCL_ERROR_HANDLING_H_ */

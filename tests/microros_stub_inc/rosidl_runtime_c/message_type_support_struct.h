#ifndef ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H_
#define ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H_

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rosidl_message_type_support_t {
    const char *typesupport_identifier;
    const void *data;
    const void *(*func)(const struct rosidl_message_type_support_t *, const char *);
} rosidl_message_type_support_t;

static inline const rosidl_message_type_support_t *rosidl_stub_get_msg_ts(void) {
    static const rosidl_message_type_support_t ts = {"stub", NULL, NULL};
    return &ts;
}

#define ROSIDL_GET_MSG_TYPE_SUPPORT(PkgName, MsgSubfolder, MsgName) \
    rosidl_stub_get_msg_ts()

#ifdef __cplusplus
}
#endif

#endif /* ROSIDL_RUNTIME_C_MESSAGE_TYPE_SUPPORT_STRUCT_H_ */

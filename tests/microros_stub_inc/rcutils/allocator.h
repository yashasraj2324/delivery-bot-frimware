#ifndef RCUTILS_ALLOCATOR_H_
#define RCUTILS_ALLOCATOR_H_

#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcutils_allocator_s {
    void *(*allocate)(size_t size, void *state);
    void (*deallocate)(void *pointer, void *state);
    void *(*reallocate)(void *pointer, size_t size, void *state);
    void *(*zero_allocate)(size_t number_of_elements, size_t size_of_element, void *state);
    void *state;
} rcutils_allocator_t;

static inline void *rcutils_stub_alloc(size_t size, void *state) {
    (void)state;
    return malloc(size);
}

static inline void rcutils_stub_dealloc(void *pointer, void *state) {
    (void)state;
    free(pointer);
}

static inline void *rcutils_stub_realloc(void *pointer, size_t size, void *state) {
    (void)state;
    return realloc(pointer, size);
}

static inline void *rcutils_stub_zero_alloc(size_t n, size_t sz, void *state) {
    (void)state;
    return calloc(n, sz);
}

static inline rcutils_allocator_t rcutils_get_default_allocator(void) {
    rcutils_allocator_t alloc = {
        rcutils_stub_alloc,
        rcutils_stub_dealloc,
        rcutils_stub_realloc,
        rcutils_stub_zero_alloc,
        NULL
    };
    return alloc;
}

#ifdef __cplusplus
}
#endif

#endif /* RCUTILS_ALLOCATOR_H_ */

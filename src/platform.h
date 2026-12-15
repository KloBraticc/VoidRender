#ifndef VR_PLATFORM_H
#define VR_PLATFORM_H

#include <stddef.h>
#include <stdio.h>

#if defined(_WIN32)
#  define VR_WIN32 1
#endif

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#  define VR_SSE2 1
#endif

#if defined(_MSC_VER)
#  define VR_THREAD_LOCAL __declspec(thread)
#else
#  define VR_THREAD_LOCAL _Thread_local
#endif

typedef void (*vr_job_fn)(void* ctx, int index);

typedef struct vr_pool vr_pool;

int vr_cpu_count(void);
vr_pool* vr_pool_create(int threads);
void vr_pool_destroy(vr_pool* p);
int vr_pool_threads(const vr_pool* p);
void vr_pool_run(vr_pool* p, vr_job_fn fn, void* ctx, int count);

double vr_now_seconds(void);
FILE* vr_fopen_utf8(const char* path, const char* mode);
unsigned char* vr_read_file(const char* path, size_t* out_size);

#endif

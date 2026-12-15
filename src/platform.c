#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#  define _POSIX_C_SOURCE 200809L
#endif
#if defined(__APPLE__) && !defined(_DARWIN_C_SOURCE)
#  define _DARWIN_C_SOURCE
#endif

#include "platform.h"
#include <stdlib.h>
#include <string.h>

#if defined(VR_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  include <windows.h>
#else
#  include <pthread.h>
#  include <time.h>
#  include <unistd.h>
#  if defined(__APPLE__)
#    include <sys/sysctl.h>
#  endif
#endif

#define VR_MAX_THREADS 64

#if defined(VR_WIN32)
typedef HANDLE vr_thread_t;
typedef CRITICAL_SECTION vr_mutex_t;
typedef CONDITION_VARIABLE vr_cond_t;
#  define vr_mutex_init(m) InitializeCriticalSection(m)
#  define vr_mutex_free(m) DeleteCriticalSection(m)
#  define vr_mutex_lock(m) EnterCriticalSection(m)
#  define vr_mutex_unlock(m) LeaveCriticalSection(m)
#  define vr_cond_init(c) InitializeConditionVariable(c)
#  define vr_cond_free(c) ((void)0)
#  define vr_cond_wait(c, m) SleepConditionVariableCS(c, m, INFINITE)
#  define vr_cond_broadcast(c) WakeAllConditionVariable(c)
#else
typedef pthread_t vr_thread_t;
typedef pthread_mutex_t vr_mutex_t;
typedef pthread_cond_t vr_cond_t;
#  define vr_mutex_init(m) pthread_mutex_init(m, NULL)
#  define vr_mutex_free(m) pthread_mutex_destroy(m)
#  define vr_mutex_lock(m) pthread_mutex_lock(m)
#  define vr_mutex_unlock(m) pthread_mutex_unlock(m)
#  define vr_cond_init(c) pthread_cond_init(c, NULL)
#  define vr_cond_free(c) pthread_cond_destroy(c)
#  define vr_cond_wait(c, m) pthread_cond_wait(c, m)
#  define vr_cond_broadcast(c) pthread_cond_broadcast(c)
#endif

struct vr_pool {
    int nthreads;
    vr_thread_t threads[VR_MAX_THREADS];
    vr_mutex_t mtx;
    vr_cond_t cv_work;
    vr_cond_t cv_done;
    vr_job_fn fn;
    void* ctx;
    int count;
    int next;
    int finished;
    unsigned generation;
    int quit;
};

int vr_cpu_count(void)
{
#if defined(VR_WIN32)
    SYSTEM_INFO si;
    GetSystemInfo(&si);
    return si.dwNumberOfProcessors > 0 ? (int)si.dwNumberOfProcessors : 1;
#else
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? (int)n : 1;
#endif
}

static void pool_work(vr_pool* p)
{
    for (;;) {
        int i;
        vr_mutex_lock(&p->mtx);
        if (p->next >= p->count) {
            vr_mutex_unlock(&p->mtx);
            return;
        }
        i = p->next++;
        vr_mutex_unlock(&p->mtx);
        p->fn(p->ctx, i);
        vr_mutex_lock(&p->mtx);
        p->finished++;
        if (p->finished >= p->count)
            vr_cond_broadcast(&p->cv_done);
        vr_mutex_unlock(&p->mtx);
    }
}

#if defined(VR_WIN32)
static DWORD WINAPI pool_main(LPVOID arg)
#else
static void* pool_main(void* arg)
#endif
{
    vr_pool* p = (vr_pool*)arg;
    unsigned seen = 0;
    for (;;) {
        vr_mutex_lock(&p->mtx);
        while (!p->quit && p->generation == seen)
            vr_cond_wait(&p->cv_work, &p->mtx);
        if (p->quit) {
            vr_mutex_unlock(&p->mtx);
            break;
        }
        seen = p->generation;
        vr_mutex_unlock(&p->mtx);
        pool_work(p);
    }
#if defined(VR_WIN32)
    return 0;
#else
    return NULL;
#endif
}

vr_pool* vr_pool_create(int threads)
{
    vr_pool* p = (vr_pool*)calloc(1, sizeof(vr_pool));
    int i;
    if (!p)
        return NULL;
    if (threads < 1)
        threads = 1;
    if (threads > VR_MAX_THREADS)
        threads = VR_MAX_THREADS;
    vr_mutex_init(&p->mtx);
    vr_cond_init(&p->cv_work);
    vr_cond_init(&p->cv_done);
    for (i = 0; i < threads - 1; i++) {
#if defined(VR_WIN32)
        p->threads[i] = CreateThread(NULL, 0, pool_main, p, 0, NULL);
        if (!p->threads[i])
            break;
#else
        if (pthread_create(&p->threads[i], NULL, pool_main, p) != 0)
            break;
#endif
    }
    p->nthreads = i;
    return p;
}

int vr_pool_threads(const vr_pool* p)
{
    return p ? p->nthreads + 1 : 1;
}

void vr_pool_destroy(vr_pool* p)
{
    int i;
    if (!p)
        return;
    vr_mutex_lock(&p->mtx);
    p->quit = 1;
    vr_cond_broadcast(&p->cv_work);
    vr_mutex_unlock(&p->mtx);
    for (i = 0; i < p->nthreads; i++) {
#if defined(VR_WIN32)
        WaitForSingleObject(p->threads[i], INFINITE);
        CloseHandle(p->threads[i]);
#else
        pthread_join(p->threads[i], NULL);
#endif
    }
    vr_cond_free(&p->cv_work);
    vr_cond_free(&p->cv_done);
    vr_mutex_free(&p->mtx);
    free(p);
}

void vr_pool_run(vr_pool* p, vr_job_fn fn, void* ctx, int count)
{
    int i;
    if (count <= 0)
        return;
    if (!p || p->nthreads == 0 || count == 1) {
        for (i = 0; i < count; i++)
            fn(ctx, i);
        return;
    }
    vr_mutex_lock(&p->mtx);
    p->fn = fn;
    p->ctx = ctx;
    p->count = count;
    p->next = 0;
    p->finished = 0;
    p->generation++;
    vr_cond_broadcast(&p->cv_work);
    vr_mutex_unlock(&p->mtx);
    pool_work(p);
    vr_mutex_lock(&p->mtx);
    while (p->finished < p->count)
        vr_cond_wait(&p->cv_done, &p->mtx);
    p->count = 0;
    vr_mutex_unlock(&p->mtx);
}

double vr_now_seconds(void)
{
#if defined(VR_WIN32)
    static LARGE_INTEGER freq;
    LARGE_INTEGER c;
    if (!freq.QuadPart)
        QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

FILE* vr_fopen_utf8(const char* path, const char* mode)
{
#if defined(VR_WIN32)
    wchar_t wpath[4096];
    wchar_t wmode[16];
    int n;
    if (!path || !mode)
        return NULL;
    n = MultiByteToWideChar(CP_UTF8, 0, path, -1, wpath, 4096);
    if (n <= 0)
        return NULL;
    n = MultiByteToWideChar(CP_UTF8, 0, mode, -1, wmode, 16);
    if (n <= 0)
        return NULL;
    {
        FILE* f = NULL;
        if (_wfopen_s(&f, wpath, wmode) != 0) return NULL;
        return f;
    }
#else
    if (!path || !mode)
        return NULL;
    return fopen(path, mode);
#endif
}

unsigned char* vr_read_file(const char* path, size_t* out_size)
{
    FILE* f = vr_fopen_utf8(path, "rb");
    unsigned char* buf;
    long len;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    len = ftell(f);
    if (len < 0 || len > 0x7fffffffL) {
        fclose(f);
        return NULL;
    }
    fseek(f, 0, SEEK_SET);
    buf = (unsigned char*)malloc((size_t)len + 1);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    if (len > 0 && fread(buf, 1, (size_t)len, f) != (size_t)len) {
        free(buf);
        fclose(f);
        return NULL;
    }
    buf[len] = 0;
    fclose(f);
    *out_size = (size_t)len;
    return buf;
}

#ifndef VR_GLIBC_COMPAT_H
#define VR_GLIBC_COMPAT_H
#if defined(__linux__) && defined(__x86_64__) && defined(__has_include)
#if __has_include(<gnu/libc-version.h>)
#define VR_PIN_GLIBC 1
#endif
#endif
#ifdef VR_PIN_GLIBC
__asm__(".symver sqrtf,sqrtf@GLIBC_2.2.5");
__asm__(".symver asinf,asinf@GLIBC_2.2.5");
__asm__(".symver acosf,acosf@GLIBC_2.2.5");
__asm__(".symver atan2f,atan2f@GLIBC_2.2.5");
__asm__(".symver fmodf,fmodf@GLIBC_2.2.5");
__asm__(".symver fmod,fmod@GLIBC_2.2.5");
__asm__(".symver exp,exp@GLIBC_2.2.5");
__asm__(".symver log,log@GLIBC_2.2.5");
__asm__(".symver pow,pow@GLIBC_2.2.5");
__asm__(".symver pthread_create,pthread_create@GLIBC_2.2.5");
__asm__(".symver pthread_join,pthread_join@GLIBC_2.2.5");
#endif
#endif

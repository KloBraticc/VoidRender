#ifndef VOIDRENDER_H
#define VOIDRENDER_H

#define VR_TIME_PLACE 0
#define VR_TIME_LOCAL 1
#define VR_TIME_CYCLE 2

#if defined(_WIN32)
#  if defined(VR_BUILD_DLL)
#    define VR_API __declspec(dllexport)
#  else
#    define VR_API __declspec(dllimport)
#  endif
#else
#  define VR_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct vr_scene vr_scene;

VR_API vr_scene* vr_open(const char* path_utf8);
VR_API void vr_close(vr_scene* s);
VR_API void vr_step(vr_scene* s, double dt_seconds);
VR_API int vr_render(vr_scene* s, unsigned int* bgra, int width, int height, int stride_bytes);
VR_API int vr_load_avatar_obj(vr_scene* s, const char* obj_path_utf8, const char* texture_png_path_utf8);
VR_API int vr_load_avatar_mtl(vr_scene* s, const char* obj_path_utf8, const char* mtl_path_utf8);
VR_API int vr_pointer(vr_scene* s, int kind, float x, float y, int width, int height);
VR_API int vr_set_quality(vr_scene* s, int level);
VR_API int vr_set_time_mode(vr_scene* s, int mode, float speed);
VR_API int vr_load_avatar_animation(vr_scene* s, const char* path_utf8);
VR_API int vr_set_time_of_day(vr_scene* s, float hour);
VR_API int vr_set_camera(vr_scene* s, float ex, float ey, float ez, float tx, float ty, float tz, float fov_deg);
VR_API int vr_set_option(vr_scene* s, const char* name, double value);
VR_API const char* vr_last_error(void);

#ifdef __cplusplus
}
#endif

#endif

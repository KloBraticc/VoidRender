#ifndef VR_SCENE_H
#define VR_SCENE_H

#include "vr_internal.h"

enum { TPL_BOX = 0, TPL_WEDGE, TPL_CORNERWEDGE, TPL_SPHERE, TPL_CYLX, TPL_CYLY, TPL_COUNT };

typedef struct vr_tex {
    int w;
    int h;
    uint32_t* px;
} vr_tex;

typedef struct vr_mesh {
    int nv;
    int ntri;
    v3* p;
    v3* n;
    float* uv;
    int* idx;
    int smooth;
    int* tmat;
    char** mats;
    int nmat;
    int* vgrp;
    char** grps;
    int ngrp;
} vr_mesh;

typedef struct vr_rpart {
    int inst;
    unsigned version;
    int tpl;
    int nv;
    v3* wp;
    v3* wn;
    float* col;
    v3* fn;
    v3 center;
    float radius;
    v3 bmin;
    v3 bmax;
    float alpha;
    int material;
    int hidden;
    int dynamic;
    float spec;
    float emissive;
    const vr_mesh* mesh;
    int terrain;
    int blades;
} vr_rpart;

#define VR_PART_MESH(s, rp) ((rp)->mesh ? (rp)->mesh : &(s)->tpl[(rp)->tpl])

typedef struct vr_camera {
    v3 eye;
    v3 fwd;
    v3 right;
    v3 up;
    float fov_deg;
} vr_camera;

typedef struct vr_chunk vr_chunk;

typedef struct vr_charstate {
    v3 pos;
    float yaw;
    float tilt_x;
    float tilt_z;
} vr_charstate;

#define VR_MAX_BONES 16

typedef struct vr_track {
    int n;
    float* t;
    cfr* cf;
    unsigned char* style;
    unsigned char* dir;
} vr_track;

typedef struct vr_rig {
    int nb;
    int r6;
    int parent[VR_MAX_BONES];
    v3 pivot[VR_MAX_BONES];
    float rc[VR_MAX_BONES][9];
    const char* name[VR_MAX_BONES];
    int* vbone;
    vr_track tracks[VR_MAX_BONES];
    float length;
    int animated;
    float unit;
    double clock;
    v3* ap;
    v3* an;
} vr_rig;

typedef struct vr_character {
    int present;
    int has_avatar;
    vr_mesh avatar;
    vr_tex avatar_tex;
    vr_tex* avatar_mats;
    int avatar_nmat;
    float height;
    float feet;
    v3 half;
    v3 grab_local;
    v3 gpos;
    v3 gvel;
    float roll;
    float pitch;
    float roll_v;
    float pitch_v;
    int last_w;
    int last_h;
    vr_charstate cur;
    vr_charstate prev;
    v3 vel;
    float tvx;
    float tvz;
    int dragging;
    int grounded;
    v3 grab_offset;
    v3 drag_target;
    v3 plane_point;
    v3 plane_normal;
    int has_target;
    float ground_y;
    v3 home;
    float home_yaw;
    double accum;
    int picked;
    int hidden;
    int thrown;
    int touched;
    double settle;
    double retry;
    v3 pick_eye;
    v3 pick_fwd;
    vr_rig rig;
} vr_character;

typedef struct lvm lvm;
typedef struct vr_scene vr_scene;

struct vr_scene {
    vr_place place;
    int workspace;
    int lighting;
    int camera_part;
    int cam_override;
    vr_camera cam_fixed;
    vr_mesh tpl[TPL_COUNT];
    vr_rpart* parts;
    int nparts;
    int* order;
    float* order_key;
    v3 map_min;
    v3 map_max;
    vr_camera cam;
    v3 sun_dir;
    v3 sun_col;
    v3 sky_zenith;
    v3 sky_horizon;
    v3 amb_up;
    v3 amb_down;
    float day;
    float night;
    v3 true_sun;
    v3 moon_dir;
    float moon_phase;
    float star_rot;
    int time_mode;
    float time_speed;
    double cycle_hour;
    float cur_hour;
    float lit_hour;
    int time_init;
    v3 fog_color;
    float fog_start;
    float fog_inv_range;
    float fog_k;
    float fog_max;
    float exposure;
    int quality;
    int opt_shadows;
    int opt_ssao;
    int opt_fxaa;
    int opt_pcf;
    int opt_specular;
    int opt_fog;
    int opt_gray_sky;
    int opt_character;
    int opt_character_present;
    float opt_texture;
    float opt_grass;
    float opt_grass_min;
    float opt_grass_max;
    int nterrain;
    float opt_render_distance;
    unsigned opt_version;
    unsigned light_version;
    unsigned light_hard;
    int light_soft;
    vr_pool* pool;
    int nthreads;
    vr_chunk* chunks;
    int nchunks;
    void* raster;
    vr_character ch;
    lvm* vm;
    double time;
    unsigned frame;
};

void vr_mesh_free(vr_mesh* m);
int vr_build_templates(vr_scene* s);
int vr_build_parts(vr_scene* s);
int vr_terrain_build(vr_scene* s);
void vr_parts_free(vr_scene* s);
void vr_update_parts(vr_scene* s);
void vr_compute_lighting(vr_scene* s);
void vr_time_tick(vr_scene* s, double dt);
void vr_update_camera(vr_scene* s);
void vr_rig_build(vr_scene* s, float unit);
void vr_rig_free(vr_rig* r);
int vr_rig_load_animation(vr_scene* s, const char* path);
void vr_rig_step(vr_scene* s, double dt);
int vr_raycast(const vr_scene* s, v3 o, v3 d, float maxt, int mode, float* out_t, v3* out_n, int* out_part);
int vr_render_frame(vr_scene* s, uint32_t* bgra, int w, int h, int stride);
void vr_raster_free(vr_scene* s);
void vr_char_init(vr_scene* s);
void vr_char_step(vr_scene* s, double dt);
int vr_char_pointer(vr_scene* s, int kind, float x, float y, int w, int h);
int pick_character_spot(vr_scene* s);
void vr_char_get_frame(const vr_scene* s, cfr* out);
int vr_char_part_count(const vr_scene* s);
void vr_char_part(const vr_scene* s, int i, cfr* cf, v3* size, v3* color);
int vr_load_obj(const char* path, vr_mesh* m);
int vr_load_png(const char* path, vr_tex* t);
int vr_project(const vr_scene* s, v3 p, int w, int h, float* sx, float* sy, float* depth);
v3 vr_screen_ray(const vr_scene* s, float x, float y, int w, int h);

lvm* lvm_create(vr_scene* s);
void lvm_destroy(lvm* vm);
void lvm_start_scripts(lvm* vm);
void lvm_step(lvm* vm, double dt);
void vr_inst_touch(vr_scene* s, int idx);

#endif

#ifndef VR_INTERNAL_H
#define VR_INTERNAL_H

#include <stddef.h>
#include <stdint.h>
#include "platform.h"
#include "vmath.h"

#define VR_BUILD_DLL_INTERNAL 1

enum {
    VK_OTHER = 0,
    VK_PART,
    VK_MODEL,
    VK_FOLDER,
    VK_SCRIPT,
    VK_LOCALSCRIPT,
    VK_MODULESCRIPT,
    VK_WORKSPACE,
    VK_LIGHTING,
    VK_SKY,
    VK_CAMERA,
    VK_SERVICE,
    VK_MESH
};

enum {
    VS_BLOCK = 0,
    VS_BALL,
    VS_CYLINDER,
    VS_WEDGE,
    VS_CORNERWEDGE
};

typedef struct vr_inst {
    char* cls;
    char* name;
    char* source;
    int kind;
    int shape;
    int parent;
    int first_child;
    int next_sibling;
    int alive;
    int has_color3;
    cfr cf;
    v3 size;
    v3 color;
    float transparency;
    int material;
    int anchored;
    int cancollide;
    int is_mesh;
    unsigned version;
    v3 mscale;
    v3 moffset;
    int mesh_type;
    int disabled;
    int brickcolor;
    float time_val;
    float weight;
    int has_weight;
    int ease_style;
    int ease_dir;
} vr_inst;

typedef struct vr_lighting {
    v3 ambient;
    v3 outdoor_ambient;
    v3 fog_color;
    float clock_time;
    float latitude;
    float exposure;
    float fog_start;
    float fog_end;
    float brightness;
    float sun_size;
    int has_sky;
    int has_atmo;
    float atmo_density;
    float atmo_haze;
    v3 atmo_color;
    v3 atmo_decay;
} vr_lighting;

typedef struct vr_place {
    vr_inst* inst;
    int count;
    int cap;
    vr_lighting lighting;
    unsigned char* smooth_grid;
    size_t smooth_grid_len;
} vr_place;

void vr_set_error(const char* fmt, ...);
void vr_log(const char* fmt, ...);

int vr_place_load(vr_place* pl, const unsigned char* data, size_t size);
void vr_place_free(vr_place* pl);
int vr_place_new_inst(vr_place* pl, const char* cls, const char* name, int parent);
void vr_place_set_parent(vr_place* pl, int idx, int parent);
int vr_place_find_child(const vr_place* pl, int parent, const char* name);
int vr_place_find_child_class(const vr_place* pl, int parent, const char* cls);
int vr_classify(const char* cls, int* is_mesh);
v3 vr_brickcolor(int id);

int vr_lz4_decompress(const unsigned char* src, size_t src_len, unsigned char* dst, size_t dst_len);

char* vr_strdup(const char* s);
char* vr_strndup(const char* s, size_t n);
void* vr_realloc_array(void* p, size_t count, size_t elem);

#endif

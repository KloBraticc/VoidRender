#ifndef VR_LUAU_H
#define VR_LUAU_H

#include "scene.h"

enum { LT_NIL = 0, LT_BOOL, LT_NUM, LT_STR, LT_TABLE, LT_FUNC, LT_UD, LT_THREAD, LT_CELL };
enum { GO_STR = 1, GO_TABLE, GO_CLOSURE, GO_NATIVE, GO_CELL, GO_PROTO, GO_UD, GO_THREAD };

typedef struct GCObj {
    struct GCObj* next;
    unsigned char type;
    unsigned char marked;
} GCObj;

typedef struct Value {
    int t;
    union {
        double n;
        int b;
        GCObj* o;
    } u;
} Value;

typedef struct LStr {
    GCObj h;
    struct LStr* hnext;
    uint32_t hash;
    int len;
    char s[1];
} LStr;

typedef struct LNode {
    Value key;
    Value val;
} LNode;

typedef struct LTable {
    GCObj h;
    Value* arr;
    int asize;
    int acap;
    LNode* node;
    int ncap;
    int ncount;
    struct LTable* meta;
} LTable;

typedef struct LProto {
    GCObj h;
    int* code;
    int* lines;
    int ncode;
    int capcode;
    Value* k;
    int nk;
    int capk;
    struct LProto** p;
    int np;
    int capp;
    int nparams;
    int is_vararg;
    int nslots;
    int maxstack;
    int nup;
    int* up_instack;
    int* up_index;
    LStr* name;
    LStr* chunk;
} LProto;

typedef struct LCell {
    GCObj h;
    Value v;
} LCell;

typedef struct LClosure {
    GCObj h;
    LProto* p;
    int nup;
    LCell* up[1];
} LClosure;

typedef struct LThread LThread;
typedef int (*lnative_fn)(lvm* vm, LThread* th, int base, int nargs);

typedef struct LNative {
    GCObj h;
    lnative_fn fn;
    const char* name;
    Value up;
} LNative;

enum {
    UD_INSTANCE = 1,
    UD_VEC3,
    UD_CFRAME,
    UD_COLOR3,
    UD_ENUMITEM,
    UD_ENUM,
    UD_ENUMS,
    UD_TWEENINFO,
    UD_TWEEN,
    UD_SIGNAL,
    UD_CONNECTION,
    UD_UDIM2,
    UD_RANDOM
};

typedef struct LUd {
    GCObj h;
    int kind;
    int i0;
    int i1;
    LStr* s0;
    void* ptr;
    union {
        v3 v;
        cfr cf;
        double d[8];
    } d;
} LUd;

typedef struct LFrame {
    LClosure* cl;
    const int* pc;
    int func;
    int base;
    int varbase;
    int nvar;
    int nres;
    int protect;
} LFrame;

enum { TH_READY = 0, TH_WAIT, TH_SIGNAL, TH_DEAD, TH_RUNNING, TH_NORMAL };

struct LThread {
    GCObj h;
    Value* stack;
    int top;
    int cap;
    LFrame* frames;
    int nframes;
    int capframes;
    int status;
    int script;
    double wake;
    double wait_start;
    GCObj* wait_on;
    int yield_func;
    int yield_nres;
    int in_list;
    Value pending_fn;
    int is_main;
    int coro;
    int start_nargs;
};

typedef struct LConn {
    GCObj* signal;
    Value fn;
    int script;
    int alive;
    int once;
    int gen;
    LUd* ud;
} LConn;

typedef struct LTween {
    LUd* ud;
    int inst;
    double time;
    int style;
    int dir;
    int repeat;
    int reverses;
    double delay;
    double elapsed;
    int playing;
    int nprops;
    LStr* pname[16];
    Value from[16];
    Value to[16];
    LUd* completed;
    int done_count;
    int paused_once;
} LTween;

typedef struct LScript {
    int inst;
    int alive;
    char* name;
    LTable* env;
} LScript;

struct lvm {
    vr_scene* scene;
    GCObj* objects;
    size_t bytes;
    size_t gc_threshold;
    LStr** strtab;
    int strcap;
    int strcount;
    LTable* builtins;
    LTable* string_lib;
    LThread** threads;
    int nthreads;
    int capthreads;
    LScript* scripts;
    int nscripts;
    LConn* conns;
    int nconns;
    int capconns;
    LTween** tweens;
    int ntweens;
    int captweens;
    LUd** inst_ud;
    int inst_ud_cap;
    LUd* sig_heartbeat;
    LUd* sig_stepped;
    LUd* sig_render;
    LUd* sig_dummy;
    int game;
    double time;
    double dt;
    long long budget;
    char err[512];
    int err_set;
    int cur_script;
    int depth;
    unsigned rng;
    Value tmp_roots[8];
    int ntmp_roots;
    GCObj** gray;
    int ngray;
    int capgray;
    int gray_failed;
    LTable* registry;
    int resume_no_fail;
    unsigned conn_gen;
};

#define LV_NIL() lv_nil()
static inline Value lv_nil(void) { Value v; v.t = LT_NIL; v.u.n = 0; return v; }
static inline Value lv_bool(int b) { Value v; v.t = LT_BOOL; v.u.n = 0; v.u.b = b ? 1 : 0; return v; }
static inline Value lv_num(double n) { Value v; v.t = LT_NUM; v.u.n = n; return v; }
static inline Value lv_obj(int t, void* o) { Value v; v.t = t; v.u.o = (GCObj*)o; return v; }
static inline int lv_truthy(Value v) { return !(v.t == LT_NIL || (v.t == LT_BOOL && !v.u.b)); }

void* lgc_alloc(lvm* vm, size_t size, int type);
void lgc_step(lvm* vm);
LStr* lstr_new(lvm* vm, const char* s, int len);
LStr* lstr_c(lvm* vm, const char* s);
LTable* ltab_new(lvm* vm, int narr, int nhash);
Value ltab_get(const LTable* t, Value k);
Value ltab_gets(const LTable* t, LStr* k);
int ltab_set(lvm* vm, LTable* t, Value k, Value v);
int ltab_len(const LTable* t);
int ltab_next(const LTable* t, Value* k, Value* v);
LUd* lud_new(lvm* vm, int kind);
LNative* lnative_new(lvm* vm, lnative_fn fn, const char* name);

LProto* lcompile(lvm* vm, const char* src, size_t len, const char* chunkname, char* err, size_t errsz);

int lvm_error(lvm* vm, const char* fmt, ...);
int lvm_push(lvm* vm, LThread* th, Value v);
int lvm_ensure(lvm* vm, LThread* th, int n);
LThread* lvm_thread_new(lvm* vm, int script);
int lvm_resume(lvm* vm, LThread* th, int nargs);
int lvm_call_sync(lvm* vm, Value fn, Value* args, int nargs, Value* out, int nout);
int lvm_spawn(lvm* vm, Value fn, Value* args, int nargs, int script);
void lvm_script_fail(lvm* vm, int script, const char* msg);
const char* lv_typename(Value v);
LStr* lv_tostring(lvm* vm, Value v);
int lv_equal(Value a, Value b);
int lv_tonumber(Value v, double* out);

void llib_open(lvm* vm);
Value llib_index(lvm* vm, Value obj, Value key, int* err);
int llib_newindex(lvm* vm, Value obj, Value key, Value val);
int llib_arith(lvm* vm, int op, Value a, Value b, Value* out);
int llib_ud_eq(Value a, Value b);
LStr* llib_ud_tostring(lvm* vm, LUd* u);
void llib_mark(lvm* vm);
void llib_ud_traverse(lvm* vm, LUd* u);
void llib_ud_free(lvm* vm, LUd* u);
void llib_step(lvm* vm, double dt);
LUd* llib_instance(lvm* vm, int idx);

void lgc_mark_value(lvm* vm, Value v);
void lgc_free_all(lvm* vm);
void lgc_full(lvm* vm);
LNative* lvm_make_pcall(lvm* vm);
void lgc_mark_obj(lvm* vm, GCObj* o);

#endif

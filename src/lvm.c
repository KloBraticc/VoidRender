#include "luau.h"
#include "lopcodes.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>

#define MAX_FRAMES 200
#define MAX_STACK 1000000
#define RES_OK 0
#define RES_YIELD 1
#define RES_ERR -1

static size_t obj_size(GCObj* o)
{
    switch (o->type) {
    case GO_TABLE: return sizeof(LTable);
    case GO_CLOSURE: return sizeof(LClosure);
    case GO_NATIVE: return sizeof(LNative);
    case GO_CELL: return sizeof(LCell);
    case GO_PROTO: return sizeof(LProto);
    case GO_UD: return sizeof(LUd);
    case GO_THREAD: return sizeof(LThread);
    default: return 32;
    }
}

void* lgc_alloc(lvm* vm, size_t size, int type)
{
    GCObj* o = (GCObj*)calloc(1, size);
    if (!o) return NULL;
    o->type = (unsigned char)type;
    o->next = vm->objects;
    vm->objects = o;
    vm->bytes += size;
    return o;
}

static uint32_t hash_bytes(const char* s, int len)
{
    uint32_t h = 2166136261u;
    int i;
    for (i = 0; i < len; i++) {
        h ^= (unsigned char)s[i];
        h *= 16777619u;
    }
    return h;
}

static void strtab_grow(lvm* vm)
{
    int nc = vm->strcap ? vm->strcap * 2 : 1024, i;
    LStr** nt = (LStr**)calloc((size_t)nc, sizeof(LStr*));
    if (!nt) return;
    for (i = 0; i < vm->strcap; i++) {
        LStr* s = vm->strtab[i];
        while (s) {
            LStr* n = s->hnext;
            int b = (int)(s->hash & (uint32_t)(nc - 1));
            s->hnext = nt[b];
            nt[b] = s;
            s = n;
        }
    }
    free(vm->strtab);
    vm->strtab = nt;
    vm->strcap = nc;
}

LStr* lstr_new(lvm* vm, const char* s, int len)
{
    uint32_t h;
    LStr* str;
    int b;
    if (len < 0) len = 0;
    if (vm->strcount >= vm->strcap) strtab_grow(vm);
    if (!vm->strtab) return NULL;
    h = hash_bytes(s, len);
    b = (int)(h & (uint32_t)(vm->strcap - 1));
    for (str = vm->strtab[b]; str; str = str->hnext)
        if (str->hash == h && str->len == len && !memcmp(str->s, s, (size_t)len)) {
            return str;
        }
    str = (LStr*)calloc(1, sizeof(LStr) + (size_t)len);
    if (!str) return NULL;
    str->h.type = GO_STR;
    str->hash = h;
    str->len = len;
    if (len) memcpy(str->s, s, (size_t)len);
    str->s[len] = 0;
    str->hnext = vm->strtab[b];
    vm->strtab[b] = str;
    vm->strcount++;
    vm->bytes += sizeof(LStr) + (size_t)len;
    return str;
}

LStr* lstr_c(lvm* vm, const char* s)
{
    return lstr_new(vm, s, (int)strlen(s));
}

LTable* ltab_new(lvm* vm, int narr, int nhash)
{
    LTable* t = (LTable*)lgc_alloc(vm, sizeof(LTable), GO_TABLE);
    (void)narr;
    (void)nhash;
    return t;
}

static uint32_t key_hash(Value k)
{
    switch (k.t) {
    case LT_NUM:
    {
        uint64_t b;
        double d = k.u.n;
        if (d == 0) d = 0;
        memcpy(&b, &d, 8);
        b ^= b >> 33;
        b *= 0xff51afd7ed558ccdULL;
        b ^= b >> 33;
        return (uint32_t)b;
    }
    case LT_STR: return ((LStr*)k.u.o)->hash;
    case LT_BOOL: return (uint32_t)k.u.b * 0x9e3779b9u + 7u;
    default:
    {
        uintptr_t p = (uintptr_t)k.u.o;
        p ^= p >> 17;
        p *= 0x9e3779b97f4a7c15ULL;
        return (uint32_t)(p >> 16);
    }
    }
}

static int key_eq(Value a, Value b)
{
    if (a.t != b.t) return 0;
    switch (a.t) {
    case LT_NIL: return 1;
    case LT_NUM: return a.u.n == b.u.n;
    case LT_BOOL: return a.u.b == b.u.b;
    default: return a.u.o == b.u.o;
    }
}

static int node_find(const LTable* t, Value k)
{
    uint32_t h;
    int i, n;
    if (!t->ncap) return -1;
    h = key_hash(k) & (uint32_t)(t->ncap - 1);
    for (n = 0; n < t->ncap; n++) {
        i = (int)((h + (uint32_t)n) & (uint32_t)(t->ncap - 1));
        if (t->node[i].key.t == LT_NIL) return -1;
        if (key_eq(t->node[i].key, k)) return i;
    }
    return -1;
}

static int arr_index(Value k)
{
    if (k.t == LT_NUM) {
        double d = k.u.n;
        if (d >= 1 && d <= 2147483647.0 && d == floor(d)) return (int)d;
    }
    return 0;
}

Value ltab_get(const LTable* t, Value k)
{
    int ai = arr_index(k), i;
    if (ai && ai <= t->asize) return t->arr[ai - 1];
    i = node_find(t, k);
    return i >= 0 ? t->node[i].val : lv_nil();
}

Value ltab_gets(const LTable* t, LStr* k)
{
    return ltab_get(t, lv_obj(LT_STR, k));
}

static int node_rehash(lvm* vm, LTable* t, int ncap)
{
    LNode* old = t->node;
    int oc = t->ncap, i;
    LNode* nn = (LNode*)calloc((size_t)ncap, sizeof(LNode));
    if (!nn) return 0;
    vm->bytes += sizeof(LNode) * (size_t)ncap;
    t->node = nn;
    t->ncap = ncap;
    t->ncount = 0;
    for (i = 0; i < oc; i++) {
        if (old[i].key.t != LT_NIL && old[i].val.t != LT_NIL) {
            uint32_t h = key_hash(old[i].key) & (uint32_t)(ncap - 1);
            while (nn[h].key.t != LT_NIL) h = (h + 1) & (uint32_t)(ncap - 1);
            nn[h] = old[i];
            t->ncount++;
        }
    }
    if (old) vm->bytes -= sizeof(LNode) * (size_t)oc;
    free(old);
    return 1;
}

static int arr_push(lvm* vm, LTable* t, Value v)
{
    if (t->asize >= t->acap) {
        int nc = t->acap ? t->acap * 2 : 4;
        Value* na = (Value*)realloc(t->arr, sizeof(Value) * (size_t)nc);
        if (!na) return 0;
        vm->bytes += sizeof(Value) * (size_t)(nc - t->acap);
        t->arr = na;
        t->acap = nc;
    }
    t->arr[t->asize++] = v;
    return 1;
}

int ltab_set(lvm* vm, LTable* t, Value k, Value v)
{
    int ai, i;
    if (k.t == LT_NIL) return 0;
    if (k.t == LT_NUM && k.u.n != k.u.n) return 0;
    if (k.t == LT_NUM && k.u.n == 0) k.u.n = 0;
    ai = arr_index(k);
    if (ai && ai <= t->asize) {
        t->arr[ai - 1] = v;
        if (v.t == LT_NIL && ai == t->asize) {
            while (t->asize > 0 && t->arr[t->asize - 1].t == LT_NIL) t->asize--;
        }
        return 1;
    }
    if (ai && ai == t->asize + 1 && v.t != LT_NIL) {
        int j;
        if (!arr_push(vm, t, v)) return 0;
        j = node_find(t, k);
        if (j >= 0) t->node[j].val = lv_nil();
        for (;;) {
            Value nk = lv_num((double)(t->asize + 1));
            j = node_find(t, nk);
            if (j < 0 || t->node[j].val.t == LT_NIL) break;
            if (!arr_push(vm, t, t->node[j].val)) break;
            t->node[j].val = lv_nil();
        }
        return 1;
    }
    i = node_find(t, k);
    if (i >= 0) {
        t->node[i].val = v;
        return 1;
    }
    if (v.t == LT_NIL) return 1;
    if ((t->ncount + 1) * 4 > t->ncap * 3) {
        int used = 0, j, nc;
        for (j = 0; j < t->ncap; j++)
            if (t->node[j].key.t != LT_NIL && t->node[j].val.t != LT_NIL) used++;
        nc = 4;
        while (nc * 3 < (used + 1) * 4 * 1 + 4) nc *= 2;
        if (nc < t->ncap && used * 2 > t->ncap) nc = t->ncap;
        if (!node_rehash(vm, t, nc)) return 0;
    }
    {
        uint32_t h = key_hash(k) & (uint32_t)(t->ncap - 1);
        while (t->node[h].key.t != LT_NIL) h = (h + 1) & (uint32_t)(t->ncap - 1);
        t->node[h].key = k;
        t->node[h].val = v;
        t->ncount++;
    }
    return 1;
}

int ltab_len(const LTable* t)
{
    int n = t->asize;
    if (n == 0 && t->ncap) {
        while (ltab_get(t, lv_num((double)(n + 1))).t != LT_NIL) n++;
    }
    return n;
}

int ltab_next(const LTable* t, Value* k, Value* v)
{
    int i = 0;
    if (k->t != LT_NIL) {
        int ai = arr_index(*k);
        if (ai && ai <= t->asize) {
            i = ai;
        } else {
            int j = node_find(t, *k);
            if (j < 0) return -1;
            i = t->asize + j + 1;
        }
    }
    for (; i < t->asize; i++) {
        if (t->arr[i].t != LT_NIL) {
            *k = lv_num((double)(i + 1));
            *v = t->arr[i];
            return 1;
        }
    }
    for (i -= t->asize; i < t->ncap; i++) {
        if (t->node[i].key.t != LT_NIL && t->node[i].val.t != LT_NIL) {
            *k = t->node[i].key;
            *v = t->node[i].val;
            return 1;
        }
    }
    return 0;
}

LUd* lud_new(lvm* vm, int kind)
{
    LUd* u = (LUd*)lgc_alloc(vm, sizeof(LUd), GO_UD);
    if (u) u->kind = kind;
    return u;
}

LNative* lnative_new(lvm* vm, lnative_fn fn, const char* name)
{
    LNative* n = (LNative*)lgc_alloc(vm, sizeof(LNative), GO_NATIVE);
    if (!n) return NULL;
    n->fn = fn;
    n->name = name;
    return n;
}

void lgc_mark_obj(lvm* vm, GCObj* o)
{
    if (!o || o->marked) return;
    if (o->type == GO_STR) {
        o->marked = 1;
        return;
    }
    if (vm->ngray >= vm->capgray) {
        int nc = vm->capgray ? vm->capgray * 2 : 1024;
        GCObj** na = (GCObj**)realloc(vm->gray, sizeof(GCObj*) * (size_t)nc);
        if (!na) {
            vm->gray_failed = 1;
            return;
        }
        vm->gray = na;
        vm->capgray = nc;
    }
    o->marked = 1;
    vm->gray[vm->ngray++] = o;
}

void lgc_mark_value(lvm* vm, Value v)
{
    if (v.t >= LT_STR) lgc_mark_obj(vm, v.u.o);
}

static void traverse(lvm* vm, GCObj* o)
{
    int i;
    switch (o->type) {
    case GO_TABLE:
    {
        LTable* t = (LTable*)o;
        for (i = 0; i < t->asize; i++) lgc_mark_value(vm, t->arr[i]);
        for (i = 0; i < t->ncap; i++) {
            if (t->node[i].val.t != LT_NIL) {
                lgc_mark_value(vm, t->node[i].key);
                lgc_mark_value(vm, t->node[i].val);
            }
        }
        if (t->meta) lgc_mark_obj(vm, &t->meta->h);
        break;
    }
    case GO_CLOSURE:
    {
        LClosure* c = (LClosure*)o;
        lgc_mark_obj(vm, &c->p->h);
        for (i = 0; i < c->nup; i++)
            if (c->up[i]) lgc_mark_obj(vm, &c->up[i]->h);
        break;
    }
    case GO_NATIVE:
        lgc_mark_value(vm, ((LNative*)o)->up);
        break;
    case GO_CELL:
        lgc_mark_value(vm, ((LCell*)o)->v);
        break;
    case GO_PROTO:
    {
        LProto* p = (LProto*)o;
        for (i = 0; i < p->nk; i++) lgc_mark_value(vm, p->k[i]);
        for (i = 0; i < p->np; i++) lgc_mark_obj(vm, &p->p[i]->h);
        if (p->name) lgc_mark_obj(vm, &p->name->h);
        if (p->chunk) lgc_mark_obj(vm, &p->chunk->h);
        break;
    }
    case GO_UD:
    {
        LUd* u = (LUd*)o;
        if (u->s0) lgc_mark_obj(vm, &u->s0->h);
        llib_ud_traverse(vm, u);
        break;
    }
    case GO_THREAD:
    {
        LThread* th = (LThread*)o;
        for (i = 0; i < th->top && i < th->cap; i++) lgc_mark_value(vm, th->stack[i]);
        for (i = 0; i < th->nframes; i++) lgc_mark_obj(vm, &th->frames[i].cl->h);
        lgc_mark_value(vm, th->pending_fn);
        if (th->wait_on) lgc_mark_obj(vm, th->wait_on);
        break;
    }
    default:
        break;
    }
}

static void free_obj(lvm* vm, GCObj* o)
{
    switch (o->type) {
    case GO_TABLE:
    {
        LTable* t = (LTable*)o;
        vm->bytes -= sizeof(Value) * (size_t)t->acap + sizeof(LNode) * (size_t)t->ncap;
        free(t->arr);
        free(t->node);
        break;
    }
    case GO_PROTO:
    {
        LProto* p = (LProto*)o;
        free(p->code);
        free(p->lines);
        free(p->k);
        free(p->p);
        free(p->up_instack);
        free(p->up_index);
        break;
    }
    case GO_UD:
        llib_ud_free(vm, (LUd*)o);
        break;
    case GO_THREAD:
    {
        LThread* th = (LThread*)o;
        vm->bytes -= sizeof(Value) * (size_t)th->cap;
        free(th->stack);
        free(th->frames);
        break;
    }
    default:
        break;
    }
    vm->bytes -= obj_size(o);
    free(o);
}

static void mark_roots(lvm* vm)
{
    int i;
    if (vm->builtins) lgc_mark_obj(vm, &vm->builtins->h);
    if (vm->string_lib) lgc_mark_obj(vm, &vm->string_lib->h);
    for (i = 0; i < vm->nscripts; i++)
        if (vm->scripts[i].env) lgc_mark_obj(vm, &vm->scripts[i].env->h);
    for (i = 0; i < vm->nthreads; i++) lgc_mark_obj(vm, &vm->threads[i]->h);
    for (i = 0; i < vm->nconns; i++) {
        if (!vm->conns[i].alive) continue;
        lgc_mark_value(vm, vm->conns[i].fn);
        if (vm->conns[i].signal) lgc_mark_obj(vm, vm->conns[i].signal);
        if (vm->conns[i].ud) lgc_mark_obj(vm, &vm->conns[i].ud->h);
    }
    for (i = 0; i < vm->ntweens; i++)
        if (vm->tweens[i]->ud) lgc_mark_obj(vm, &vm->tweens[i]->ud->h);
    if (vm->registry) lgc_mark_obj(vm, &vm->registry->h);
    for (i = 0; i < vm->inst_ud_cap; i++)
        if (vm->inst_ud[i]) lgc_mark_obj(vm, &vm->inst_ud[i]->h);
    if (vm->sig_heartbeat) lgc_mark_obj(vm, &vm->sig_heartbeat->h);
    if (vm->sig_stepped) lgc_mark_obj(vm, &vm->sig_stepped->h);
    if (vm->sig_render) lgc_mark_obj(vm, &vm->sig_render->h);
    if (vm->sig_dummy) lgc_mark_obj(vm, &vm->sig_dummy->h);
    for (i = 0; i < vm->ntmp_roots; i++) lgc_mark_value(vm, vm->tmp_roots[i]);
    llib_mark(vm);
}

void lgc_full(lvm* vm)
{
    GCObj** pp;
    GCObj* o;
    int i;
    vm->ngray = 0;
    vm->gray_failed = 0;
    mark_roots(vm);
    while (vm->ngray > 0) traverse(vm, vm->gray[--vm->ngray]);
    if (vm->gray_failed) {
        for (o = vm->objects; o; o = o->next) o->marked = 0;
        for (i = 0; i < vm->strcap; i++) {
            LStr* s;
            for (s = vm->strtab[i]; s; s = s->hnext) s->h.marked = 0;
        }
        vm->gc_threshold = vm->bytes * 2 + 4 * 1024 * 1024;
        return;
    }
    pp = &vm->objects;
    while (*pp) {
        GCObj* o = *pp;
        if (!o->marked) {
            *pp = o->next;
            free_obj(vm, o);
        } else {
            o->marked = 0;
            pp = &o->next;
        }
    }
    for (i = 0; i < vm->strcap; i++) {
        LStr** sp = &vm->strtab[i];
        while (*sp) {
            LStr* s = *sp;
            if (!s->h.marked) {
                *sp = s->hnext;
                vm->bytes -= sizeof(LStr) + (size_t)s->len;
                vm->strcount--;
                free(s);
            } else {
                s->h.marked = 0;
                sp = &s->hnext;
            }
        }
    }
    vm->gc_threshold = vm->bytes * 2 + 4 * 1024 * 1024;
}

void lgc_step(lvm* vm)
{
    if (vm->bytes > vm->gc_threshold) lgc_full(vm);
}

void lgc_free_all(lvm* vm)
{
    int i;
    while (vm->objects) {
        GCObj* o = vm->objects;
        vm->objects = o->next;
        free_obj(vm, o);
    }
    for (i = 0; i < vm->strcap; i++) {
        LStr* s = vm->strtab[i];
        while (s) {
            LStr* n = s->hnext;
            free(s);
            s = n;
        }
    }
    free(vm->strtab);
    vm->strtab = NULL;
    vm->strcap = 0;
    free(vm->gray);
    vm->gray = NULL;
    vm->ngray = vm->capgray = 0;
}

int lvm_error(lvm* vm, const char* fmt, ...)
{
    va_list ap;
    if (vm->err_set) return -2;
    va_start(ap, fmt);
    vsnprintf(vm->err, sizeof(vm->err), fmt, ap);
    va_end(ap);
    vm->err_set = 1;
    return -2;
}

int lvm_ensure(lvm* vm, LThread* th, int n)
{
    if (th->top + n > th->cap) {
        int nc = th->cap ? th->cap : 64, i;
        Value* ns;
        while (nc < th->top + n) nc *= 2;
        if (nc > MAX_STACK) {
            lvm_error(vm, "stack overflow");
            return 0;
        }
        ns = (Value*)realloc(th->stack, sizeof(Value) * (size_t)nc);
        if (!ns) {
            lvm_error(vm, "out of memory");
            return 0;
        }
        for (i = th->cap; i < nc; i++) ns[i] = lv_nil();
        vm->bytes += sizeof(Value) * (size_t)(nc - th->cap);
        th->stack = ns;
        th->cap = nc;
    }
    return 1;
}

int lvm_push(lvm* vm, LThread* th, Value v)
{
    if (!lvm_ensure(vm, th, 1)) return 0;
    th->stack[th->top++] = v;
    return 1;
}

LThread* lvm_thread_new(lvm* vm, int script)
{
    LThread* th = (LThread*)lgc_alloc(vm, sizeof(LThread), GO_THREAD);
    if (!th) return NULL;
    th->script = script;
    th->yield_func = -1;
    th->status = TH_READY;
    if (vm->nthreads >= vm->capthreads) {
        int nc = vm->capthreads ? vm->capthreads * 2 : 32;
        LThread** nt = (LThread**)realloc(vm->threads, sizeof(LThread*) * (size_t)nc);
        if (!nt) return NULL;
        vm->threads = nt;
        vm->capthreads = nc;
    }
    vm->threads[vm->nthreads++] = th;
    th->in_list = 1;
    return th;
}

const char* lv_typename(Value v)
{
    switch (v.t) {
    case LT_NIL: return "nil";
    case LT_BOOL: return "boolean";
    case LT_NUM: return "number";
    case LT_STR: return "string";
    case LT_TABLE: return "table";
    case LT_FUNC: return "function";
    case LT_THREAD: return "thread";
    case LT_UD:
        switch (((LUd*)v.u.o)->kind) {
        case UD_INSTANCE: return "Instance";
        case UD_VEC3: return "Vector3";
        case UD_CFRAME: return "CFrame";
        case UD_COLOR3: return "Color3";
        case UD_ENUMITEM: return "EnumItem";
        case UD_ENUM: return "Enum";
        case UD_ENUMS: return "Enums";
        case UD_TWEENINFO: return "TweenInfo";
        case UD_TWEEN: return "Instance";
        case UD_SIGNAL: return "RBXScriptSignal";
        case UD_CONNECTION: return "RBXScriptConnection";
        case UD_UDIM2: return "UDim2";
        case UD_RANDOM: return "Random";
        default: return "userdata";
        }
    default: return "unknown";
    }
}

static void fmt_num(char* buf, size_t n, double d)
{
    if (d != d) snprintf(buf, n, "nan");
    else if (d == HUGE_VAL) snprintf(buf, n, "inf");
    else if (d == -HUGE_VAL) snprintf(buf, n, "-inf");
    else if (d == floor(d) && fabs(d) < 1e15) snprintf(buf, n, "%.0f", d);
    else snprintf(buf, n, "%.14g", d);
}

LStr* lv_tostring(lvm* vm, Value v)
{
    char buf[128];
    switch (v.t) {
    case LT_NIL: return lstr_c(vm, "nil");
    case LT_BOOL: return lstr_c(vm, v.u.b ? "true" : "false");
    case LT_NUM: fmt_num(buf, sizeof(buf), v.u.n); return lstr_c(vm, buf);
    case LT_STR: return (LStr*)v.u.o;
    case LT_UD: return llib_ud_tostring(vm, (LUd*)v.u.o);
    default:
        snprintf(buf, sizeof(buf), "%s: 0x%08x", lv_typename(v), (unsigned)(((uintptr_t)v.u.o) & 0xffffffffu));
        return lstr_c(vm, buf);
    }
}

int lv_equal(Value a, Value b)
{
    if (a.t != b.t) return 0;
    switch (a.t) {
    case LT_NIL: return 1;
    case LT_BOOL: return a.u.b == b.u.b;
    case LT_NUM: return a.u.n == b.u.n;
    case LT_UD: return a.u.o == b.u.o || llib_ud_eq(a, b);
    default: return a.u.o == b.u.o;
    }
}

int lv_tonumber(Value v, double* out)
{
    if (v.t == LT_NUM) {
        *out = v.u.n;
        return 1;
    }
    if (v.t == LT_STR) {
        LStr* s = (LStr*)v.u.o;
        char* end;
        double d;
        if (s->len == 0) return 0;
        if (s->len > 2 && s->s[0] == '0' && (s->s[1] == 'x' || s->s[1] == 'X')) d = (double)strtoll(s->s, &end, 16);
        else d = strtod(s->s, &end);
        while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r') end++;
        if (*end || end == s->s) return 0;
        *out = d;
        return 1;
    }
    return 0;
}

static Value get_meta(lvm* vm, Value o, const char* ev)
{
    if (o.t == LT_TABLE && ((LTable*)o.u.o)->meta) {
        LStr* k = lstr_c(vm, ev);
        if (k) return ltab_gets(((LTable*)o.u.o)->meta, k);
    }
    return lv_nil();
}

static Value vm_index(lvm* vm, Value obj, Value key, int* err)
{
    int guard;
    for (guard = 0; guard < 100; guard++) {
        if (obj.t == LT_TABLE) {
            LTable* t = (LTable*)obj.u.o;
            Value v = ltab_get(t, key), h;
            if (v.t != LT_NIL || !t->meta) return v;
            h = get_meta(vm, obj, "__index");
            if (h.t == LT_NIL) return v;
            if (h.t == LT_FUNC) {
                Value args[2], out;
                args[0] = obj;
                args[1] = key;
                if (!lvm_call_sync(vm, h, args, 2, &out, 1)) {
                    *err = 1;
                    return lv_nil();
                }
                return out;
            }
            obj = h;
            continue;
        }
        if (obj.t == LT_STR) {
            return vm->string_lib ? ltab_get(vm->string_lib, key) : lv_nil();
        }
        if (obj.t == LT_UD) return llib_index(vm, obj, key, err);
        if (key.t == LT_STR)
            lvm_error(vm, "attempt to index %s with '%s'", lv_typename(obj), ((LStr*)key.u.o)->s);
        else
            lvm_error(vm, "attempt to index %s with %s", lv_typename(obj), lv_typename(key));
        *err = 1;
        return lv_nil();
    }
    lvm_error(vm, "__index chain is too long");
    *err = 1;
    return lv_nil();
}

static int vm_newindex(lvm* vm, Value obj, Value key, Value val)
{
    int guard;
    for (guard = 0; guard < 100; guard++) {
        if (obj.t == LT_TABLE) {
            LTable* t = (LTable*)obj.u.o;
            Value h;
            if (t->meta && ltab_get(t, key).t == LT_NIL && (h = get_meta(vm, obj, "__newindex")).t != LT_NIL) {
                if (h.t == LT_FUNC) {
                    Value args[3], out;
                    args[0] = obj;
                    args[1] = key;
                    args[2] = val;
                    return lvm_call_sync(vm, h, args, 3, &out, 0);
                }
                obj = h;
                continue;
            }
            if (key.t == LT_NIL) {
                lvm_error(vm, "table index is nil");
                return 0;
            }
            if (key.t == LT_NUM && key.u.n != key.u.n) {
                lvm_error(vm, "table index is NaN");
                return 0;
            }
            if (!ltab_set(vm, t, key, val)) {
                lvm_error(vm, "out of memory");
                return 0;
            }
            return 1;
        }
        if (obj.t == LT_UD) return llib_newindex(vm, obj, key, val);
        if (key.t == LT_STR)
            lvm_error(vm, "attempt to index %s with '%s'", lv_typename(obj), ((LStr*)key.u.o)->s);
        else
            lvm_error(vm, "attempt to index %s", lv_typename(obj));
        return 0;
    }
    lvm_error(vm, "__newindex chain is too long");
    return 0;
}

static int meta_bin(lvm* vm, const char* ev, Value a, Value b, Value* out)
{
    Value h = get_meta(vm, a, ev), args[2];
    if (h.t == LT_NIL) h = get_meta(vm, b, ev);
    if (h.t == LT_NIL) return -1;
    args[0] = a;
    args[1] = b;
    return lvm_call_sync(vm, h, args, 2, out, 1) ? 1 : 0;
}

static int arith(lvm* vm, int op, Value a, Value b, Value* out)
{
    double x, y;
    static const char* evs[] = { "__add", "__sub", "__mul", "__div", "__idiv", "__mod", "__pow" };
    if (lv_tonumber(a, &x) && lv_tonumber(b, &y) && a.t != LT_UD && b.t != LT_UD) {
        double r = 0;
        switch (op) {
        case OP_ADD: r = x + y; break;
        case OP_SUB: r = x - y; break;
        case OP_MUL: r = x * y; break;
        case OP_DIV: r = x / y; break;
        case OP_IDIV: r = floor(x / y); break;
        case OP_MOD: r = (y == 0) ? NAN : x - floor(x / y) * y; break;
        case OP_POW: r = pow(x, y); break;
        default: break;
        }
        *out = lv_num(r);
        return 1;
    }
    if (a.t == LT_UD || b.t == LT_UD) return llib_arith(vm, op, a, b, out);
    if (a.t == LT_TABLE || b.t == LT_TABLE) {
        int r = meta_bin(vm, evs[op - OP_ADD], a, b, out);
        if (r >= 0) return r;
    }
    lvm_error(vm, "attempt to perform arithmetic on %s", lv_typename((a.t == LT_NUM || (a.t == LT_STR && lv_tonumber(a, &x))) ? b : a));
    return 0;
}

static int compare(lvm* vm, int op, Value a, Value b, int* res)
{
    if (a.t == LT_NUM && b.t == LT_NUM) {
        double x = a.u.n, y = b.u.n;
        *res = op == OP_LT ? x < y : op == OP_LE ? x <= y : op == OP_GT ? x > y : x >= y;
        return 1;
    }
    if (a.t == LT_STR && b.t == LT_STR) {
        LStr* s = (LStr*)a.u.o;
        LStr* t = (LStr*)b.u.o;
        int c = memcmp(s->s, t->s, (size_t)(s->len < t->len ? s->len : t->len));
        if (c == 0) c = s->len < t->len ? -1 : (s->len > t->len ? 1 : 0);
        *res = op == OP_LT ? c < 0 : op == OP_LE ? c <= 0 : op == OP_GT ? c > 0 : c >= 0;
        return 1;
    }
    if (a.t == LT_TABLE || b.t == LT_TABLE) {
        Value out;
        int r;
        if (op == OP_LT) r = meta_bin(vm, "__lt", a, b, &out);
        else if (op == OP_LE) r = meta_bin(vm, "__le", a, b, &out);
        else if (op == OP_GT) r = meta_bin(vm, "__lt", b, a, &out);
        else r = meta_bin(vm, "__le", b, a, &out);
        if (r == 1) {
            *res = lv_truthy(out);
            return 1;
        }
        if (r == 0) return 0;
    }
    lvm_error(vm, "attempt to compare %s and %s", lv_typename(a), lv_typename(b));
    return 0;
}

static int concat(lvm* vm, Value a, Value b, Value* out)
{
    char na[64], nb[64];
    const char *pa, *pb;
    int la, lb;
    char* buf;
    LStr* s;
    if (a.t == LT_STR) { pa = ((LStr*)a.u.o)->s; la = ((LStr*)a.u.o)->len; }
    else if (a.t == LT_NUM) { fmt_num(na, sizeof(na), a.u.n); pa = na; la = (int)strlen(na); }
    else pa = NULL, la = 0;
    if (b.t == LT_STR) { pb = ((LStr*)b.u.o)->s; lb = ((LStr*)b.u.o)->len; }
    else if (b.t == LT_NUM) { fmt_num(nb, sizeof(nb), b.u.n); pb = nb; lb = (int)strlen(nb); }
    else pb = NULL, lb = 0;
    if (!pa || !pb) {
        int r = meta_bin(vm, "__concat", a, b, out);
        if (r >= 0) return r;
        lvm_error(vm, "attempt to concatenate %s with %s", lv_typename(a), lv_typename(b));
        return 0;
    }
    if ((long long)la + lb > 64 * 1024 * 1024) {
        lvm_error(vm, "string is too large");
        return 0;
    }
    buf = (char*)malloc((size_t)la + (size_t)lb + 1);
    if (!buf) {
        lvm_error(vm, "out of memory");
        return 0;
    }
    memcpy(buf, pa, (size_t)la);
    memcpy(buf + la, pb, (size_t)lb);
    s = lstr_new(vm, buf, la + lb);
    free(buf);
    if (!s) {
        lvm_error(vm, "out of memory");
        return 0;
    }
    *out = lv_obj(LT_STR, s);
    return 1;
}

static LCell* new_cell(lvm* vm, Value v)
{
    LCell* c = (LCell*)lgc_alloc(vm, sizeof(LCell), GO_CELL);
    if (c) c->v = v;
    return c;
}

static int native_pcall(lvm* vm, LThread* th, int base, int nargs)
{
    (void)th; (void)base; (void)nargs;
    return lvm_error(vm, "pcall misuse");
}

static LNative* g_pcall_marker_fn;

static int is_pcall(Value f)
{
    return f.t == LT_FUNC && f.u.o->type == GO_NATIVE && ((LNative*)f.u.o)->fn == native_pcall;
}

LNative* lvm_make_pcall(lvm* vm)
{
    g_pcall_marker_fn = lnative_new(vm, native_pcall, "pcall");
    return g_pcall_marker_fn;
}

static int push_frame(lvm* vm, LThread* th, int fpos, int nargs, int nres, int protect)
{
    LClosure* cl = (LClosure*)th->stack[fpos].u.o;
    LProto* p = cl->p;
    LFrame* f;
    int base, i, nvar = 0, varbase = 0;
    if (th->nframes >= MAX_FRAMES) {
        lvm_error(vm, "stack overflow");
        return 0;
    }
    th->top = fpos + 1 + nargs;
    if (!lvm_ensure(vm, th, p->nparams + p->nslots + p->maxstack + 16)) return 0;
    if (p->is_vararg) {
        nvar = nargs > p->nparams ? nargs - p->nparams : 0;
        varbase = fpos + 1 + p->nparams;
        base = fpos + 1 + nargs;
        for (i = 0; i < p->nparams; i++) th->stack[base + i] = i < nargs ? th->stack[fpos + 1 + i] : lv_nil();
    } else {
        base = fpos + 1;
        for (i = nargs; i < p->nparams; i++) th->stack[base + i] = lv_nil();
    }
    for (i = p->nparams; i < p->nslots; i++) th->stack[base + i] = lv_nil();
    th->top = base + p->nslots;
    if (th->nframes >= th->capframes) {
        int nc = th->capframes ? th->capframes * 2 : 8;
        LFrame* nf = (LFrame*)realloc(th->frames, sizeof(LFrame) * (size_t)nc);
        if (!nf) {
            lvm_error(vm, "out of memory");
            return 0;
        }
        th->frames = nf;
        th->capframes = nc;
    }
    f = &th->frames[th->nframes++];
    f->cl = cl;
    f->pc = p->code;
    f->func = fpos;
    f->base = base;
    f->varbase = varbase;
    f->nvar = nvar;
    f->nres = nres;
    f->protect = protect;
    return 1;
}

static void place_results(LThread* th, int dst, int src, int n, int want)
{
    int i;
    if (want < 0) want = n;
    for (i = 0; i < want; i++) th->stack[dst + i] = i < n ? th->stack[src + i] : lv_nil();
    th->top = dst + want;
}

static int call_native(lvm* vm, LThread* th, int fpos, int nargs, int nres)
{
    LNative* nf = (LNative*)th->stack[fpos].u.o;
    int r, base = fpos + 1;
    th->top = base + nargs;
    r = nf->fn(vm, th, base, nargs);
    if (r == -1) {
        th->yield_func = fpos;
        th->yield_nres = nres;
        return RES_YIELD;
    }
    if (r < 0 || vm->err_set) {
        if (!vm->err_set) lvm_error(vm, "error in %s", nf->name ? nf->name : "native function");
        return RES_ERR;
    }
    if (th->script >= 0 && th->script < vm->nscripts && !vm->scripts[th->script].alive) {
        lvm_error(vm, "script was disabled");
        return RES_ERR;
    }
    if (r > th->top - base) r = th->top - base;
    if (!lvm_ensure(vm, th, nres > r ? nres - r + 1 : 1)) return RES_ERR;
    place_results(th, fpos, th->top - r, r, nres);
    return RES_OK;
}

static int do_call(lvm* vm, LThread* th, int fpos, int nargs, int nres, int* pushed)
{
    Value f = th->stack[fpos];
    *pushed = 0;
    if (f.t == LT_FUNC && f.u.o->type == GO_CLOSURE) {
        if (!push_frame(vm, th, fpos, nargs, nres, 0)) return RES_ERR;
        *pushed = 1;
        return RES_OK;
    }
    if (is_pcall(f)) {
        Value g;
        if (nargs < 1) {
            lvm_error(vm, "missing argument to pcall");
            return RES_ERR;
        }
        g = th->stack[fpos + 1];
        if (g.t == LT_FUNC && g.u.o->type == GO_CLOSURE) {
            if (!push_frame(vm, th, fpos + 1, nargs - 1, nres < 0 ? -1 : (nres > 0 ? nres - 1 : 0), 1)) return RES_ERR;
            *pushed = 1;
            return RES_OK;
        }
        if (g.t == LT_FUNC && g.u.o->type == GO_NATIVE) {
            int r = call_native(vm, th, fpos + 1, nargs - 1, -1), n;
            if (r == RES_YIELD) {
                vm->err_set = 0;
                lvm_error(vm, "attempt to yield across pcall");
                r = RES_ERR;
            }
            if (r == RES_ERR) {
                LStr* m = lstr_c(vm, vm->err);
                vm->err_set = 0;
                th->stack[fpos] = lv_bool(0);
                th->stack[fpos + 1] = m ? lv_obj(LT_STR, m) : lv_nil();
                place_results(th, fpos, fpos, 2, nres);
                return RES_OK;
            }
            n = th->top - (fpos + 1);
            th->stack[fpos] = lv_bool(1);
            place_results(th, fpos, fpos, n + 1, nres);
            return RES_OK;
        }
        th->stack[fpos] = lv_bool(0);
        {
            LStr* m = lstr_c(vm, "attempt to call a non function value");
            th->stack[fpos + 1] = m ? lv_obj(LT_STR, m) : lv_nil();
        }
        if (!lvm_ensure(vm, th, 2)) return RES_ERR;
        place_results(th, fpos, fpos, 2, nres);
        return RES_OK;
    }
    if (f.t == LT_FUNC && f.u.o->type == GO_NATIVE) return call_native(vm, th, fpos, nargs, nres);
    {
        Value h = get_meta(vm, f, "__call");
        if (h.t == LT_FUNC) {
            int i;
            if (!lvm_ensure(vm, th, 1)) return RES_ERR;
            for (i = fpos + nargs; i >= fpos; i--) th->stack[i + 1] = th->stack[i];
            th->stack[fpos] = h;
            th->top = fpos + nargs + 2;
            return do_call(vm, th, fpos, nargs + 1, nres, pushed);
        }
    }
    lvm_error(vm, "attempt to call a %s value", lv_typename(f));
    return RES_ERR;
}

static int current_line(LThread* th)
{
    LFrame* f;
    int pc;
    if (!th->nframes) return 0;
    f = &th->frames[th->nframes - 1];
    pc = (int)(f->pc - f->cl->p->code) - 1;
    if (pc < 0) pc = 0;
    if (pc >= f->cl->p->ncode) pc = f->cl->p->ncode - 1;
    return pc >= 0 ? f->cl->p->lines[pc] : 0;
}

static int handle_error(lvm* vm, LThread* th, int stop_depth)
{
    int i;
    if (strncmp(vm->err, "line ", 5) != 0) {
        char tmp[sizeof(vm->err)];
        snprintf(tmp, sizeof(tmp), "line %d: %.480s", current_line(th), vm->err);
        memcpy(vm->err, tmp, sizeof(vm->err));
    }
    for (i = th->nframes - 1; i >= stop_depth; i--) {
        if (th->frames[i].protect) {
            int dst = th->frames[i].func - 1, want = th->frames[i].nres;
            LStr* m = lstr_c(vm, vm->err);
            th->nframes = i;
            vm->err_set = 0;
            th->stack[dst] = lv_bool(0);
            th->stack[dst + 1] = m ? lv_obj(LT_STR, m) : lv_nil();
            place_results(th, dst, dst, 2, want < 0 ? -1 : want + 1);
            return 1;
        }
    }
    return 0;
}

static int execute(lvm* vm, LThread* th, int stop_depth)
{
    LFrame* f;
    LClosure* cl;
    LProto* p;
    const int* pc;
    Value* S;
    int base, ob;
    Value* K;
#define RELOAD() do { f = &th->frames[th->nframes - 1]; cl = f->cl; p = cl->p; pc = f->pc; base = f->base; ob = base + p->nslots; K = p->k; S = th->stack; } while (0)
#define SAVE() (f->pc = pc)
#define TOP (th->top)
#define PUSH(v) (S[th->top++] = (v))
#define ERRJ() do { SAVE(); goto on_error; } while (0)
    if (th->nframes <= stop_depth) return RES_OK;
    RELOAD();
    for (;;) {
        int op = *pc++;
        if (--vm->budget <= 0) {
            SAVE();
            lvm_error(vm, "script ran too long without yielding");
            vm->budget = 0;
            return RES_ERR;
        }
        switch (op) {
        case OP_NIL: PUSH(lv_nil()); break;
        case OP_TRUE: PUSH(lv_bool(1)); break;
        case OP_FALSE: PUSH(lv_bool(0)); break;
        case OP_K: PUSH(K[*pc++]); break;
        case OP_GETL: PUSH(S[base + *pc++]); break;
        case OP_SETL: S[base + *pc++] = S[--th->top]; break;
        case OP_GETC:
        {
            Value c = S[base + *pc++];
            PUSH(c.t == LT_CELL ? ((LCell*)c.u.o)->v : c);
            break;
        }
        case OP_SETC:
        {
            Value* c = &S[base + *pc++];
            if (c->t == LT_CELL) ((LCell*)c->u.o)->v = S[--th->top];
            else *c = S[--th->top];
            break;
        }
        case OP_NEWC:
        {
            LCell* c = new_cell(vm, lv_nil());
            if (!c) { lvm_error(vm, "out of memory"); ERRJ(); }
            S[base + *pc++] = lv_obj(LT_CELL, c);
            break;
        }
        case OP_NEWCV:
        {
            LCell* c = new_cell(vm, S[--th->top]);
            if (!c) { lvm_error(vm, "out of memory"); ERRJ(); }
            S[base + *pc++] = lv_obj(LT_CELL, c);
            break;
        }
        case OP_BOXP:
        {
            int a = *pc++;
            LCell* c = new_cell(vm, S[base + a]);
            if (!c) { lvm_error(vm, "out of memory"); ERRJ(); }
            S[base + a] = lv_obj(LT_CELL, c);
            break;
        }
        case OP_GETU: PUSH(cl->up[*pc++]->v); break;
        case OP_SETU: cl->up[*pc++]->v = S[--th->top]; break;
        case OP_GETG:
        {
            Value k = K[*pc++], v = lv_nil();
            LScript* sc = (th->script >= 0 && th->script < vm->nscripts) ? &vm->scripts[th->script] : NULL;
            if (sc && sc->env) v = ltab_get(sc->env, k);
            if (v.t == LT_NIL) v = ltab_get(vm->builtins, k);
            PUSH(v);
            break;
        }
        case OP_SETG:
        {
            Value k = K[*pc++];
            LScript* sc = (th->script >= 0 && th->script < vm->nscripts) ? &vm->scripts[th->script] : NULL;
            Value v = S[--th->top];
            if (sc && sc->env) ltab_set(vm, sc->env, k, v);
            else ltab_set(vm, vm->builtins, k, v);
            break;
        }
        case OP_GETT:
        case OP_GETF:
        {
            Value obj, key, v;
            int err = 0;
            if (op == OP_GETT) {
                key = S[th->top - 1];
                obj = S[th->top - 2];
            } else {
                key = K[*pc++];
                obj = S[th->top - 1];
            }
            SAVE();
            if (obj.t == LT_TABLE && !((LTable*)obj.u.o)->meta) v = ltab_get((LTable*)obj.u.o, key);
            else {
                v = vm_index(vm, obj, key, &err);
                S = th->stack;
                if (err || vm->err_set) ERRJ();
            }
            if (op == OP_GETT) th->top--;
            S[th->top - 1] = v;
            break;
        }
        case OP_SETT:
        {
            Value val = S[th->top - 1], key = S[th->top - 2], obj = S[th->top - 3];
            SAVE();
            if (!vm_newindex(vm, obj, key, val)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top -= 3;
            break;
        }
        case OP_SETF:
        {
            Value key = K[*pc++], val = S[th->top - 1], obj = S[th->top - 2];
            SAVE();
            if (!vm_newindex(vm, obj, key, val)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top -= 2;
            break;
        }
        case OP_SETTAT:
        {
            int ao = *pc++, ak = *pc++;
            Value val = S[th->top - 1];
            SAVE();
            if (!vm_newindex(vm, S[ob + ao], S[ob + ak], val)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top--;
            break;
        }
        case OP_SETFAT:
        {
            int ao = *pc++;
            Value key = K[*pc++], val = S[th->top - 1];
            SAVE();
            if (!vm_newindex(vm, S[ob + ao], key, val)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top--;
            break;
        }
        case OP_NEWTAB:
        {
            LTable* t = ltab_new(vm, 0, 0);
            if (!t) { lvm_error(vm, "out of memory"); ERRJ(); }
            PUSH(lv_obj(LT_TABLE, t));
            break;
        }
        case OP_SETI:
        {
            int n = *pc++;
            ltab_set(vm, (LTable*)S[th->top - 2].u.o, lv_num(n), S[th->top - 1]);
            th->top--;
            break;
        }
        case OP_SETLISTM:
        {
            int a = *pc++, n = *pc++, i;
            LTable* t = (LTable*)S[ob + a].u.o;
            for (i = ob + a + 1; i < th->top; i++) ltab_set(vm, t, lv_num(n++), S[i]);
            th->top = ob + a + 1;
            break;
        }
        case OP_CALL:
        {
            int a = *pc++, nargs = *pc++, nres = *pc++, pushed, r, fpos = ob + a;
            if (nargs < 0) nargs = th->top - fpos - 1;
            SAVE();
            r = do_call(vm, th, fpos, nargs, nres, &pushed);
            if (r == RES_ERR) {
                S = th->stack;
                goto on_error;
            }
            if (r == RES_YIELD) return RES_YIELD;
            RELOAD();
            break;
        }
        case OP_SELF:
        {
            Value key = K[*pc++], obj = S[th->top - 1], v;
            int err = 0;
            SAVE();
            if (!lvm_ensure(vm, th, 1)) ERRJ();
            S = th->stack;
            v = vm_index(vm, obj, key, &err);
            S = th->stack;
            if (err || vm->err_set) ERRJ();
            S[th->top - 1] = v;
            PUSH(obj);
            break;
        }
        case OP_RET:
        {
            int a = *pc++, n = *pc++, src = ob + a, dst, want, protect;
            LFrame* fr = f;
            if (n < 0) n = th->top - src;
            dst = fr->func;
            want = fr->nres;
            protect = fr->protect;
            th->nframes--;
            if (protect) {
                int i;
                dst = fr->func - 1;
                for (i = n - 1; i >= 0; i--) S[src + i + 1] = S[src + i];
                S[src] = lv_bool(1);
                n++;
                if (want >= 0) want++;
            }
            if (th->nframes <= stop_depth) {
                place_results(th, dst, src, n, want);
                return RES_OK;
            }
            if (!lvm_ensure(vm, th, want > n ? want - n + 1 : 1)) {
                RELOAD();
                goto on_error;
            }
            S = th->stack;
            place_results(th, dst, src, n, want);
            RELOAD();
            break;
        }
        case OP_JMP: pc = p->code + *pc; break;
        case OP_JF:
        {
            int t = *pc++;
            if (!lv_truthy(S[--th->top])) pc = p->code + t;
            break;
        }
        case OP_JT:
        {
            int t = *pc++;
            if (lv_truthy(S[--th->top])) pc = p->code + t;
            break;
        }
        case OP_AND:
        {
            int t = *pc++;
            if (!lv_truthy(S[th->top - 1])) pc = p->code + t;
            else th->top--;
            break;
        }
        case OP_OR:
        {
            int t = *pc++;
            if (lv_truthy(S[th->top - 1])) pc = p->code + t;
            else th->top--;
            break;
        }
        case OP_ADD: case OP_SUB: case OP_MUL: case OP_DIV: case OP_IDIV: case OP_MOD: case OP_POW:
        {
            Value a = S[th->top - 2], b = S[th->top - 1], r;
            if (a.t == LT_NUM && b.t == LT_NUM) {
                double x = a.u.n, y = b.u.n;
                switch (op) {
                case OP_ADD: r = lv_num(x + y); break;
                case OP_SUB: r = lv_num(x - y); break;
                case OP_MUL: r = lv_num(x * y); break;
                case OP_DIV: r = lv_num(x / y); break;
                default:
                    arith(vm, op, a, b, &r);
                    break;
                }
            } else {
                SAVE();
                if (!arith(vm, op, a, b, &r)) { S = th->stack; ERRJ(); }
                S = th->stack;
            }
            th->top--;
            S[th->top - 1] = r;
            break;
        }
        case OP_CONCAT:
        {
            Value r;
            SAVE();
            if (!concat(vm, S[th->top - 2], S[th->top - 1], &r)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top--;
            S[th->top - 1] = r;
            break;
        }
        case OP_EQ:
        case OP_NE:
        {
            Value a = S[th->top - 2], b = S[th->top - 1];
            int e = lv_equal(a, b);
            if (!e && a.t == LT_TABLE && b.t == LT_TABLE) {
                Value out;
                SAVE();
                if (meta_bin(vm, "__eq", a, b, &out) == 1) e = lv_truthy(out);
                S = th->stack;
                if (vm->err_set) ERRJ();
            }
            th->top--;
            S[th->top - 1] = lv_bool(op == OP_EQ ? e : !e);
            break;
        }
        case OP_LT: case OP_LE: case OP_GT: case OP_GE:
        {
            int res = 0;
            SAVE();
            if (!compare(vm, op, S[th->top - 2], S[th->top - 1], &res)) { S = th->stack; ERRJ(); }
            S = th->stack;
            th->top--;
            S[th->top - 1] = lv_bool(res);
            break;
        }
        case OP_NOT: S[th->top - 1] = lv_bool(!lv_truthy(S[th->top - 1])); break;
        case OP_NEG:
        {
            Value a = S[th->top - 1], r;
            if (a.t == LT_NUM) r = lv_num(-a.u.n);
            else if (a.t == LT_UD) {
                SAVE();
                if (!llib_arith(vm, OP_NEG, a, a, &r)) { S = th->stack; ERRJ(); }
                S = th->stack;
            } else if (a.t == LT_TABLE && get_meta(vm, a, "__unm").t != LT_NIL) {
                SAVE();
                if (meta_bin(vm, "__unm", a, a, &r) != 1) { S = th->stack; ERRJ(); }
                S = th->stack;
            } else {
                double d;
                if (!lv_tonumber(a, &d)) {
                    lvm_error(vm, "attempt to perform arithmetic on %s", lv_typename(a));
                    ERRJ();
                }
                r = lv_num(-d);
            }
            S[th->top - 1] = r;
            break;
        }
        case OP_LEN:
        {
            Value a = S[th->top - 1];
            if (a.t == LT_STR) S[th->top - 1] = lv_num(((LStr*)a.u.o)->len);
            else if (a.t == LT_TABLE) {
                Value h = get_meta(vm, a, "__len"), r;
                if (h.t != LT_NIL) {
                    SAVE();
                    if (!lvm_call_sync(vm, h, &a, 1, &r, 1)) { S = th->stack; ERRJ(); }
                    S = th->stack;
                    S[th->top - 1] = r;
                } else {
                    S[th->top - 1] = lv_num(ltab_len((LTable*)a.u.o));
                }
            } else {
                lvm_error(vm, "attempt to get length of a %s value", lv_typename(a));
                ERRJ();
            }
            break;
        }
        case OP_CLOSURE:
        {
            LProto* np = p->p[*pc++];
            LClosure* c = (LClosure*)lgc_alloc(vm, sizeof(LClosure) + sizeof(LCell*) * (size_t)(np->nup > 0 ? np->nup : 1), GO_CLOSURE);
            int i;
            if (!c) { lvm_error(vm, "out of memory"); ERRJ(); }
            c->p = np;
            c->nup = np->nup;
            for (i = 0; i < np->nup; i++) {
                if (np->up_instack[i]) {
                    Value* sv = &S[base + np->up_index[i]];
                    if (sv->t != LT_CELL) {
                        LCell* nc = new_cell(vm, *sv);
                        if (!nc) { lvm_error(vm, "out of memory"); ERRJ(); }
                        *sv = lv_obj(LT_CELL, nc);
                    }
                    c->up[i] = (LCell*)sv->u.o;
                } else c->up[i] = cl->up[np->up_index[i]];
                if (!c->up[i]) {
                    c->up[i] = new_cell(vm, lv_nil());
                    if (!c->up[i]) { lvm_error(vm, "out of memory"); ERRJ(); }
                }
            }
            PUSH(lv_obj(LT_FUNC, c));
            break;
        }
        case OP_POP: th->top -= *pc++; break;
        case OP_DUPN:
        {
            int n = *pc++, i;
            for (i = 0; i < n; i++) S[th->top + i] = S[th->top - n + i];
            th->top += n;
            break;
        }
        case OP_VARARG:
        {
            int want = *pc++, i, n = f->nvar;
            if (want < 0) {
                SAVE();
                if (!lvm_ensure(vm, th, n + 1)) ERRJ();
                S = th->stack;
                for (i = 0; i < n; i++) S[th->top + i] = S[f->varbase + i];
                th->top += n;
            } else {
                for (i = 0; i < want; i++) S[th->top + i] = i < n ? S[f->varbase + i] : lv_nil();
                th->top += want;
            }
            break;
        }
        case OP_FORPREP:
        {
            int a = *pc++, t = *pc++;
            Value *v0 = &S[base + a], *v1 = &S[base + a + 1], *v2 = &S[base + a + 2];
            double x, y, z;
            if (!lv_tonumber(*v0, &x)) { lvm_error(vm, "invalid 'for' initial value (number expected, got %s)", lv_typename(*v0)); ERRJ(); }
            if (!lv_tonumber(*v1, &y)) { lvm_error(vm, "invalid 'for' limit (number expected, got %s)", lv_typename(*v1)); ERRJ(); }
            if (!lv_tonumber(*v2, &z)) { lvm_error(vm, "invalid 'for' step (number expected, got %s)", lv_typename(*v2)); ERRJ(); }
            if (z == 0) { lvm_error(vm, "'for' step is zero"); ERRJ(); }
            *v0 = lv_num(x);
            *v1 = lv_num(y);
            *v2 = lv_num(z);
            if (z > 0 ? x > y : x < y) pc = p->code + t;
            break;
        }
        case OP_FORLOOP:
        {
            int a = *pc++, t = *pc++;
            double x = S[base + a].u.n + S[base + a + 2].u.n, y = S[base + a + 1].u.n, z = S[base + a + 2].u.n;
            S[base + a].u.n = x;
            if (z > 0 ? x <= y : x >= y) pc = p->code + t;
            break;
        }
        case OP_TFORPREP:
        {
            int a = *pc++;
            Value g = S[base + a];
            if (g.t == LT_TABLE && get_meta(vm, g, "__call").t == LT_NIL) {
                Value nx = ltab_get(vm->builtins, lv_obj(LT_STR, lstr_c(vm, "next")));
                S[base + a + 1] = g;
                S[base + a + 2] = lv_nil();
                S[base + a] = nx;
            }
            break;
        }
        case OP_TFORTEST:
        {
            int a = *pc++, n = *pc++, t = *pc++;
            Value first = S[th->top - n];
            if (first.t == LT_NIL) {
                th->top -= n;
                pc = p->code + t;
            } else {
                S[base + a + 2] = first;
            }
            break;
        }
        default:
            lvm_error(vm, "invalid instruction");
            ERRJ();
        }
        continue;
    on_error:
        S = th->stack;
        if (!vm->err_set) lvm_error(vm, "unknown error");
        if (handle_error(vm, th, stop_depth)) {
            if (th->nframes <= stop_depth) return RES_OK;
            RELOAD();
            continue;
        }
        return RES_ERR;
    }
#undef RELOAD
#undef SAVE
#undef TOP
#undef PUSH
#undef ERRJ
}

int lvm_call_sync(lvm* vm, Value fn, Value* args, int nargs, Value* out, int nout)
{
    LThread* th;
    int i, r, depth_ok;
    if (vm->depth > 40) {
        lvm_error(vm, "too many nested calls");
        return 0;
    }
    th = (LThread*)lgc_alloc(vm, sizeof(LThread), GO_THREAD);
    if (!th) {
        lvm_error(vm, "out of memory");
        return 0;
    }
    th->script = vm->cur_script;
    th->yield_func = -1;
    if (vm->ntmp_roots < 8) vm->tmp_roots[vm->ntmp_roots++] = lv_obj(LT_THREAD, th);
    depth_ok = 1;
    if (!lvm_ensure(vm, th, nargs + 2)) depth_ok = 0;
    if (depth_ok) {
        th->stack[0] = fn;
        for (i = 0; i < nargs; i++) th->stack[1 + i] = args[i];
        th->top = 1 + nargs;
        vm->depth++;
        if (fn.t == LT_FUNC && fn.u.o->type == GO_CLOSURE) {
            if (!push_frame(vm, th, 0, nargs, nout, 0)) r = RES_ERR;
            else r = execute(vm, th, 0);
        } else {
            int pushed;
            r = do_call(vm, th, 0, nargs, nout, &pushed);
            if (r == RES_OK && pushed) r = execute(vm, th, 0);
        }
        vm->depth--;
        if (r == RES_YIELD) {
            vm->err_set = 0;
            lvm_error(vm, "attempt to yield from a metamethod or callback");
            r = RES_ERR;
        }
        if (r == RES_OK) {
            for (i = 0; i < nout; i++) out[i] = i < th->top ? th->stack[i] : lv_nil();
        }
    } else {
        r = RES_ERR;
    }
    if (vm->ntmp_roots > 0) vm->ntmp_roots--;
    return r == RES_OK;
}

int lvm_resume(lvm* vm, LThread* th, int nargs)
{
    int r, save_script = vm->cur_script;
    if (th->status == TH_DEAD) return RES_ERR;
    vm->cur_script = th->script;
    th->status = TH_RUNNING;
    vm->depth++;
    if (th->yield_func >= 0) {
        int src = th->top - nargs;
        if (src < 0) src = 0;
        if (!lvm_ensure(vm, th, (th->yield_nres > nargs ? th->yield_nres : nargs) + 2)) {
            r = RES_ERR;
            goto out;
        }
        place_results(th, th->yield_func, src, nargs, th->yield_nres);
        th->yield_func = -1;
        r = th->nframes ? execute(vm, th, 0) : RES_OK;
    } else if (th->nframes == 0) {
        int pushed;
        Value f = th->stack[0];
        if (f.t != LT_FUNC) {
            lvm_error(vm, "attempt to call a %s value", lv_typename(f));
            r = RES_ERR;
        } else {
            r = do_call(vm, th, 0, nargs, -1, &pushed);
            if (r == RES_OK && pushed) r = execute(vm, th, 0);
        }
    } else {
        r = execute(vm, th, 0);
    }
out:
    vm->depth--;
    vm->cur_script = save_script;
    if (r == RES_YIELD) {
        if (th->status == TH_RUNNING) th->status = TH_READY;
    } else {
        th->status = TH_DEAD;
        th->nframes = 0;
        th->top = 0;
    }
    if (r == RES_ERR && !vm->resume_no_fail) {
        char msg[600];
        snprintf(msg, sizeof(msg), "%s", vm->err);
        vm->err_set = 0;
        lvm_script_fail(vm, th->script, msg);
    }
    return r;
}

int lvm_spawn(lvm* vm, Value fn, Value* args, int nargs, int script)
{
    LThread* th = lvm_thread_new(vm, script);
    int i;
    if (!th) return 0;
    if (!lvm_ensure(vm, th, nargs + 2)) return 0;
    th->stack[0] = fn;
    for (i = 0; i < nargs; i++) th->stack[1 + i] = args[i];
    th->top = 1 + nargs;
    th->start_nargs = nargs;
    lvm_resume(vm, th, nargs);
    return 1;
}

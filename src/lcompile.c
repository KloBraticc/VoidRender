#include "luau.h"
#include "lopcodes.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <setjmp.h>

enum {
    TK_EOF = 256, TK_NAME, TK_NUM, TK_STR,
    TK_AND, TK_BREAK, TK_DO, TK_ELSE, TK_ELSEIF, TK_END, TK_FALSE, TK_FOR, TK_FUNCTION, TK_IF, TK_IN,
    TK_LOCAL, TK_NIL, TK_NOT, TK_OR, TK_REPEAT, TK_RETURN, TK_THEN, TK_TRUE, TK_UNTIL, TK_WHILE,
    TK_EQ, TK_NE, TK_LE, TK_GE, TK_CONCAT, TK_DOTS, TK_IDIV, TK_DCOLON, TK_ARROW,
    TK_ADDEQ, TK_SUBEQ, TK_MULEQ, TK_DIVEQ, TK_IDIVEQ, TK_MODEQ, TK_POWEQ, TK_CATEQ
};

static const char* kw[] = { "and", "break", "do", "else", "elseif", "end", "false", "for", "function", "if", "in",
    "local", "nil", "not", "or", "repeat", "return", "then", "true", "until", "while", NULL };

typedef struct Arena {
    struct Arena* next;
    size_t used;
    size_t cap;
    unsigned char* mem;
} Arena;

typedef struct LocalInfo {
    char* name;
    int slot;
    int captured;
} LocalInfo;

typedef struct Expr Expr;
typedef struct Stat Stat;
typedef struct FuncState FuncState;

enum { E_NIL, E_TRUE, E_FALSE, E_NUM, E_STR, E_VARARG, E_FUNC, E_TABLE, E_BIN, E_UN, E_AND, E_OR, E_LOCAL, E_UPVAL, E_GLOBAL, E_INDEX, E_CALL, E_METH, E_PAREN, E_IFX };

struct Expr {
    int kind;
    int line;
    int op;
    double num;
    char* str;
    int slen;
    Expr* a;
    Expr* b;
    Expr* c;
    Expr** list;
    int n;
    Expr** keys;
    LocalInfo* loc;
    int up;
    FuncState* fn;
};

enum { S_LOCAL, S_ASSIGN, S_COMPOUND, S_CALL, S_DO, S_WHILE, S_REPEAT, S_IF, S_NFOR, S_GFOR, S_RETURN, S_BREAK, S_CONTINUE, S_LOCALFUNC };

typedef struct Block {
    Stat** list;
    int n;
} Block;

struct Stat {
    int kind;
    int line;
    int op;
    Expr** targets;
    int ntargets;
    Expr** exprs;
    int nexprs;
    LocalInfo** locals;
    int nlocals;
    Block* blocks;
    int nblocks;
    Expr** conds;
    int hidden;
    int nhidden;
};

typedef struct UpDesc {
    int instack;
    int index;
    void* key;
    char* name;
} UpDesc;

typedef struct Loop {
    int* breaks;
    int nbreaks;
    int* conts;
    int nconts;
    struct Loop* prev;
} Loop;

struct FuncState {
    FuncState* parent;
    LocalInfo** active;
    int nactive;
    int capactive;
    int nslots;
    int maxslots;
    UpDesc* ups;
    int nups;
    int capups;
    int is_vararg;
    int nparams;
    LocalInfo** params;
    Block* body;
    char* name;
    LProto* proto;
    int depth;
    int maxdepth;
    Loop* loop;
    int line;
};

typedef struct Parser {
    lvm* vm;
    const char* src;
    size_t len;
    size_t pos;
    int line;
    int tk;
    double tnum;
    char* tstr;
    int tlen;
    int tline;
    int ahead_tk;
    double ahead_num;
    char* ahead_str;
    int ahead_len;
    int ahead_line;
    int has_ahead;
    Arena* arena;
    FuncState* fs;
    char* err;
    size_t errsz;
    jmp_buf jb;
    int nest;
    const char* chunk;
    LProto** protos;
    int nprotos;
    int capprotos;
    LProto* result;
} Parser;

static void* amalloc(Parser* P, size_t n);

static void perr(Parser* P, const char* fmt, const char* a)
{
    char tmp[256];
    snprintf(tmp, sizeof(tmp), fmt, a ? a : "");
    snprintf(P->err, P->errsz, "%s:%d: %s", P->chunk, P->tline ? P->tline : P->line, tmp);
    longjmp(P->jb, 1);
}

static void* amalloc(Parser* P, size_t n)
{
    Arena* a = P->arena;
    void* r;
    n = (n + 15) & ~(size_t)15;
    if (!a || a->used + n > a->cap) {
        size_t cap = n > 65536 ? n : 65536;
        Arena* na = (Arena*)malloc(sizeof(Arena));
        if (!na) perr(P, "out of memory", NULL);
        na->mem = (unsigned char*)malloc(cap);
        if (!na->mem) {
            free(na);
            perr(P, "out of memory", NULL);
        }
        na->cap = cap;
        na->used = 0;
        na->next = a;
        P->arena = na;
        a = na;
    }
    r = a->mem + a->used;
    a->used += n;
    memset(r, 0, n);
    return r;
}

static void** grow_list(Parser* P, void** list, int n, int* cap)
{
    if (n >= *cap) {
        int nc = *cap ? *cap * 2 : 4;
        void** nl = (void**)amalloc(P, sizeof(void*) * (size_t)nc);
        if (n && list) memcpy(nl, list, sizeof(void*) * (size_t)n);
        *cap = nc;
        return nl;
    }
    return list;
}

static char* adup(Parser* P, const char* s, int n)
{
    char* d = (char*)amalloc(P, (size_t)n + 1);
    memcpy(d, s, (size_t)n);
    d[n] = 0;
    return d;
}

static int peekc(Parser* P, size_t off)
{
    return P->pos + off < P->len ? (unsigned char)P->src[P->pos + off] : -1;
}

static int long_bracket_level(Parser* P)
{
    size_t i = 1;
    int lvl = 0;
    if (peekc(P, 0) != '[') return -1;
    while (peekc(P, i) == '=') {
        lvl++;
        i++;
    }
    return peekc(P, i) == '[' ? lvl : -1;
}

static void read_long(Parser* P, int lvl, int keep)
{
    size_t start;
    P->pos += (size_t)lvl + 2;
    if (peekc(P, 0) == '\r') P->pos++;
    if (peekc(P, 0) == '\n') {
        P->line++;
        P->pos++;
    }
    start = P->pos;
    for (;;) {
        int c = peekc(P, 0);
        if (c < 0) perr(P, "unfinished long string or comment", NULL);
        if (c == ']') {
            int k = 1;
            while (peekc(P, (size_t)k) == '=') k++;
            if (k - 1 == lvl && peekc(P, (size_t)k) == ']') {
                if (keep) {
                    P->tstr = adup(P, P->src + start, (int)(P->pos - start));
                    P->tlen = (int)(P->pos - start);
                }
                P->pos += (size_t)k + 1;
                return;
            }
        }
        if (c == '\n') P->line++;
        P->pos++;
    }
}

static int hexv(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void put_utf8(char* buf, int* n, unsigned cp)
{
    if (cp < 0x80) buf[(*n)++] = (char)cp;
    else if (cp < 0x800) {
        buf[(*n)++] = (char)(0xC0 | (cp >> 6));
        buf[(*n)++] = (char)(0x80 | (cp & 63));
    } else if (cp < 0x10000) {
        buf[(*n)++] = (char)(0xE0 | (cp >> 12));
        buf[(*n)++] = (char)(0x80 | ((cp >> 6) & 63));
        buf[(*n)++] = (char)(0x80 | (cp & 63));
    } else {
        buf[(*n)++] = (char)(0xF0 | (cp >> 18));
        buf[(*n)++] = (char)(0x80 | ((cp >> 12) & 63));
        buf[(*n)++] = (char)(0x80 | ((cp >> 6) & 63));
        buf[(*n)++] = (char)(0x80 | (cp & 63));
    }
}

static void read_string(Parser* P, int q)
{
    size_t start = P->pos + 1, i;
    char* buf;
    int n = 0;
    for (i = start; i < P->len && P->src[i] != q; i++) {
        if (P->src[i] == '\\') i++;
        else if (P->src[i] == '\n') break;
    }
    buf = (char*)amalloc(P, i - start + 8);
    P->pos++;
    for (;;) {
        int c = peekc(P, 0);
        if (c < 0 || c == '\n') perr(P, "unfinished string", NULL);
        if (c == q) {
            P->pos++;
            break;
        }
        if (c == '\\') {
            int e = peekc(P, 1);
            P->pos += 2;
            switch (e) {
            case 'n': buf[n++] = '\n'; break;
            case 't': buf[n++] = '\t'; break;
            case 'r': buf[n++] = '\r'; break;
            case 'a': buf[n++] = '\a'; break;
            case 'b': buf[n++] = '\b'; break;
            case 'f': buf[n++] = '\f'; break;
            case 'v': buf[n++] = '\v'; break;
            case '\\': buf[n++] = '\\'; break;
            case '"': buf[n++] = '"'; break;
            case '\'': buf[n++] = '\''; break;
            case '\n': buf[n++] = '\n'; P->line++; break;
            case 'x':
            {
                int h1 = hexv(peekc(P, 0)), h2 = hexv(peekc(P, 1));
                if (h1 < 0 || h2 < 0) perr(P, "invalid hex escape", NULL);
                buf[n++] = (char)(h1 * 16 + h2);
                P->pos += 2;
                break;
            }
            case 'z':
                while (peekc(P, 0) == ' ' || peekc(P, 0) == '\t' || peekc(P, 0) == '\n' || peekc(P, 0) == '\r') {
                    if (peekc(P, 0) == '\n') P->line++;
                    P->pos++;
                }
                break;
            case 'u':
            {
                unsigned cp = 0;
                if (peekc(P, 0) != '{') perr(P, "invalid unicode escape", NULL);
                P->pos++;
                while (hexv(peekc(P, 0)) >= 0) {
                    cp = cp * 16 + (unsigned)hexv(peekc(P, 0));
                    P->pos++;
                    if (cp > 0x10FFFF) perr(P, "invalid unicode escape", NULL);
                }
                if (peekc(P, 0) != '}') perr(P, "invalid unicode escape", NULL);
                P->pos++;
                put_utf8(buf, &n, cp);
                break;
            }
            default:
                if (e >= '0' && e <= '9') {
                    int v = e - '0', k = 0;
                    while (k < 2 && peekc(P, 0) >= '0' && peekc(P, 0) <= '9') {
                        v = v * 10 + (peekc(P, 0) - '0');
                        P->pos++;
                        k++;
                    }
                    if (v > 255) perr(P, "invalid decimal escape", NULL);
                    buf[n++] = (char)v;
                } else {
                    perr(P, "invalid escape sequence", NULL);
                }
            }
            continue;
        }
        buf[n++] = (char)c;
        P->pos++;
    }
    buf[n] = 0;
    P->tstr = buf;
    P->tlen = n;
}

static int lex(Parser* P)
{
    for (;;) {
        int c = peekc(P, 0);
        P->tline = P->line;
        if (c < 0) return TK_EOF;
        if (c == '\n') {
            P->line++;
            P->pos++;
            continue;
        }
        if (c == ' ' || c == '\t' || c == '\r' || c == '\f' || c == '\v') {
            P->pos++;
            continue;
        }
        if (c == '-' && peekc(P, 1) == '-') {
            int lvl;
            P->pos += 2;
            lvl = long_bracket_level(P);
            if (lvl >= 0) {
                read_long(P, lvl, 0);
                continue;
            }
            while (peekc(P, 0) >= 0 && peekc(P, 0) != '\n') P->pos++;
            continue;
        }
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_') {
            size_t s = P->pos;
            int i;
            while ((peekc(P, 0) >= 'a' && peekc(P, 0) <= 'z') || (peekc(P, 0) >= 'A' && peekc(P, 0) <= 'Z') || peekc(P, 0) == '_' || (peekc(P, 0) >= '0' && peekc(P, 0) <= '9')) P->pos++;
            for (i = 0; kw[i]; i++)
                if (strlen(kw[i]) == P->pos - s && !memcmp(kw[i], P->src + s, P->pos - s)) return TK_AND + i;
            P->tstr = adup(P, P->src + s, (int)(P->pos - s));
            P->tlen = (int)(P->pos - s);
            return TK_NAME;
        }
        if ((c >= '0' && c <= '9') || (c == '.' && peekc(P, 1) >= '0' && peekc(P, 1) <= '9')) {
            char buf[128];
            int n = 0;
            if (c == '0' && (peekc(P, 1) == 'x' || peekc(P, 1) == 'X')) {
                double v = 0;
                P->pos += 2;
                while (hexv(peekc(P, 0)) >= 0 || peekc(P, 0) == '_') {
                    if (peekc(P, 0) != '_') v = v * 16 + hexv(peekc(P, 0));
                    P->pos++;
                }
                P->tnum = v;
                return TK_NUM;
            }
            if (c == '0' && (peekc(P, 1) == 'b' || peekc(P, 1) == 'B')) {
                double v = 0;
                P->pos += 2;
                while (peekc(P, 0) == '0' || peekc(P, 0) == '1' || peekc(P, 0) == '_') {
                    if (peekc(P, 0) != '_') v = v * 2 + (peekc(P, 0) - '0');
                    P->pos++;
                }
                P->tnum = v;
                return TK_NUM;
            }
            for (;;) {
                int d = peekc(P, 0);
                if ((d >= '0' && d <= '9') || d == '.' || d == '_') {
                    if (d != '_' && n < 120) buf[n++] = (char)d;
                    P->pos++;
                } else if ((d == 'e' || d == 'E')) {
                    if (n < 120) buf[n++] = (char)d;
                    P->pos++;
                    if (peekc(P, 0) == '+' || peekc(P, 0) == '-') {
                        if (n < 120) buf[n++] = (char)peekc(P, 0);
                        P->pos++;
                    }
                } else {
                    break;
                }
            }
            buf[n] = 0;
            P->tnum = strtod(buf, NULL);
            return TK_NUM;
        }
        if (c == '"' || c == '\'') {
            read_string(P, c);
            return TK_STR;
        }
        if (c == '`') perr(P, "string interpolation is not supported", NULL);
        if (c == '[') {
            int lvl = long_bracket_level(P);
            if (lvl >= 0) {
                read_long(P, lvl, 1);
                return TK_STR;
            }
        }
        P->pos++;
        switch (c) {
        case '=': if (peekc(P, 0) == '=') { P->pos++; return TK_EQ; } return '=';
        case '~': if (peekc(P, 0) == '=') { P->pos++; return TK_NE; } perr(P, "unexpected symbol", NULL); break;
        case '<': if (peekc(P, 0) == '=') { P->pos++; return TK_LE; } return '<';
        case '>': if (peekc(P, 0) == '=') { P->pos++; return TK_GE; } return '>';
        case ':': if (peekc(P, 0) == ':') { P->pos++; return TK_DCOLON; } return ':';
        case '+': if (peekc(P, 0) == '=') { P->pos++; return TK_ADDEQ; } return '+';
        case '-':
            if (peekc(P, 0) == '=') { P->pos++; return TK_SUBEQ; }
            if (peekc(P, 0) == '>') { P->pos++; return TK_ARROW; }
            return '-';
        case '*': if (peekc(P, 0) == '=') { P->pos++; return TK_MULEQ; } return '*';
        case '/':
            if (peekc(P, 0) == '/') {
                P->pos++;
                if (peekc(P, 0) == '=') { P->pos++; return TK_IDIVEQ; }
                return TK_IDIV;
            }
            if (peekc(P, 0) == '=') { P->pos++; return TK_DIVEQ; }
            return '/';
        case '%': if (peekc(P, 0) == '=') { P->pos++; return TK_MODEQ; } return '%';
        case '^': if (peekc(P, 0) == '=') { P->pos++; return TK_POWEQ; } return '^';
        case '.':
            if (peekc(P, 0) == '.') {
                P->pos++;
                if (peekc(P, 0) == '.') { P->pos++; return TK_DOTS; }
                if (peekc(P, 0) == '=') { P->pos++; return TK_CATEQ; }
                return TK_CONCAT;
            }
            return '.';
        default:
            if (strchr("(){}[];,#?|&", c)) return c;
            perr(P, "unexpected symbol", NULL);
        }
    }
}

static void next(Parser* P)
{
    if (P->has_ahead) {
        P->tk = P->ahead_tk;
        P->tnum = P->ahead_num;
        P->tstr = P->ahead_str;
        P->tlen = P->ahead_len;
        P->tline = P->ahead_line;
        P->has_ahead = 0;
        return;
    }
    P->tk = lex(P);
}

static int lookahead(Parser* P)
{
    if (!P->has_ahead) {
        int tk = P->tk, tl = P->tline, len = P->tlen;
        double num = P->tnum;
        char* str = P->tstr;
        P->ahead_tk = lex(P);
        P->ahead_num = P->tnum;
        P->ahead_str = P->tstr;
        P->ahead_len = P->tlen;
        P->ahead_line = P->tline;
        P->has_ahead = 1;
        P->tk = tk;
        P->tline = tl;
        P->tnum = num;
        P->tstr = str;
        P->tlen = len;
    }
    return P->ahead_tk;
}

static const char* tkname(int tk)
{
    static char buf[4];
    if (tk == TK_EOF) return "end of file";
    if (tk == TK_NAME) return "name";
    if (tk == TK_NUM) return "number";
    if (tk == TK_STR) return "string";
    if (tk >= TK_AND && tk <= TK_WHILE) return kw[tk - TK_AND];
    if (tk < 256) {
        buf[0] = (char)tk;
        buf[1] = 0;
        return buf;
    }
    return "operator";
}

static void expect(Parser* P, int tk)
{
    if (P->tk != tk) {
        char m[96];
        snprintf(m, sizeof(m), "expected %s near %%s", tkname(tk));
        perr(P, m, tkname(P->tk));
    }
    next(P);
}

static int test_next(Parser* P, int tk)
{
    if (P->tk == tk) {
        next(P);
        return 1;
    }
    return 0;
}

static int is_name(Parser* P, const char* s)
{
    return P->tk == TK_NAME && !strcmp(P->tstr, s);
}

static void skip_type(Parser* P);

static void skip_balanced(Parser* P, int open, int close)
{
    int depth = 0;
    do {
        if (P->tk == TK_EOF) perr(P, "unfinished type annotation", NULL);
        if (P->tk == open) depth++;
        else if (P->tk == close) depth--;
        next(P);
    } while (depth > 0);
}

static void skip_simple_type(Parser* P)
{
    if (P->tk == TK_NAME && !strcmp(P->tstr, "typeof")) {
        next(P);
        skip_balanced(P, '(', ')');
    } else if (P->tk == TK_NAME) {
        next(P);
        while (P->tk == '.') {
            next(P);
            if (P->tk == TK_NAME) next(P);
        }
        if (P->tk == '<') skip_balanced(P, '<', '>');
    } else if (P->tk == TK_NIL || P->tk == TK_STR || P->tk == TK_TRUE || P->tk == TK_FALSE) {
        next(P);
    } else if (P->tk == '{') {
        skip_balanced(P, '{', '}');
    } else if (P->tk == '(') {
        skip_balanced(P, '(', ')');
        if (P->tk == TK_ARROW) {
            next(P);
            skip_type(P);
        }
    } else if (P->tk == TK_DOTS) {
        next(P);
        if (P->tk == TK_NAME || P->tk == '{' || P->tk == '(') skip_simple_type(P);
    } else if (P->tk == '<') {
        skip_balanced(P, '<', '>');
        skip_simple_type(P);
    } else {
        perr(P, "invalid type annotation near %s", tkname(P->tk));
    }
    while (P->tk == '?') next(P);
}

static void skip_type(Parser* P)
{
    if (P->tk == '|' || P->tk == '&') next(P);
    skip_simple_type(P);
    while (P->tk == '|' || P->tk == '&') {
        next(P);
        skip_simple_type(P);
    }
}

static Expr* new_expr(Parser* P, int kind)
{
    Expr* e = (Expr*)amalloc(P, sizeof(Expr));
    e->kind = kind;
    e->line = P->tline;
    return e;
}

static Stat* new_stat(Parser* P, int kind)
{
    Stat* s = (Stat*)amalloc(P, sizeof(Stat));
    s->kind = kind;
    s->line = P->tline;
    return s;
}

static LocalInfo* new_local(Parser* P, const char* name)
{
    LocalInfo* l = (LocalInfo*)amalloc(P, sizeof(LocalInfo));
    l->name = adup(P, name, (int)strlen(name));
    l->slot = -1;
    return l;
}

static void activate(Parser* P, LocalInfo* l)
{
    FuncState* fs = P->fs;
    fs->active = (LocalInfo**)grow_list(P, (void**)fs->active, fs->nactive, &fs->capactive);
    fs->active[fs->nactive++] = l;
    l->slot = fs->nslots++;
    if (fs->nslots > fs->maxslots) fs->maxslots = fs->nslots;
    if (fs->nslots > 240) perr(P, "too many local variables", NULL);
}

static int add_up(Parser* P, FuncState* fs, int instack, int index, void* key, const char* name)
{
    int i;
    for (i = 0; i < fs->nups; i++)
        if (fs->ups[i].instack == instack && fs->ups[i].index == index && fs->ups[i].key == key) return i;
    if (fs->nups >= fs->capups) {
        int nc = fs->capups ? fs->capups * 2 : 8;
        UpDesc* nu = (UpDesc*)amalloc(P, sizeof(UpDesc) * (size_t)nc);
        if (fs->nups) memcpy(nu, fs->ups, sizeof(UpDesc) * (size_t)fs->nups);
        fs->ups = nu;
        fs->capups = nc;
    }
    if (fs->nups >= 200) perr(P, "too many upvalues", NULL);
    fs->ups[fs->nups].instack = instack;
    fs->ups[fs->nups].index = index;
    fs->ups[fs->nups].key = key;
    fs->ups[fs->nups].name = (char*)name;
    return fs->nups++;
}

static int resolve(Parser* P, FuncState* fs, const char* name, LocalInfo** loc, int* up)
{
    int i;
    for (i = fs->nactive - 1; i >= 0; i--) {
        if (!strcmp(fs->active[i]->name, name)) {
            *loc = fs->active[i];
            return 1;
        }
    }
    if (fs->parent) {
        LocalInfo* pl = NULL;
        int pu = -1;
        int r = resolve(P, fs->parent, name, &pl, &pu);
        if (r == 1) {
            pl->captured = 1;
            *up = add_up(P, fs, 1, pl->slot, pl, pl->name);
            return 2;
        }
        if (r == 2) {
            *up = add_up(P, fs, 0, pu, NULL, fs->parent->ups[pu].name);
            return 2;
        }
    }
    return 0;
}

static Expr* parse_expr(Parser* P, int limit);
static Block* parse_block(Parser* P);
static Expr* parse_funcbody(Parser* P, int is_method, int line, const char* name);

static Expr* name_expr(Parser* P, const char* name)
{
    Expr* e;
    LocalInfo* loc = NULL;
    int up = -1, r = resolve(P, P->fs, name, &loc, &up);
    if (r == 1) {
        e = new_expr(P, E_LOCAL);
        e->loc = loc;
    } else if (r == 2) {
        e = new_expr(P, E_UPVAL);
        e->up = up;
    } else {
        e = new_expr(P, E_GLOBAL);
    }
    e->str = adup(P, name, (int)strlen(name));
    e->slen = (int)strlen(name);
    return e;
}

static Expr* parse_table(Parser* P)
{
    Expr* t = new_expr(P, E_TABLE);
    int cap = 0, capk = 0, nk = 0;
    expect(P, '{');
    while (P->tk != '}') {
        Expr *k = NULL, *v;
        if (P->tk == '[') {
            next(P);
            k = parse_expr(P, 0);
            expect(P, ']');
            expect(P, '=');
            v = parse_expr(P, 0);
        } else if (P->tk == TK_NAME && lookahead(P) == '=') {
            k = new_expr(P, E_STR);
            k->str = P->tstr;
            k->slen = P->tlen;
            next(P);
            next(P);
            v = parse_expr(P, 0);
        } else {
            v = parse_expr(P, 0);
        }
        t->list = (Expr**)grow_list(P, (void**)t->list, t->n, &cap);
        t->keys = (Expr**)grow_list(P, (void**)t->keys, nk, &capk);
        t->list[t->n++] = v;
        t->keys[nk++] = k;
        if (!test_next(P, ',') && !test_next(P, ';')) break;
    }
    expect(P, '}');
    return t;
}

static Expr** parse_args(Parser* P, int* n)
{
    Expr** list = NULL;
    int cap = 0;
    *n = 0;
    if (P->tk == TK_STR) {
        Expr* e = new_expr(P, E_STR);
        e->str = P->tstr;
        e->slen = P->tlen;
        next(P);
        list = (Expr**)grow_list(P, (void**)list, *n, &cap);
        list[(*n)++] = e;
        return list;
    }
    if (P->tk == '{') {
        list = (Expr**)grow_list(P, (void**)list, *n, &cap);
        list[(*n)++] = parse_table(P);
        return list;
    }
    expect(P, '(');
    if (P->tk != ')') {
        do {
            list = (Expr**)grow_list(P, (void**)list, *n, &cap);
            list[(*n)++] = parse_expr(P, 0);
        } while (test_next(P, ','));
    }
    expect(P, ')');
    return list;
}

static Expr* parse_primary(Parser* P)
{
    if (P->tk == TK_NAME) {
        Expr* e = name_expr(P, P->tstr);
        next(P);
        return e;
    }
    if (P->tk == '(') {
        Expr* e;
        int line = P->tline;
        next(P);
        e = new_expr(P, E_PAREN);
        e->line = line;
        e->a = parse_expr(P, 0);
        expect(P, ')');
        return e;
    }
    perr(P, "unexpected symbol near %s", tkname(P->tk));
    return NULL;
}

static Expr* parse_suffixed(Parser* P)
{
    Expr* e = parse_primary(P);
    for (;;) {
        if (P->tk == '.') {
            Expr* x = new_expr(P, E_INDEX);
            Expr* k;
            next(P);
            if (P->tk != TK_NAME) perr(P, "expected name after dot near %s", tkname(P->tk));
            k = new_expr(P, E_STR);
            k->str = P->tstr;
            k->slen = P->tlen;
            next(P);
            x->a = e;
            x->b = k;
            e = x;
        } else if (P->tk == '[') {
            Expr* x = new_expr(P, E_INDEX);
            next(P);
            x->a = e;
            x->b = parse_expr(P, 0);
            expect(P, ']');
            e = x;
        } else if (P->tk == ':') {
            Expr* x;
            if (lookahead(P) != TK_NAME) break;
            x = new_expr(P, E_METH);
            next(P);
            x->a = e;
            x->str = P->tstr;
            x->slen = P->tlen;
            next(P);
            x->list = parse_args(P, &x->n);
            e = x;
        } else if (P->tk == '(' || P->tk == TK_STR || P->tk == '{') {
            Expr* x = new_expr(P, E_CALL);
            x->a = e;
            x->list = parse_args(P, &x->n);
            e = x;
        } else {
            break;
        }
    }
    return e;
}

static Expr* parse_simple(Parser* P)
{
    Expr* e;
    switch (P->tk) {
    case TK_NUM:
        e = new_expr(P, E_NUM);
        e->num = P->tnum;
        next(P);
        return e;
    case TK_STR:
        e = new_expr(P, E_STR);
        e->str = P->tstr;
        e->slen = P->tlen;
        next(P);
        return e;
    case TK_NIL: next(P); return new_expr(P, E_NIL);
    case TK_TRUE: next(P); return new_expr(P, E_TRUE);
    case TK_FALSE: next(P); return new_expr(P, E_FALSE);
    case TK_DOTS:
        if (!P->fs->is_vararg) perr(P, "cannot use ... outside a vararg function", NULL);
        next(P);
        return new_expr(P, E_VARARG);
    case '{':
        return parse_table(P);
    case TK_FUNCTION:
    {
        int line = P->tline;
        next(P);
        return parse_funcbody(P, 0, line, "anonymous");
    }
    case TK_IF:
    {
        Expr* x = new_expr(P, E_IFX);
        Expr* cur = x;
        next(P);
        x->a = parse_expr(P, 0);
        expect(P, TK_THEN);
        x->b = parse_expr(P, 0);
        while (P->tk == TK_ELSEIF) {
            Expr* y = new_expr(P, E_IFX);
            next(P);
            y->a = parse_expr(P, 0);
            expect(P, TK_THEN);
            y->b = parse_expr(P, 0);
            cur->c = y;
            cur = y;
        }
        expect(P, TK_ELSE);
        cur->c = parse_expr(P, 0);
        return x;
    }
    default:
        return parse_suffixed(P);
    }
}

static int binop_of(int tk, int* lp, int* rp)
{
    switch (tk) {
    case TK_OR: *lp = 1; *rp = 1; return E_OR;
    case TK_AND: *lp = 2; *rp = 2; return E_AND;
    case '<': *lp = 3; *rp = 3; return OP_LT;
    case '>': *lp = 3; *rp = 3; return OP_GT;
    case TK_LE: *lp = 3; *rp = 3; return OP_LE;
    case TK_GE: *lp = 3; *rp = 3; return OP_GE;
    case TK_NE: *lp = 3; *rp = 3; return OP_NE;
    case TK_EQ: *lp = 3; *rp = 3; return OP_EQ;
    case TK_CONCAT: *lp = 9; *rp = 8; return OP_CONCAT;
    case '+': *lp = 10; *rp = 10; return OP_ADD;
    case '-': *lp = 10; *rp = 10; return OP_SUB;
    case '*': *lp = 11; *rp = 11; return OP_MUL;
    case '/': *lp = 11; *rp = 11; return OP_DIV;
    case TK_IDIV: *lp = 11; *rp = 11; return OP_IDIV;
    case '%': *lp = 11; *rp = 11; return OP_MOD;
    case '^': *lp = 14; *rp = 13; return OP_POW;
    default: return -1;
    }
}

static Expr* parse_expr(Parser* P, int limit)
{
    Expr* e;
    int lp, rp, op;
    if (++P->nest > 180) perr(P, "expression is nested too deeply", NULL);
    if (P->tk == TK_NOT || P->tk == '-' || P->tk == '#') {
        int t = P->tk;
        e = new_expr(P, E_UN);
        next(P);
        e->op = t == TK_NOT ? OP_NOT : (t == '-' ? OP_NEG : OP_LEN);
        e->a = parse_expr(P, 12);
        if (e->op == OP_NEG && e->a->kind == E_NUM) {
            e->a->num = -e->a->num;
            e = e->a;
        }
    } else {
        e = parse_simple(P);
    }
    while (P->tk == TK_DCOLON) {
        next(P);
        skip_type(P);
    }
    while ((op = binop_of(P->tk, &lp, &rp)) >= 0 && lp > limit) {
        Expr* x;
        int line = P->tline;
        next(P);
        if (op == E_AND || op == E_OR) {
            x = new_expr(P, op);
        } else {
            x = new_expr(P, E_BIN);
            x->op = op;
        }
        x->line = line;
        x->a = e;
        x->b = parse_expr(P, rp);
        e = x;
    }
    P->nest--;
    return e;
}

static void block_add(Parser* P, Block* b, Stat* s, int* cap)
{
    b->list = (Stat**)grow_list(P, (void**)b->list, b->n, cap);
    b->list[b->n++] = s;
}

static int block_follow(int tk)
{
    return tk == TK_ELSE || tk == TK_ELSEIF || tk == TK_END || tk == TK_EOF || tk == TK_UNTIL;
}

static Expr* parse_funcbody(Parser* P, int is_method, int line, const char* name)
{
    FuncState* fs = (FuncState*)amalloc(P, sizeof(FuncState));
    Expr* e = new_expr(P, E_FUNC);
    int cap = 0;
    e->line = line;
    fs->parent = P->fs;
    fs->name = adup(P, name, (int)strlen(name));
    fs->line = line;
    P->fs = fs;
    if (P->tk == '<') skip_balanced(P, '<', '>');
    expect(P, '(');
    if (is_method) {
        LocalInfo* l = new_local(P, "self");
        fs->params = (LocalInfo**)grow_list(P, (void**)fs->params, fs->nparams, &cap);
        fs->params[fs->nparams++] = l;
        activate(P, l);
    }
    if (P->tk != ')') {
        do {
            if (P->tk == TK_DOTS) {
                next(P);
                fs->is_vararg = 1;
                if (P->tk == ':') {
                    next(P);
                    skip_type(P);
                }
                break;
            }
            if (P->tk != TK_NAME) perr(P, "expected parameter name near %s", tkname(P->tk));
            {
                LocalInfo* l = new_local(P, P->tstr);
                next(P);
                if (P->tk == ':') {
                    next(P);
                    skip_type(P);
                }
                fs->params = (LocalInfo**)grow_list(P, (void**)fs->params, fs->nparams, &cap);
                fs->params[fs->nparams++] = l;
                activate(P, l);
            }
        } while (test_next(P, ','));
    }
    expect(P, ')');
    if (P->tk == ':') {
        next(P);
        if (P->tk == '(') skip_balanced(P, '(', ')');
        else skip_type(P);
        while (P->tk == '|' || P->tk == '&') {
            next(P);
            skip_simple_type(P);
        }
    }
    fs->body = parse_block(P);
    expect(P, TK_END);
    P->fs = fs->parent;
    e->fn = fs;
    return e;
}

static int compound_op(int tk)
{
    switch (tk) {
    case TK_ADDEQ: return OP_ADD;
    case TK_SUBEQ: return OP_SUB;
    case TK_MULEQ: return OP_MUL;
    case TK_DIVEQ: return OP_DIV;
    case TK_IDIVEQ: return OP_IDIV;
    case TK_MODEQ: return OP_MOD;
    case TK_POWEQ: return OP_POW;
    case TK_CATEQ: return OP_CONCAT;
    default: return -1;
    }
}

static Stat* parse_stat(Parser* P, int* is_last);

static Block* parse_block_scoped(Parser* P, int keep_scope)
{
    Block* b = (Block*)amalloc(P, sizeof(Block));
    int cap = 0, save = P->fs->nactive, saves = P->fs->nslots, last = 0;
    while (!block_follow(P->tk) && !last) {
        Stat* s;
        if (P->tk == ';') {
            next(P);
            continue;
        }
        s = parse_stat(P, &last);
        if (s) block_add(P, b, s, &cap);
        while (P->tk == ';') next(P);
    }
    if (!keep_scope) {
        P->fs->nactive = save;
        P->fs->nslots = saves;
    }
    return b;
}

static Block* parse_block(Parser* P)
{
    return parse_block_scoped(P, 0);
}

static Stat* parse_stat(Parser* P, int* is_last)
{
    Stat* s;
    int line = P->tline;
    if (++P->nest > 180) perr(P, "code is nested too deeply", NULL);
    switch (P->tk) {
    case TK_IF:
    {
        int capb = 0, capc = 0;
        s = new_stat(P, S_IF);
        next(P);
        s->conds = (Expr**)grow_list(P, (void**)s->conds, 0, &capc);
        s->conds[0] = parse_expr(P, 0);
        expect(P, TK_THEN);
        s->blocks = NULL;
        {
            Block** bl = NULL;
            int nb = 0;
            bl = (Block**)grow_list(P, (void**)bl, nb, &capb);
            bl[nb++] = parse_block(P);
            while (P->tk == TK_ELSEIF) {
                next(P);
                s->conds = (Expr**)grow_list(P, (void**)s->conds, nb, &capc);
                s->conds[nb] = parse_expr(P, 0);
                expect(P, TK_THEN);
                bl = (Block**)grow_list(P, (void**)bl, nb, &capb);
                bl[nb++] = parse_block(P);
            }
            s->nexprs = nb;
            if (P->tk == TK_ELSE) {
                next(P);
                bl = (Block**)grow_list(P, (void**)bl, nb, &capb);
                bl[nb++] = parse_block(P);
            }
            s->nblocks = nb;
            s->blocks = (Block*)amalloc(P, sizeof(Block) * (size_t)(nb ? nb : 1));
            {
                int i;
                for (i = 0; i < nb; i++) s->blocks[i] = *bl[i];
            }
        }
        expect(P, TK_END);
        break;
    }
    case TK_WHILE:
        s = new_stat(P, S_WHILE);
        next(P);
        s->conds = (Expr**)amalloc(P, sizeof(Expr*));
        s->conds[0] = parse_expr(P, 0);
        expect(P, TK_DO);
        s->blocks = parse_block(P);
        s->nblocks = 1;
        expect(P, TK_END);
        break;
    case TK_DO:
        s = new_stat(P, S_DO);
        next(P);
        s->blocks = parse_block(P);
        s->nblocks = 1;
        expect(P, TK_END);
        break;
    case TK_REPEAT:
    {
        int save = P->fs->nactive, saves = P->fs->nslots;
        s = new_stat(P, S_REPEAT);
        next(P);
        s->blocks = parse_block_scoped(P, 1);
        s->nblocks = 1;
        expect(P, TK_UNTIL);
        s->conds = (Expr**)amalloc(P, sizeof(Expr*));
        s->conds[0] = parse_expr(P, 0);
        P->fs->nactive = save;
        P->fs->nslots = saves;
        break;
    }
    case TK_FOR:
    {
        char* n1;
        next(P);
        if (P->tk != TK_NAME) perr(P, "expected loop variable near %s", tkname(P->tk));
        n1 = P->tstr;
        next(P);
        if (P->tk == ':') {
            next(P);
            skip_type(P);
        }
        if (P->tk == '=') {
            int save = P->fs->nactive, saves = P->fs->nslots;
            LocalInfo *h0, *h1, *h2, *v;
            s = new_stat(P, S_NFOR);
            next(P);
            s->exprs = (Expr**)amalloc(P, sizeof(Expr*) * 3);
            s->exprs[0] = parse_expr(P, 0);
            expect(P, ',');
            s->exprs[1] = parse_expr(P, 0);
            s->nexprs = 2;
            if (test_next(P, ',')) {
                s->exprs[2] = parse_expr(P, 0);
                s->nexprs = 3;
            }
            expect(P, TK_DO);
            h0 = new_local(P, "(for)");
            h1 = new_local(P, "(for)");
            h2 = new_local(P, "(for)");
            activate(P, h0);
            activate(P, h1);
            activate(P, h2);
            v = new_local(P, n1);
            activate(P, v);
            s->hidden = h0->slot;
            s->locals = (LocalInfo**)amalloc(P, sizeof(LocalInfo*));
            s->locals[0] = v;
            s->nlocals = 1;
            s->blocks = parse_block(P);
            s->nblocks = 1;
            expect(P, TK_END);
            P->fs->nactive = save;
            P->fs->nslots = saves;
        } else {
            int save = P->fs->nactive, saves = P->fs->nslots, capl = 0, cape = 0, i;
            LocalInfo* h[3];
            s = new_stat(P, S_GFOR);
            s->locals = (LocalInfo**)grow_list(P, (void**)s->locals, s->nlocals, &capl);
            s->locals[s->nlocals++] = new_local(P, n1);
            while (test_next(P, ',')) {
                if (P->tk != TK_NAME) perr(P, "expected loop variable near %s", tkname(P->tk));
                s->locals = (LocalInfo**)grow_list(P, (void**)s->locals, s->nlocals, &capl);
                s->locals[s->nlocals++] = new_local(P, P->tstr);
                next(P);
                if (P->tk == ':') {
                    next(P);
                    skip_type(P);
                }
            }
            expect(P, TK_IN);
            do {
                s->exprs = (Expr**)grow_list(P, (void**)s->exprs, s->nexprs, &cape);
                s->exprs[s->nexprs++] = parse_expr(P, 0);
            } while (test_next(P, ','));
            expect(P, TK_DO);
            for (i = 0; i < 3; i++) {
                h[i] = new_local(P, "(for)");
                activate(P, h[i]);
            }
            s->hidden = h[0]->slot;
            for (i = 0; i < s->nlocals; i++) activate(P, s->locals[i]);
            s->blocks = parse_block(P);
            s->nblocks = 1;
            expect(P, TK_END);
            P->fs->nactive = save;
            P->fs->nslots = saves;
        }
        break;
    }
    case TK_FUNCTION:
    {
        Expr* target;
        Expr* fn;
        int is_method = 0;
        char namebuf[128];
        next(P);
        if (P->tk != TK_NAME) perr(P, "expected function name near %s", tkname(P->tk));
        snprintf(namebuf, sizeof(namebuf), "%s", P->tstr);
        target = name_expr(P, P->tstr);
        next(P);
        while (P->tk == '.' || P->tk == ':') {
            int colon = P->tk == ':';
            Expr* x = new_expr(P, E_INDEX);
            Expr* k = new_expr(P, E_STR);
            next(P);
            if (P->tk != TK_NAME) perr(P, "expected name near %s", tkname(P->tk));
            k->str = P->tstr;
            k->slen = P->tlen;
            snprintf(namebuf, sizeof(namebuf), "%s", P->tstr);
            next(P);
            x->a = target;
            x->b = k;
            target = x;
            if (colon) {
                is_method = 1;
                break;
            }
        }
        fn = parse_funcbody(P, is_method, line, namebuf);
        s = new_stat(P, S_ASSIGN);
        s->targets = (Expr**)amalloc(P, sizeof(Expr*));
        s->targets[0] = target;
        s->ntargets = 1;
        s->exprs = (Expr**)amalloc(P, sizeof(Expr*));
        s->exprs[0] = fn;
        s->nexprs = 1;
        break;
    }
    case TK_LOCAL:
        next(P);
        if (test_next(P, TK_FUNCTION)) {
            LocalInfo* l;
            if (P->tk != TK_NAME) perr(P, "expected function name near %s", tkname(P->tk));
            s = new_stat(P, S_LOCALFUNC);
            l = new_local(P, P->tstr);
            next(P);
            activate(P, l);
            s->locals = (LocalInfo**)amalloc(P, sizeof(LocalInfo*));
            s->locals[0] = l;
            s->nlocals = 1;
            s->exprs = (Expr**)amalloc(P, sizeof(Expr*));
            s->exprs[0] = parse_funcbody(P, 0, line, l->name);
            s->nexprs = 1;
        } else {
            int capl = 0, cape = 0, i;
            s = new_stat(P, S_LOCAL);
            do {
                if (P->tk != TK_NAME) perr(P, "expected local name near %s", tkname(P->tk));
                s->locals = (LocalInfo**)grow_list(P, (void**)s->locals, s->nlocals, &capl);
                s->locals[s->nlocals++] = new_local(P, P->tstr);
                next(P);
                if (P->tk == '<') skip_balanced(P, '<', '>');
                if (P->tk == ':') {
                    next(P);
                    skip_type(P);
                }
            } while (test_next(P, ','));
            if (test_next(P, '=')) {
                do {
                    s->exprs = (Expr**)grow_list(P, (void**)s->exprs, s->nexprs, &cape);
                    s->exprs[s->nexprs++] = parse_expr(P, 0);
                } while (test_next(P, ','));
            }
            for (i = 0; i < s->nlocals; i++) activate(P, s->locals[i]);
        }
        break;
    case TK_RETURN:
    {
        int cap = 0;
        s = new_stat(P, S_RETURN);
        next(P);
        if (!block_follow(P->tk) && P->tk != ';') {
            do {
                s->exprs = (Expr**)grow_list(P, (void**)s->exprs, s->nexprs, &cap);
                s->exprs[s->nexprs++] = parse_expr(P, 0);
            } while (test_next(P, ','));
        }
        *is_last = 1;
        break;
    }
    case TK_BREAK:
        next(P);
        s = new_stat(P, S_BREAK);
        break;
    default:
        if (is_name(P, "continue")) {
            int la = lookahead(P);
            if (block_follow(la) || la == ';' || la == TK_NAME || la == TK_LOCAL || la == TK_RETURN || la == TK_IF || la == TK_FOR || la == TK_WHILE || la == TK_DO || la == TK_FUNCTION || la == TK_REPEAT || la == TK_BREAK) {
                if (la != '=' && la != '.' && la != '(' && la != ':' && la != '[') {
                    next(P);
                    s = new_stat(P, S_CONTINUE);
                    break;
                }
            }
        }
        if ((is_name(P, "type") || is_name(P, "export")) && (lookahead(P) == TK_NAME)) {
            if (is_name(P, "export")) {
                next(P);
                if (!is_name(P, "type")) perr(P, "expected type near %s", tkname(P->tk));
            }
            next(P);
            next(P);
            if (P->tk == '<') skip_balanced(P, '<', '>');
            expect(P, '=');
            skip_type(P);
            P->nest--;
            return NULL;
        }
        {
            Expr* e = parse_suffixed(P);
            int cop = compound_op(P->tk);
            if (P->tk == '=' || P->tk == ',') {
                int capt = 0, cape = 0;
                s = new_stat(P, S_ASSIGN);
                s->line = line;
                s->targets = (Expr**)grow_list(P, (void**)s->targets, 0, &capt);
                s->targets[s->ntargets++] = e;
                while (test_next(P, ',')) {
                    s->targets = (Expr**)grow_list(P, (void**)s->targets, s->ntargets, &capt);
                    s->targets[s->ntargets++] = parse_suffixed(P);
                }
                expect(P, '=');
                do {
                    s->exprs = (Expr**)grow_list(P, (void**)s->exprs, s->nexprs, &cape);
                    s->exprs[s->nexprs++] = parse_expr(P, 0);
                } while (test_next(P, ','));
                {
                    int i;
                    for (i = 0; i < s->ntargets; i++) {
                        int k = s->targets[i]->kind;
                        if (k != E_LOCAL && k != E_UPVAL && k != E_GLOBAL && k != E_INDEX) perr(P, "cannot assign to this expression", NULL);
                    }
                }
            } else if (cop >= 0) {
                s = new_stat(P, S_COMPOUND);
                s->line = line;
                next(P);
                s->op = cop;
                s->targets = (Expr**)amalloc(P, sizeof(Expr*));
                s->targets[0] = e;
                s->ntargets = 1;
                s->exprs = (Expr**)amalloc(P, sizeof(Expr*));
                s->exprs[0] = parse_expr(P, 0);
                s->nexprs = 1;
                if (e->kind != E_LOCAL && e->kind != E_UPVAL && e->kind != E_GLOBAL && e->kind != E_INDEX) perr(P, "cannot assign to this expression", NULL);
            } else {
                if (e->kind != E_CALL && e->kind != E_METH) perr(P, "syntax error near %s", tkname(P->tk));
                s = new_stat(P, S_CALL);
                s->line = line;
                s->exprs = (Expr**)amalloc(P, sizeof(Expr*));
                s->exprs[0] = e;
                s->nexprs = 1;
            }
        }
        break;
    }
    s->line = line;
    P->nest--;
    return s;
}

typedef struct Gen {
    Parser* P;
    FuncState* fs;
    LProto* p;
    int line;
} Gen;

static void gen_block(Gen* G, Block* b);
static void gen_expr(Gen* G, Expr* e, int want);

static void emit_word(Gen* G, int w)
{
    LProto* p = G->p;
    if (p->ncode >= p->capcode) {
        int nc = p->capcode ? p->capcode * 2 : 64;
        int* ncode = (int*)realloc(p->code, sizeof(int) * (size_t)nc);
        int* nl;
        if (!ncode) perr(G->P, "out of memory", NULL);
        p->code = ncode;
        nl = (int*)realloc(p->lines, sizeof(int) * (size_t)nc);
        if (!nl) perr(G->P, "out of memory", NULL);
        p->lines = nl;
        p->capcode = nc;
    }
    p->code[p->ncode] = w;
    p->lines[p->ncode] = G->line;
    p->ncode++;
}

static void depth(Gen* G, int d)
{
    G->fs->depth += d;
    if (G->fs->depth > G->fs->maxdepth) G->fs->maxdepth = G->fs->depth;
    if (G->fs->depth < 0) G->fs->depth = 0;
}

static void op0(Gen* G, int op, int d)
{
    emit_word(G, op);
    depth(G, d);
}

static void op1(Gen* G, int op, int a, int d)
{
    emit_word(G, op);
    emit_word(G, a);
    depth(G, d);
}

static void op2(Gen* G, int op, int a, int b, int d)
{
    emit_word(G, op);
    emit_word(G, a);
    emit_word(G, b);
    depth(G, d);
}

static void op3(Gen* G, int op, int a, int b, int c, int d)
{
    emit_word(G, op);
    emit_word(G, a);
    emit_word(G, b);
    emit_word(G, c);
    depth(G, d);
}

static int here(Gen* G)
{
    return G->p->ncode;
}

static int emit_jump(Gen* G, int op, int d)
{
    emit_word(G, op);
    emit_word(G, -1);
    depth(G, d);
    return G->p->ncode - 1;
}

static void patch(Gen* G, int at, int target)
{
    G->p->code[at] = target;
}

static int add_k(Gen* G, Value v)
{
    LProto* p = G->p;
    int i;
    for (i = 0; i < p->nk; i++) {
        if (p->k[i].t == v.t) {
            if (v.t == LT_NUM && p->k[i].u.n == v.u.n && !(v.u.n == 0 && 1.0 / v.u.n != 1.0 / p->k[i].u.n)) return i;
            if (v.t == LT_STR && p->k[i].u.o == v.u.o) return i;
        }
    }
    if (p->nk >= p->capk) {
        int nc = p->capk ? p->capk * 2 : 16;
        Value* nk = (Value*)realloc(p->k, sizeof(Value) * (size_t)nc);
        if (!nk) perr(G->P, "out of memory", NULL);
        p->k = nk;
        p->capk = nc;
    }
    p->k[p->nk] = v;
    return p->nk++;
}

static int k_str(Gen* G, const char* s, int n)
{
    LStr* str = lstr_new(G->P->vm, s, n);
    if (!str) perr(G->P, "out of memory", NULL);
    return add_k(G, lv_obj(LT_STR, str));
}

static int is_multi(Expr* e)
{
    return e->kind == E_CALL || e->kind == E_METH || e->kind == E_VARARG;
}

static void gen_call(Gen* G, Expr* e, int nres)
{
    int base = G->fs->depth, i, nargs;
    if (e->kind == E_METH) {
        gen_expr(G, e->a, 1);
        G->line = e->line;
        op1(G, OP_SELF, k_str(G, e->str, e->slen), 1);
        nargs = 1;
    } else {
        gen_expr(G, e->a, 1);
        nargs = 0;
    }
    for (i = 0; i < e->n; i++) {
        if (i == e->n - 1 && is_multi(e->list[i])) {
            gen_expr(G, e->list[i], -1);
            nargs = -1;
        } else {
            gen_expr(G, e->list[i], 1);
            nargs++;
        }
    }
    G->line = e->line;
    op3(G, OP_CALL, base, nargs, nres, 0);
    G->fs->depth = base + (nres > 0 ? nres : 0);
    if (G->fs->depth > G->fs->maxdepth) G->fs->maxdepth = G->fs->depth;
}

static void gen_explist(Gen* G, Expr** list, int n, int want)
{
    int i;
    if (want == -1) {
        for (i = 0; i < n; i++) gen_expr(G, list[i], i == n - 1 ? -1 : 1);
        return;
    }
    for (i = 0; i < n; i++) {
        if (i == n - 1) {
            int need = want - i;
            if (need < 0) need = 0;
            if (is_multi(list[i])) {
                gen_expr(G, list[i], need);
                return;
            }
            gen_expr(G, list[i], 1);
            if (need == 0) op1(G, OP_POP, 1, -1);
            return;
        }
        gen_expr(G, list[i], 1);
        if (i >= want) op1(G, OP_POP, 1, -1);
    }
    for (i = n; i < want; i++) op0(G, OP_NIL, 1);
}

static void gen_explist_exact(Gen* G, Expr** list, int n, int want)
{
    int i, have = 0;
    for (i = 0; i < n; i++) {
        if (i == n - 1 && is_multi(list[i])) {
            int need = want - have;
            if (need < 0) need = 0;
            gen_expr(G, list[i], need);
            have += need;
            break;
        }
        gen_expr(G, list[i], 1);
        if (have >= want) op1(G, OP_POP, 1, -1);
        else have++;
    }
    for (; have < want; have++) op0(G, OP_NIL, 1);
}

static void build_proto(Gen* G, FuncState* fs);

static void gen_expr(Gen* G, Expr* e, int want)
{
    int line_save = G->line;
    G->line = e->line ? e->line : G->line;
    switch (e->kind) {
    case E_NIL: op0(G, OP_NIL, 1); break;
    case E_TRUE: op0(G, OP_TRUE, 1); break;
    case E_FALSE: op0(G, OP_FALSE, 1); break;
    case E_NUM: op1(G, OP_K, add_k(G, lv_num(e->num)), 1); break;
    case E_STR: op1(G, OP_K, k_str(G, e->str, e->slen), 1); break;
    case E_VARARG:
        op1(G, OP_VARARG, want, want > 0 ? want : 0);
        G->line = line_save;
        return;
    case E_FUNC:
        build_proto(G, e->fn);
        op1(G, OP_CLOSURE, G->p->np - 1, 1);
        break;
    case E_TABLE:
    {
        int i, ai = 1, tpos = G->fs->depth;
        op0(G, OP_NEWTAB, 1);
        for (i = 0; i < e->n; i++) {
            if (e->keys[i]) {
                if (e->keys[i]->kind == E_STR) {
                    gen_expr(G, e->list[i], 1);
                    op2(G, OP_SETFAT, tpos, k_str(G, e->keys[i]->str, e->keys[i]->slen), -1);
                } else {
                    gen_expr(G, e->keys[i], 1);
                    gen_expr(G, e->list[i], 1);
                    op2(G, OP_SETTAT, tpos, tpos + 1, -1);
                    op1(G, OP_POP, 1, -1);
                }
            } else if (i == e->n - 1 && is_multi(e->list[i])) {
                gen_expr(G, e->list[i], -1);
                op2(G, OP_SETLISTM, tpos, ai, 0);
                G->fs->depth = tpos + 1;
            } else {
                gen_expr(G, e->list[i], 1);
                op1(G, OP_SETI, ai++, -1);
            }
        }
        break;
    }
    case E_BIN:
        gen_expr(G, e->a, 1);
        gen_expr(G, e->b, 1);
        G->line = e->line;
        op0(G, e->op, -1);
        break;
    case E_UN:
        gen_expr(G, e->a, 1);
        G->line = e->line;
        op0(G, e->op, 0);
        break;
    case E_AND:
    case E_OR:
    {
        int j;
        gen_expr(G, e->a, 1);
        j = emit_jump(G, e->kind == E_AND ? OP_AND : OP_OR, -1);
        gen_expr(G, e->b, 1);
        patch(G, j, here(G));
        break;
    }
    case E_LOCAL:
        op1(G, e->loc->captured ? OP_GETC : OP_GETL, e->loc->slot, 1);
        break;
    case E_UPVAL:
        op1(G, OP_GETU, e->up, 1);
        break;
    case E_GLOBAL:
        op1(G, OP_GETG, k_str(G, e->str, e->slen), 1);
        break;
    case E_INDEX:
        gen_expr(G, e->a, 1);
        G->line = e->line;
        if (e->b->kind == E_STR) {
            op1(G, OP_GETF, k_str(G, e->b->str, e->b->slen), 0);
        } else {
            gen_expr(G, e->b, 1);
            G->line = e->line;
            op0(G, OP_GETT, -1);
        }
        break;
    case E_CALL:
    case E_METH:
        gen_call(G, e, want < 0 ? -1 : want);
        G->line = line_save;
        return;
    case E_PAREN:
        gen_expr(G, e->a, 1);
        break;
    case E_IFX:
    {
        int jf, je, d;
        gen_expr(G, e->a, 1);
        jf = emit_jump(G, OP_JF, -1);
        d = G->fs->depth;
        gen_expr(G, e->b, 1);
        je = emit_jump(G, OP_JMP, 0);
        patch(G, jf, here(G));
        G->fs->depth = d;
        gen_expr(G, e->c, 1);
        patch(G, je, here(G));
        break;
    }
    default:
        perr(G->P, "internal compiler error", NULL);
    }
    if (want == 0) op1(G, OP_POP, 1, -1);
    else if (want > 1 && e->kind != E_VARARG) {
        int i;
        for (i = 1; i < want; i++) op0(G, OP_NIL, 1);
    }
    G->line = line_save;
}

static void store_local(Gen* G, LocalInfo* l, int fresh)
{
    if (l->captured) op1(G, fresh ? OP_NEWCV : OP_SETC, l->slot, -1);
    else op1(G, OP_SETL, l->slot, -1);
}

static void loop_push(Gen* G, Loop* L)
{
    memset(L, 0, sizeof(*L));
    L->prev = G->fs->loop;
    G->fs->loop = L;
}

static void loop_add(Gen* G, int** list, int* n, int at)
{
    int* nl = (int*)amalloc(G->P, sizeof(int) * (size_t)(*n + 1));
    if (*n) memcpy(nl, *list, sizeof(int) * (size_t)*n);
    nl[(*n)++] = at;
    *list = nl;
}

static void loop_pop(Gen* G, Loop* L, int cont, int brk)
{
    int i;
    for (i = 0; i < L->nbreaks; i++) patch(G, L->breaks[i], brk);
    for (i = 0; i < L->nconts; i++) patch(G, L->conts[i], cont);
    G->fs->loop = L->prev;
}

static void gen_store_target(Gen* G, Expr* t, int objpos)
{
    switch (t->kind) {
    case E_LOCAL: store_local(G, t->loc, 0); break;
    case E_UPVAL: op1(G, OP_SETU, t->up, -1); break;
    case E_GLOBAL: op1(G, OP_SETG, k_str(G, t->str, t->slen), -1); break;
    case E_INDEX:
        if (t->b->kind == E_STR) op2(G, OP_SETFAT, objpos, k_str(G, t->b->str, t->b->slen), -1);
        else op2(G, OP_SETTAT, objpos, objpos + 1, -1);
        break;
    default: break;
    }
}

static void gen_stat(Gen* G, Stat* s)
{
    int i;
    G->line = s->line;
    switch (s->kind) {
    case S_LOCAL:
        gen_explist_exact(G, s->exprs, s->nexprs, s->nlocals);
        for (i = s->nlocals - 1; i >= 0; i--) store_local(G, s->locals[i], 1);
        break;
    case S_LOCALFUNC:
        if (s->locals[0]->captured) op1(G, OP_NEWC, s->locals[0]->slot, 0);
        gen_expr(G, s->exprs[0], 1);
        store_local(G, s->locals[0], 0);
        break;
    case S_ASSIGN:
    {
        int pos[64], base = G->fs->depth;
        if (s->ntargets > 64) perr(G->P, "too many assignment targets", NULL);
        for (i = 0; i < s->ntargets; i++) {
            Expr* t = s->targets[i];
            pos[i] = -1;
            if (t->kind == E_INDEX) {
                pos[i] = G->fs->depth;
                gen_expr(G, t->a, 1);
                if (t->b->kind != E_STR) gen_expr(G, t->b, 1);
            }
        }
        gen_explist_exact(G, s->exprs, s->nexprs, s->ntargets);
        G->line = s->line;
        for (i = s->ntargets - 1; i >= 0; i--) gen_store_target(G, s->targets[i], pos[i]);
        if (G->fs->depth > base) op1(G, OP_POP, G->fs->depth - base, base - G->fs->depth);
        break;
    }
    case S_COMPOUND:
    {
        Expr* t = s->targets[0];
        int base = G->fs->depth;
        if (t->kind == E_INDEX) {
            gen_expr(G, t->a, 1);
            if (t->b->kind == E_STR) {
                op1(G, OP_DUPN, 1, 1);
                op1(G, OP_GETF, k_str(G, t->b->str, t->b->slen), 0);
            } else {
                gen_expr(G, t->b, 1);
                op1(G, OP_DUPN, 2, 2);
                op0(G, OP_GETT, -1);
            }
        } else {
            gen_expr(G, t, 1);
        }
        gen_expr(G, s->exprs[0], 1);
        G->line = s->line;
        op0(G, s->op, -1);
        gen_store_target(G, t, base);
        if (G->fs->depth > base) op1(G, OP_POP, G->fs->depth - base, base - G->fs->depth);
        break;
    }
    case S_CALL:
        gen_expr(G, s->exprs[0], 0);
        break;
    case S_DO:
        gen_block(G, s->blocks);
        break;
    case S_WHILE:
    {
        Loop L;
        int start = here(G), jf;
        loop_push(G, &L);
        gen_expr(G, s->conds[0], 1);
        jf = emit_jump(G, OP_JF, -1);
        gen_block(G, s->blocks);
        op1(G, OP_JMP, start, 0);
        patch(G, jf, here(G));
        loop_pop(G, &L, start, here(G));
        break;
    }
    case S_REPEAT:
    {
        Loop L;
        int start = here(G), cont;
        loop_push(G, &L);
        gen_block(G, s->blocks);
        cont = here(G);
        gen_expr(G, s->conds[0], 1);
        op1(G, OP_JF, start, -1);
        loop_pop(G, &L, cont, here(G));
        break;
    }
    case S_IF:
    {
        int ends[256], nends = 0, jf;
        for (i = 0; i < s->nexprs; i++) {
            gen_expr(G, s->conds[i], 1);
            jf = emit_jump(G, OP_JF, -1);
            gen_block(G, &s->blocks[i]);
            if (i < s->nblocks - 1) {
                if (nends >= 256) perr(G->P, "too many elseif branches", NULL);
                ends[nends++] = emit_jump(G, OP_JMP, 0);
            }
            patch(G, jf, here(G));
        }
        if (s->nblocks > s->nexprs) gen_block(G, &s->blocks[s->nblocks - 1]);
        for (i = 0; i < nends; i++) patch(G, ends[i], here(G));
        break;
    }
    case S_NFOR:
    {
        Loop L;
        int h = s->hidden, prep, body, cont;
        gen_expr(G, s->exprs[0], 1);
        op1(G, OP_SETL, h, -1);
        gen_expr(G, s->exprs[1], 1);
        op1(G, OP_SETL, h + 1, -1);
        if (s->nexprs > 2) gen_expr(G, s->exprs[2], 1);
        else op1(G, OP_K, add_k(G, lv_num(1)), 1);
        op1(G, OP_SETL, h + 2, -1);
        G->line = s->line;
        prep = here(G) + 2;
        op2(G, OP_FORPREP, h, -1, 0);
        body = here(G);
        loop_push(G, &L);
        op1(G, OP_GETL, h, 1);
        store_local(G, s->locals[0], 1);
        gen_block(G, s->blocks);
        cont = here(G);
        G->line = s->line;
        op2(G, OP_FORLOOP, h, body, 0);
        patch(G, prep, here(G));
        loop_pop(G, &L, cont, here(G));
        break;
    }
    case S_GFOR:
    {
        Loop L;
        int h = s->hidden, start, test;
        gen_explist_exact(G, s->exprs, s->nexprs, 3);
        op1(G, OP_SETL, h + 2, -1);
        op1(G, OP_SETL, h + 1, -1);
        op1(G, OP_SETL, h, -1);
        G->line = s->line;
        op1(G, OP_TFORPREP, h, 0);
        start = here(G);
        loop_push(G, &L);
        {
            int b = G->fs->depth;
            op1(G, OP_GETL, h, 1);
            op1(G, OP_GETL, h + 1, 1);
            op1(G, OP_GETL, h + 2, 1);
            op3(G, OP_CALL, b, 2, s->nlocals, 0);
            G->fs->depth = b + s->nlocals;
            if (G->fs->depth > G->fs->maxdepth) G->fs->maxdepth = G->fs->depth;
            test = here(G) + 3;
            op3(G, OP_TFORTEST, h, s->nlocals, -1, 0);
            for (i = s->nlocals - 1; i >= 0; i--) store_local(G, s->locals[i], 1);
        }
        gen_block(G, s->blocks);
        op1(G, OP_JMP, start, 0);
        patch(G, test, here(G));
        loop_pop(G, &L, start, here(G));
        break;
    }
    case S_RETURN:
    {
        int base = G->fs->depth;
        if (s->nexprs == 1 && !is_multi(s->exprs[0])) {
            gen_expr(G, s->exprs[0], 1);
            op2(G, OP_RET, base, 1, 0);
        } else {
            gen_explist(G, s->exprs, s->nexprs, -1);
            G->line = s->line;
            op2(G, OP_RET, base, (s->nexprs > 0 && is_multi(s->exprs[s->nexprs - 1])) ? -1 : s->nexprs, 0);
        }
        G->fs->depth = base;
        break;
    }
    case S_BREAK:
        if (!G->fs->loop) perr(G->P, "break outside a loop", NULL);
        loop_add(G, &G->fs->loop->breaks, &G->fs->loop->nbreaks, emit_jump(G, OP_JMP, 0));
        break;
    case S_CONTINUE:
        if (!G->fs->loop) perr(G->P, "continue outside a loop", NULL);
        loop_add(G, &G->fs->loop->conts, &G->fs->loop->nconts, emit_jump(G, OP_JMP, 0));
        break;
    default:
        break;
    }
}

static void gen_block(Gen* G, Block* b)
{
    int i;
    for (i = 0; i < b->n; i++) {
        gen_stat(G, b->list[i]);
        G->fs->depth = 0;
    }
}

static LProto* proto_new(Parser* P)
{
    LProto* p = (LProto*)lgc_alloc(P->vm, sizeof(LProto), GO_PROTO);
    if (!p) perr(P, "out of memory", NULL);
    if (P->nprotos >= P->capprotos) {
        int nc = P->capprotos ? P->capprotos * 2 : 16;
        LProto** np = (LProto**)realloc(P->protos, sizeof(LProto*) * (size_t)nc);
        if (!np) perr(P, "out of memory", NULL);
        P->protos = np;
        P->capprotos = nc;
    }
    P->protos[P->nprotos++] = p;
    return p;
}

static void build_proto(Gen* G, FuncState* fs)
{
    Gen sub;
    LProto* p = proto_new(G->P);
    LProto* parent = G->p;
    int i;
    if (parent) {
        if (parent->np >= parent->capp) {
            int nc = parent->capp ? parent->capp * 2 : 4;
            LProto** np = (LProto**)realloc(parent->p, sizeof(LProto*) * (size_t)nc);
            if (!np) perr(G->P, "out of memory", NULL);
            parent->p = np;
            parent->capp = nc;
        }
        parent->p[parent->np++] = p;
    }
    sub.P = G->P;
    sub.fs = fs;
    sub.p = p;
    sub.line = fs->line;
    fs->proto = p;
    p->nparams = fs->nparams;
    p->is_vararg = fs->is_vararg;
    p->name = lstr_c(G->P->vm, fs->name ? fs->name : "function");
    p->chunk = lstr_c(G->P->vm, G->P->chunk);
    for (i = 0; i < fs->nparams; i++)
        if (fs->params[i]->captured) op1(&sub, OP_BOXP, fs->params[i]->slot, 0);
    gen_block(&sub, fs->body);
    op2(&sub, OP_RET, 0, 0, 0);
    p->nslots = fs->maxslots;
    p->maxstack = fs->maxdepth + 4;
    p->nup = fs->nups;
    if (fs->nups) {
        p->up_instack = (int*)malloc(sizeof(int) * (size_t)fs->nups);
        p->up_index = (int*)malloc(sizeof(int) * (size_t)fs->nups);
        if (!p->up_instack || !p->up_index) perr(G->P, "out of memory", NULL);
        for (i = 0; i < fs->nups; i++) {
            p->up_instack[i] = fs->ups[i].instack;
            p->up_index[i] = fs->ups[i].index;
        }
    }
}

LProto* lcompile(lvm* vm, const char* src, size_t len, const char* chunkname, char* err, size_t errsz)
{
    Parser* P = (Parser*)calloc(1, sizeof(Parser));
    FuncState* top;
    Gen G;
    LProto* result;
    Arena* a;
    if (!P) {
        snprintf(err, errsz, "out of memory");
        return NULL;
    }
    P->vm = vm;
    P->src = src;
    P->len = len;
    P->line = 1;
    P->err = err;
    P->errsz = errsz;
    P->chunk = chunkname;
    if (len >= 3 && (unsigned char)src[0] == 0xEF && (unsigned char)src[1] == 0xBB && (unsigned char)src[2] == 0xBF) P->pos = 3;
    if (setjmp(P->jb) == 0) {
        top = (FuncState*)amalloc(P, sizeof(FuncState));
        top->is_vararg = 1;
        top->name = adup(P, "main", 4);
        top->line = 1;
        P->fs = top;
        next(P);
        top->body = parse_block(P);
        if (P->tk != TK_EOF) perr(P, "expected end of file near %s", tkname(P->tk));
        memset(&G, 0, sizeof(G));
        G.P = P;
        G.fs = NULL;
        G.p = NULL;
        build_proto(&G, top);
        P->result = top->proto;
    }
    result = P->result;
    while ((a = P->arena)) {
        P->arena = a->next;
        free(a->mem);
        free(a);
    }
    free(P->protos);
    free(P);
    return result;
}

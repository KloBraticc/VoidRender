#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "voidrender.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
static double now_s(void)
{
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}
#else
#include <time.h>
static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
#endif

#define W 1280
#define H 720

static int write_ppm(const char* path, const unsigned int* px, int w, int h)
{
    FILE* f = fopen(path, "wb");
    int i;
    if (!f) return 0;
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    for (i = 0; i < w * h; i++) {
        unsigned char rgb[3];
        rgb[0] = (unsigned char)((px[i] >> 16) & 255);
        rgb[1] = (unsigned char)((px[i] >> 8) & 255);
        rgb[2] = (unsigned char)(px[i] & 255);
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
    return 1;
}

static void step_for(vr_scene* s, double seconds, double dt)
{
    double t = 0;
    while (t < seconds - 1e-9) {
        vr_step(s, dt);
        t += dt;
    }
}

static int find_character(vr_scene* s, float* cx, float* cy)
{
    int x, y, n = 0;
    double sx = 0, sy = 0;
    for (y = 0; y < H; y += 6)
        for (x = 0; x < W; x += 6)
            if (vr_pointer(s, 1, (float)x, (float)y, W, H) == 1) {
                sx += x;
                sy += y;
                n++;
            }
    if (!n) return 0;
    *cx = (float)(sx / n);
    *cy = (float)(sy / n);
    return 1;
}

int main(int argc, char** argv)
{
    const char* place;
    const char* out = "vrtest.ppm";
    const char* obj = NULL;
    const char* png = NULL;
    vr_scene* s;
    unsigned int *buf, *buf2;
    double t0, t1, total = 0, best = 1e9;
    int i, frames = 60, diff = 0;
    char path2[1024];
    float cx, cy;
    if (argc < 2) {
        fprintf(stderr, "usage: vrtest place.rbxl [out.ppm] [avatar.obj texture.png]\n");
        return 2;
    }
    place = argv[1];
    if (argc > 2) out = argv[2];
    if (argc > 4) {
        obj = argv[3];
        png = argv[4];
    }
    t0 = now_s();
    s = vr_open(place);
    t1 = now_s();
    if (!s) {
        fprintf(stderr, "open failed: %s\n", vr_last_error());
        return 1;
    }
    printf("open: %.1f ms\n", (t1 - t0) * 1000.0);
    if (obj) {
        if (!vr_load_avatar_obj(s, obj, png)) printf("avatar load failed: %s\n", vr_last_error());
        else printf("avatar loaded\n");
    }
    buf = (unsigned int*)malloc((size_t)W * H * 4);
    buf2 = (unsigned int*)malloc((size_t)W * H * 4);
    if (!buf || !buf2) return 1;
    t0 = now_s();
    step_for(s, 3.0, 1.0 / 60.0);
    t1 = now_s();
    printf("step 3 s of simulation: %.1f ms\n", (t1 - t0) * 1000.0);
    vr_render(s, buf, W, H, W * 4);
    for (i = 0; i < frames; i++) {
        double a = now_s(), d;
        if (!vr_render(s, buf, W, H, W * 4)) {
            fprintf(stderr, "render failed: %s\n", vr_last_error());
            return 1;
        }
        d = (now_s() - a) * 1000.0;
        total += d;
        if (d < best) best = d;
    }
    printf("render %dx%d: avg %.2f ms, best %.2f ms over %d frames\n", W, H, total / frames, best, frames);
    if (!write_ppm(out, buf, W, H)) fprintf(stderr, "could not write %s\n", out);
    step_for(s, 1.0, 1.0 / 60.0);
    vr_render(s, buf2, W, H, W * 4);
    for (i = 0; i < W * H; i++)
        if (buf[i] != buf2[i]) diff++;
    printf("pixels changed after 1 more second: %d\n", diff);
    snprintf(path2, sizeof(path2), "%s.t4.ppm", out);
    write_ppm(path2, buf2, W, H);
    if (find_character(s, &cx, &cy)) {
        int r;
        printf("character on screen near %.0f %.0f\n", cx, cy);
        r = vr_pointer(s, 0, cx, cy, W, H);
        printf("pointer down over character: %d\n", r);
        for (i = 1; i <= 30; i++) {
            vr_pointer(s, 1, cx + (float)i * 6.0f, cy - (float)i * 4.0f, W, H);
            vr_step(s, 1.0 / 60.0);
        }
        vr_render(s, buf2, W, H, W * 4);
        snprintf(path2, sizeof(path2), "%s.drag.ppm", out);
        write_ppm(path2, buf2, W, H);
        printf("pointer up: %d\n", vr_pointer(s, 2, cx + 180.0f, cy - 120.0f, W, H));
        step_for(s, 0.25, 1.0 / 60.0);
        vr_render(s, buf2, W, H, W * 4);
        snprintf(path2, sizeof(path2), "%s.fall.ppm", out);
        write_ppm(path2, buf2, W, H);
        step_for(s, 3.0, 1.0 / 144.0);
        vr_render(s, buf2, W, H, W * 4);
        snprintf(path2, sizeof(path2), "%s.land.ppm", out);
        write_ppm(path2, buf2, W, H);
        if (find_character(s, &cx, &cy)) printf("character after landing near %.0f %.0f\n", cx, cy);
        else printf("character not visible after landing\n");
    } else {
        printf("character not found on screen\n");
    }
    printf("bad input checks: %d %d %d %s\n", vr_render(s, NULL, W, H, W * 4), vr_render(NULL, buf, W, H, W * 4), vr_pointer(s, 7, 0, 0, W, H), vr_open("missing.rbxl") == NULL ? "ok" : "fail");
    vr_close(s);
    free(buf);
    free(buf2);
    return 0;
}

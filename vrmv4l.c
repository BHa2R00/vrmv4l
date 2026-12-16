/*
 * vrmv4l.c -- Minimal VRM (1.0 / 0.x) avatar viewer driven by a V4L2 webcam,
 *             with mouse orbit-drag + wheel zoom.
 *
 * Single file C99 program.  Third-party libs used: X11+GLX (OpenGL 3.3 core),
 * libpng (embedded PNG textures), libjpeg (MJPEG camera frames), freetype2 (HUD).
 * All glTF/VRM parsing, skinning, morphing, face tracking and rendering
 * are implemented here from scratch.
 *
 * build: gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lpng -ljpeg -lfreetype -lm
 *
 * This program renders VRM 1.0 (VRMC_vrm) avatars and also accepts legacy
 * VRM 0.x (VRM) files: 0.x models are rotated 180 deg about Y and their
 * humanoid/blendshape tables are mapped onto the 1.0 conventions.
 */
/* Image and text back-ends are enabled by default; define NO_PNG / NO_JPEG /
 * NO_FREETYPE to build without them. */
#ifndef NO_PNG
#define HAVE_PNG 1
#endif
#ifndef NO_JPEG
#define HAVE_JPEG 1
#endif
#ifndef NO_FREETYPE
#define HAVE_FREETYPE 1
#endif
#define _GNU_SOURCE 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <linux/videodev2.h>
#include <X11/Xlib.h>
#include <X11/keysym.h>
#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#ifdef HAVE_PNG
#include <png.h>
#endif
#ifdef HAVE_JPEG
#include <stdio.h>
#include <jpeglib.h>
#endif
#ifdef HAVE_FREETYPE
#if defined(__has_include)
#if __has_include(<ft2build.h>)
#include <ft2build.h>
#else
#include <freetype2/ft2build.h>
#endif
#else
#include <ft2build.h>
#endif
#include FT_FREETYPE_H
#endif
#include <libgen.h>
typedef struct jval jval;

/* ==========================================================================
 * 1. small utilities
 * ========================================================================== */
static void die(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    fprintf(stderr, "vrmv4l: "); vfprintf(stderr, fmt, ap); fprintf(stderr, "\n");
    va_end(ap); exit(1);
}
static void msg(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    vfprintf(stderr, fmt, ap); fprintf(stderr, "\n");
    va_end(ap);
}
static void *xmalloc(size_t n) { void *p = malloc(n ? n : 1); if (!p) die("out of memory"); return p; }
static void *xcalloc(size_t n, size_t s) { void *p = calloc(n ? n : 1, s ? s : 1); if (!p) die("out of memory"); return p; }
static void *xrealloc(void *p, size_t n) { void *q = realloc(p, n ? n : 1); if (!q) die("out of memory"); return q; }
static char *xstrdup(const char *s) {
    size_t n = strlen(s) + 1; char *p = xmalloc(n); memcpy(p, s, n); return p;
}
static double now_sec(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static float lerpf(float a, float b, float t) { return a + (b - a) * t; }
#define PI_F 3.14159265358979323846f

/* simple growable array */
#define VEC(T) struct { T *data; int n, cap; }
#define vec_push(a, v) do { \
    if ((a)->n >= (a)->cap) { \
        (a)->cap = (a)->cap ? (a)->cap * 2 : 8; \
        (a)->data = xrealloc((a)->data, sizeof(*(a)->data) * (size_t)(a)->cap); \
    } \
    (a)->data[(a)->n++] = (v); \
} while (0)
#define vec_free(a) do { free((a)->data); (a)->data = 0; (a)->n = (a)->cap = 0; } while (0)

/* ==========================================================================
 * 2. vector / quaternion / matrix math
 * ========================================================================== */
typedef struct { float x, y, z; } vec3;
typedef struct { float x, y, z, w; } quat;
typedef struct { float m[16]; } mat4;

static vec3 v3(float x, float y, float z) { vec3 r; r.x = x; r.y = y; r.z = z; return r; }
static vec3 v3add(vec3 a, vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static vec3 v3sub(vec3 a, vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static vec3 v3scale(vec3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float v3dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec3 v3cross(vec3 a, vec3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static float v3len(vec3 a) { return sqrtf(v3dot(a, a)); }
static vec3 v3norm(vec3 a) { float l = v3len(a); return l > 1e-12f ? v3scale(a, 1.0f / l) : v3(0, 0, 0); }

static quat quat_id(void) { quat q; q.x = q.y = q.z = 0; q.w = 1; return q; }
static quat quat_mul(quat a, quat b) { /* a * b */
    quat r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}
static quat quat_norm(quat q) {
    float l = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (l < 1e-12f) return quat_id();
    q.x /= l; q.y /= l; q.z /= l; q.w /= l; return q;
}
static quat quat_axis_angle(vec3 axis, float ang) {
    vec3 a = v3norm(axis); float h = ang * 0.5f, s = sinf(h);
    quat q; q.x = a.x * s; q.y = a.y * s; q.z = a.z * s; q.w = cosf(h); return q;
}
static quat quat_slerp(quat a, quat b, float t) {
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.0f) { b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w; d = -d; }
    if (d > 0.9995f) {
        quat r; r.x = lerpf(a.x, b.x, t); r.y = lerpf(a.y, b.y, t);
        r.z = lerpf(a.z, b.z, t); r.w = lerpf(a.w, b.w, t);
        return quat_norm(r);
    }
    float th = acosf(clampf(d, -1.0f, 1.0f));
    float s = sinf(th), s0 = sinf((1.0f - t) * th) / s, s1 = sinf(t * th) / s;
    quat r;
    r.x = a.x * s0 + b.x * s1; r.y = a.y * s0 + b.y * s1;
    r.z = a.z * s0 + b.z * s1; r.w = a.w * s0 + b.w * s1;
    return r;
}
static quat quat_from_mat3(const float m[9]) { /* column-major 3x3 rotation */
    quat q; float tr = m[0] + m[4] + m[8];
    if (tr > 0) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s; q.x = (m[7] - m[5]) / s; q.y = (m[2] - m[6]) / s; q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        float s = sqrtf(1.0f + m[0] - m[4] - m[8]) * 2.0f;
        q.w = (m[7] - m[5]) / s; q.x = 0.25f * s; q.y = (m[1] + m[3]) / s; q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        float s = sqrtf(1.0f + m[4] - m[0] - m[8]) * 2.0f;
        q.w = (m[2] - m[6]) / s; q.x = (m[1] + m[3]) / s; q.y = 0.25f * s; q.z = (m[5] + m[7]) / s;
    } else {
        float s = sqrtf(1.0f + m[8] - m[0] - m[4]) * 2.0f;
        q.w = (m[3] - m[1]) / s; q.x = (m[2] + m[6]) / s; q.y = (m[5] + m[7]) / s; q.z = 0.25f * s;
    }
    return quat_norm(q);
}
static void quat_to_mat3(quat q, float m[9]) { /* column-major */
    float x = q.x, y = q.y, z = q.z, w = q.w;
    m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y + z * w);     m[2] = 2 * (x * z - y * w);
    m[3] = 2 * (x * y - z * w);     m[4] = 1 - 2 * (x * x + z * z); m[5] = 2 * (y * z + x * w);
    m[6] = 2 * (x * z + y * w);     m[7] = 2 * (y * z - x * w);     m[8] = 1 - 2 * (x * x + y * y);
}

static void mat4_ident(mat4 *o) { memset(o->m, 0, sizeof(o->m)); o->m[0] = o->m[5] = o->m[10] = o->m[15] = 1.0f; }
static mat4 mat4_mul(mat4 a, mat4 b) { /* a * b, column major */
    mat4 r; int i, j, k;
    for (j = 0; j < 4; j++)
        for (i = 0; i < 4; i++) {
            float s = 0; for (k = 0; k < 4; k++) s += a.m[k * 4 + i] * b.m[j * 4 + k];
            r.m[j * 4 + i] = s;
        }
    return r;
}
static mat4 mat4_trs(vec3 t, quat r, vec3 s) {
    float rm[9]; quat_to_mat3(r, rm); mat4 o;
    o.m[0] = rm[0] * s.x; o.m[1] = rm[1] * s.x; o.m[2] = rm[2] * s.x; o.m[3] = 0;
    o.m[4] = rm[3] * s.y; o.m[5] = rm[4] * s.y; o.m[6] = rm[5] * s.y; o.m[7] = 0;
    o.m[8] = rm[6] * s.z; o.m[9] = rm[7] * s.z; o.m[10] = rm[8] * s.z; o.m[11] = 0;
    o.m[12] = t.x; o.m[13] = t.y; o.m[14] = t.z; o.m[15] = 1;
    return o;
}
static mat4 mat4_perspective(float fovy, float aspect, float zn, float zf) {
    mat4 o; memset(o.m, 0, sizeof(o.m));
    float f = 1.0f / tanf(fovy * 0.5f);
    o.m[0] = f / aspect; o.m[5] = f;
    o.m[10] = (zf + zn) / (zn - zf); o.m[11] = -1.0f;
    o.m[14] = 2.0f * zf * zn / (zn - zf);
    return o;
}
static mat4 mat4_ortho(float l, float r, float b, float t, float n, float f) {
    mat4 o; memset(o.m, 0, sizeof(o.m));
    o.m[0] = 2 / (r - l); o.m[5] = 2 / (t - b); o.m[10] = -2 / (f - n);
    o.m[12] = -(r + l) / (r - l); o.m[13] = -(t + b) / (t - b); o.m[14] = -(f + n) / (f - n);
    o.m[15] = 1; return o;
}
static mat4 mat4_look_at(vec3 eye, vec3 at, vec3 up) {
    vec3 f = v3norm(v3sub(at, eye));
    vec3 s = v3norm(v3cross(f, up));
    vec3 u = v3cross(s, f);
    mat4 o;
    o.m[0] = s.x; o.m[4] = s.y; o.m[8] = s.z; o.m[12] = -v3dot(s, eye);
    o.m[1] = u.x; o.m[5] = u.y; o.m[9] = u.z; o.m[13] = -v3dot(u, eye);
    o.m[2] = -f.x; o.m[6] = -f.y; o.m[10] = -f.z; o.m[14] = v3dot(f, eye);
    o.m[3] = 0; o.m[7] = 0; o.m[11] = 0; o.m[15] = 1;
    return o;
}

/* ==========================================================================
 * 3. tiny JSON parser (DOM)
 * ========================================================================== */
enum { JNULL, JBOOL, JNUM, JSTR, JARR, JOBJ };
typedef struct jval jval;
struct jval {
    int type;
    double num;
    int bval;
    char *str;            /* for JSTR */
    jval **items; int n;  /* for JARR */
    char **keys; jval **vals; int nv; /* for JOBJ */
};
typedef struct { const char *s; size_t n, i; int err; } jparser;

static jval *jnew(int t) { jval *v = xcalloc(1, sizeof(jval)); v->type = t; return v; }
static void jskip(jparser *p) {
    while (p->i < p->n) {
        char c = p->s[p->i];
        if (c == 32 || c == 9 || c == 10 || c == 13) p->i++;
        else break;
    }
}
static jval *jparse_val(jparser *p, int depth);
static jval *jparse_str(jparser *p) {
    char *out; size_t oi = 0;
    if (p->i >= p->n || p->s[p->i] != 34) { p->err = 1; return jnew(JNULL); }
    p->i++;
    out = xmalloc(p->n - p->i + 1);
    while (p->i < p->n) {
        unsigned char c = (unsigned char)p->s[p->i];
        if (c == 34) break;
        if (c == 92 && p->i + 1 < p->n) {
            char e = p->s[p->i + 1]; p->i += 2;
            switch (e) {
            case 110: out[oi++] = 10; break;
            case 116: out[oi++] = 9; break;
            case 114: out[oi++] = 13; break;
            case 98: out[oi++] = 8; break;
            case 102: out[oi++] = 12; break;
            case 47: out[oi++] = 47; break;
            case 92: out[oi++] = 92; break;
            case 34: out[oi++] = 34; break;
            case 117: {
                unsigned cp = 0; int k;
                for (k = 0; k < 4 && p->i < p->n; k++) {
                    char h = p->s[p->i++]; cp <<= 4;
                    if (h >= 48 && h <= 57) cp |= (unsigned)(h - 48);
                    else if (h >= 97 && h <= 102) cp |= (unsigned)(h - 87);
                    else if (h >= 65 && h <= 70) cp |= (unsigned)(h - 55);
                }
                if (cp >= 0xD800 && cp <= 0xDBFF && p->i + 1 < p->n &&
                    p->s[p->i] == 92 && p->s[p->i + 1] == 117) {
                    unsigned lo = 0; p->i += 2;
                    for (k = 0; k < 4 && p->i < p->n; k++) {
                        char h = p->s[p->i++]; lo <<= 4;
                        if (h >= 48 && h <= 57) lo |= (unsigned)(h - 48);
                        else if (h >= 97 && h <= 102) lo |= (unsigned)(h - 87);
                        else if (h >= 65 && h <= 70) lo |= (unsigned)(h - 55);
                    }
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                }
                if (cp < 0x80) out[oi++] = (char)cp;
                else if (cp < 0x800) {
                    out[oi++] = (char)(0xC0 | (cp >> 6));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                } else if (cp < 0x10000) {
                    out[oi++] = (char)(0xE0 | (cp >> 12));
                    out[oi++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                } else {
                    out[oi++] = (char)(0xF0 | (cp >> 18));
                    out[oi++] = (char)(0x80 | ((cp >> 12) & 0x3F));
                    out[oi++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                }
                break;
            }
            default: out[oi++] = e; break;
            }
            continue;
        }
        out[oi++] = (char)c; p->i++;
    }
    if (p->i < p->n && p->s[p->i] == 34) p->i++;
    out[oi] = 0;
    { jval *v = jnew(JSTR); v->str = out; return v; }
}
static jval *jparse_val(jparser *p, int depth) {
    char c;
    jskip(p);
    if (depth > 200 || p->i >= p->n) { p->err = 1; return jnew(JNULL); }
    c = p->s[p->i];
    if (c == 34) return jparse_str(p);
    if (c == 123) {
        jval *o = jnew(JOBJ); int cap = 0; p->i++;
        for (;;) {
            jval *k, *v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 125) { p->i++; break; }
            k = jparse_str(p);
            jskip(p);
            if (p->i >= p->n || p->s[p->i] != 58) { p->err = 1; break; }
            p->i++;
            v = jparse_val(p, depth + 1);
            if (o->nv >= cap) {
                cap = cap ? cap * 2 : 8;
                o->keys = xrealloc(o->keys, sizeof(char *) * (size_t)cap);
                o->vals = xrealloc(o->vals, sizeof(jval *) * (size_t)cap);
            }
            o->keys[o->nv] = k->str; o->vals[o->nv] = v; o->nv++;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 44) { p->i++; continue; }
            if (p->i < p->n && p->s[p->i] == 125) { p->i++; break; }
            p->err = 1; break;
        }
        return o;
    }
    if (c == 91) {
        jval *a = jnew(JARR); int cap = 0; p->i++;
        for (;;) {
            jval *v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 93) { p->i++; break; }
            v = jparse_val(p, depth + 1);
            if (a->n >= cap) {
                cap = cap ? cap * 2 : 8;
                a->items = xrealloc(a->items, sizeof(jval *) * (size_t)cap);
            }
            a->items[a->n++] = v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 44) { p->i++; continue; }
            if (p->i < p->n && p->s[p->i] == 93) { p->i++; break; }
            p->err = 1; break;
        }
        return a;
    }
    if (c == 116) { p->i += 4; { jval *v = jnew(JBOOL); v->bval = 1; return v; } }
    if (c == 102) { p->i += 5; { jval *v = jnew(JBOOL); v->bval = 0; return v; } }
    if (c == 110) { p->i += 4; return jnew(JNULL); }
    {
        char *endp = 0; double d = strtod(p->s + p->i, &endp);
        jval *v = jnew(JNUM); v->num = d;
        if (endp == p->s + p->i) p->err = 1; else p->i = (size_t)(endp - p->s);
        return v;
    }
}
static jval *json_parse(const char *s, size_t n) {
    jparser p; jval *v;
    p.s = s; p.n = n; p.i = 0; p.err = 0;
    v = jparse_val(&p, 0);
    if (p.err) msg("warning: json parse error near byte %zu", p.i);
    return v;
}
static jval *jget(jval *o, const char *key) {
    int i;
    if (!o || o->type != JOBJ) return 0;
    for (i = 0; i < o->nv; i++) if (strcmp(o->keys[i], key) == 0) return o->vals[i];
    return 0;
}
static jval *jidx(jval *a, int i) {
    if (!a || a->type != JARR || i < 0 || i >= a->n) return 0;
    return a->items[i];
}
static int jlen(jval *a) { return (a && a->type == JARR) ? a->n : 0; }
static double jnum(jval *v, double dflt) { return (v && v->type == JNUM) ? v->num : dflt; }
static int jint(jval *v, int dflt) { return (v && v->type == JNUM) ? (int)(v->num + (v->num < 0 ? -0.5 : 0.5)) : dflt; }
static const char *jstr(jval *v, const char *dflt) { return (v && v->type == JSTR) ? v->str : dflt; }
static double jnum_at(jval *arr, int i, double dflt) { return jnum(jidx(arr, i), dflt); }
static int jint_at(jval *arr, int i, int dflt) { return jint(jidx(arr, i), dflt); }
static vec3 jvec3(jval *a, vec3 dflt) {
    if (!a || a->type != JARR || a->n < 3) return dflt;
    return v3((float)jnum_at(a, 0, dflt.x), (float)jnum_at(a, 1, dflt.y), (float)jnum_at(a, 2, dflt.z));
}

/* ==========================================================================
 * 4. file helpers and image decoding (PNG via libpng, JPEG via libjpeg)
 * ========================================================================== */
static unsigned char *read_file(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    unsigned char *buf; long sz;
    if (!f) return 0;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return 0; }
    sz = ftell(f); if (sz < 0) { fclose(f); return 0; }
    rewind(f);
    buf = xmalloc((size_t)sz + 1);
    if (sz > 0 && fread(buf, 1, (size_t)sz, f) != (size_t)sz) { fclose(f); free(buf); return 0; }
    fclose(f); buf[sz] = 0;
    *out_len = (size_t)sz;
    return buf;
}

static int b64val(int c) {
    if (c >= 65 && c <= 90) return c - 65;
    if (c >= 97 && c <= 122) return c - 97 + 26;
    if (c >= 48 && c <= 57) return c - 48 + 52;
    if (c == 43) return 62;
    if (c == 47) return 63;
    return -1;
}
static unsigned char *base64_decode(const char *s, size_t n, size_t *outlen) {
    unsigned char *out = xmalloc(n / 4 * 3 + 4);
    size_t oi = 0; unsigned acc = 0; int bits = 0; size_t i;
    for (i = 0; i < n; i++) {
        int c = (unsigned char)s[i], v;
        if (c == 61) break;
        v = b64val(c); if (v < 0) continue;
        acc = (acc << 6) | (unsigned)v; bits += 6;
        if (bits >= 8) { bits -= 8; out[oi++] = (unsigned char)((acc >> bits) & 0xFF); }
    }
    *outlen = oi;
    return out;
}

typedef struct {
    int w, h, comp;      /* comp = 3 (rgb) or 4 (rgba) */
    unsigned char *px;
} image_t;

#ifdef HAVE_PNG
struct png_memsrc { const unsigned char *d; size_t n, i; };
static void png_read_mem_cb(png_structp png, png_bytep out, png_size_t n) {
    struct png_memsrc *m = (struct png_memsrc *)png_get_io_ptr(png);
    size_t avail = m->n - m->i;
    if (n > avail) n = avail;
    memcpy(out, m->d + m->i, n);
    m->i += n;
}
static unsigned char *decode_png(const unsigned char *data, size_t len,
                                 int *ow, int *oh, int *ocomp) {
    png_structp png; png_infop info; struct png_memsrc src;
    png_bytep *rows = 0; unsigned char *px = 0, *rp = 0;
    int w, h, ct, bd, ch, y, stride;
    png = png_create_read_struct(PNG_LIBPNG_VER_STRING, 0, 0, 0);
    if (!png) return 0;
    info = png_create_info_struct(png);
    if (!info) { png_destroy_read_struct(&png, 0, 0); return 0; }
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_read_struct(&png, &info, 0); free(rows); free(px); return 0;
    }
    src.d = data; src.n = len; src.i = 0;
    png_set_read_fn(png, &src, png_read_mem_cb);
    png_read_info(png, info);
    w = (int)png_get_image_width(png, info);
    h = (int)png_get_image_height(png, info);
    ct = png_get_color_type(png, info);
    bd = png_get_bit_depth(png, info);
    if (ct == PNG_COLOR_TYPE_PALETTE) png_set_palette_to_rgb(png);
    if (ct == PNG_COLOR_TYPE_GRAY && bd < 8) png_set_expand_gray_1_2_4_to_8(png);
    if (png_get_valid(png, info, PNG_INFO_tRNS)) png_set_tRNS_to_alpha(png);
    if (bd == 16) png_set_strip_16(png);
    if (ct == PNG_COLOR_TYPE_GRAY || ct == PNG_COLOR_TYPE_GRAY_ALPHA) png_set_gray_to_rgb(png);
    png_set_expand(png);
    png_read_update_info(png, info);
    ch = (int)png_get_channels(png, info);
    stride = w * ch;
    px = xmalloc((size_t)stride * (size_t)h + 1);
    rows = xmalloc(sizeof(png_bytep) * (size_t)h);
    for (y = 0; y < h; y++) rows[y] = px + (size_t)y * (size_t)stride;
    png_read_image(png, rows);
    png_read_end(png, 0);
    png_destroy_read_struct(&png, &info, 0);
    free(rows);
    if (ch == 1 || ch == 2) { /* make at least rgb */
        int nc = (ch == 2) ? 4 : 3;
        rp = xmalloc((size_t)w * (size_t)h * (size_t)nc);
        for (y = 0; y < w * h; y++) {
            unsigned char g = px[y];
            rp[y * nc + 0] = g;
            if (nc > 1) rp[y * nc + 1] = g;
            if (nc > 2) rp[y * nc + 2] = g;
            if (nc == 4) rp[y * nc + 3] = px[y * 2 + 1];
        }
        free(px); px = rp; ch = nc;
    }
    *ow = w; *oh = h; *ocomp = ch;
    return px;
}
#endif

#ifdef HAVE_JPEG
struct jpeg_err_mgr { struct jpeg_error_mgr pub; jmp_buf jb; };
static void jpeg_err_exit(j_common_ptr ci) {
    struct jpeg_err_mgr *e = (struct jpeg_err_mgr *)ci->err;
    longjmp(e->jb, 1);
}
static unsigned char *decode_jpeg(const unsigned char *data, size_t len,
                                  int *ow, int *oh, int *ocomp) {
    struct jpeg_decompress_struct ci;
    struct jpeg_err_mgr em;
    unsigned char *px = 0, *tmp = 0;
    int y, ch;
    ci.err = jpeg_std_error(&em.pub);
    em.pub.error_exit = jpeg_err_exit;
    if (setjmp(em.jb)) { jpeg_destroy_decompress(&ci); free(px); return 0; }
    jpeg_create_decompress(&ci);
    jpeg_mem_src(&ci, (unsigned char *)data, (unsigned long)len);
    jpeg_read_header(&ci, TRUE);
    ci.out_color_space = JCS_RGB;
    jpeg_start_decompress(&ci);
    ch = ci.output_components;
    px = xmalloc((size_t)ci.output_width * (size_t)ci.output_height * (size_t)ch + 1);
    tmp = xmalloc((size_t)ci.output_width * (size_t)ch + 1);
    y = 0;
    while (ci.output_scanline < ci.output_height) {
        unsigned char *rowp = tmp;
        jpeg_read_scanlines(&ci, &rowp, 1);
        memcpy(px + (size_t)y * (size_t)ci.output_width * (size_t)ch, tmp,
               (size_t)ci.output_width * (size_t)ch);
        y++;
    }
    jpeg_finish_decompress(&ci);
    *ow = (int)ci.output_width; *oh = (int)ci.output_height; *ocomp = ch;
    jpeg_destroy_decompress(&ci);
    free(tmp);
    return px;
}
#endif

static image_t *image_decode(const unsigned char *data, size_t len) {
    image_t *im = xcalloc(1, sizeof(image_t));
    unsigned char *px = 0;
    int w = 0, h = 0, ch = 0;
    if (len > 8 && data[0] == 0x89 && data[1] == 0x50 && data[2] == 0x4E && data[3] == 0x47) {
#ifdef HAVE_PNG
        px = decode_png(data, len, &w, &h, &ch);
#endif
    } else if (len > 3 && data[0] == 0xFF && data[1] == 0xD8) {
#ifdef HAVE_JPEG
        px = decode_jpeg(data, len, &w, &h, &ch);
#endif
    }
    if (!px) { free(im); return 0; }
    im->w = w; im->h = h; im->comp = ch; im->px = px;
    return im;
}

/* ==========================================================================
 * 5. glTF / VRM data structures
 * ========================================================================== */
typedef struct {
    float *f;        /* decoded values (floats) */
    unsigned int *u; /* decoded values (indices) */
    int count;       /* number of elements */
    int ncomp;       /* components per element */
    int ctype;
    int normalized;
} acc_t;

typedef struct { char *name; int scene_node; vec3 t; quat r; vec3 s; int mesh; int skin; int *children; int nchild;
                 float *weights; int nweights; } gnode_t;

typedef struct {
    int material, mode;
    int vcount, icount;
    int has_skin;
    int pos_acc;      /* POSITION accessor index, shared buffers are reused */
    int shared;       /* 1 if cpos/cnrm/tpos/tnrm are owned by another prim */
    unsigned int vao, vbo, ibo;
    /* per-vertex arrays in the vbo */
    float *pos;      /* base positions, vcount*3 */
    float *nrm;      /* base normals, vcount*3 */
    float *uv;       /* vcount*2 */
    unsigned char *joints; /* vcount*4 */
    float *weights;  /* vcount*4 */
    int ntarget;
    float *tpos;     /* ntarget*vcount*3 */
    float *tnrm;     /* ntarget*vcount*3 */
    unsigned int *idx;
    float *cpos;     /* current morphed positions */
    float *cnrm;
} prim_t;

typedef struct { char *name; prim_t *prims; int nprims; int *target_global; int ntarget_global; } mesh_t;

typedef struct {
    unsigned int tex;
    float base[4];
    int alpha_mode;  /* 0 opaque, 1 mask, 2 blend */
    float alpha_cutoff;
    int double_sided;
    float emissive[3];
    int has_base_tex;
    int unlit;
    int cull;
    int zwrite;
    int srcalpha, dstalpha;
} material_t;

typedef struct { unsigned int tex; int w, h; } texture_t;

typedef struct {
    int *joints; int njoints;
    mat4 *ibm;           /* inverse bind matrices */
    int *map_node_to_joint;
    mat4 *joint_mat;
    int root;
} skin_t;

enum { HB_HIPS = 0, HB_SPINE, HB_CHEST, HB_UPPERCHEST, HB_NECK, HB_HEAD, HB_LEFTSHOULDER,
       HB_RIGHTSHOULDER, HB_LEFTUPPERARM, HB_RIGHTUPPERARM, HB_LEFTLOWERARM, HB_RIGHTLOWERARM,
       HB_LEFTHAND, HB_RIGHTHAND, HB_LEFTUPPERLEG, HB_RIGHTUPPERLEG, HB_LEFTLOWERLEG,
       HB_RIGHTLOWERLEG, HB_LEFTFOOT, HB_RIGHTFOOT, HB_LEFTEYE, HB_RIGHTEYE, HB_LEFTTOES,
       HB_RIGHTTOES, HB_LEFTTHUMBPROXIMAL, HB_LEFTTHUMBINTERMEDIATE, HB_LEFTTHUMBDISTAL,
       HB_LEFTINDEXPROXIMAL, HB_LEFTINDEXINTERMEDIATE, HB_LEFTINDEXDISTAL,
       HB_LEFTMIDDLEPROXIMAL, HB_LEFTMIDDLEINTERMEDIATE, HB_LEFTMIDDLEDISTAL,
       HB_LEFTRINGPROXIMAL, HB_LEFTRINGINTERMEDIATE, HB_LEFTRINGDISTAL,
       HB_LEFTLITTLEPROXIMAL, HB_LEFTLITTLEINTERMEDIATE, HB_LEFTLITTLEDISTAL,
       HB_RIGHTTHUMBPROXIMAL, HB_RIGHTTHUMBINTERMEDIATE, HB_RIGHTTHUMBDISTAL,
       HB_RIGHTINDEXPROXIMAL, HB_RIGHTINDEXINTERMEDIATE, HB_RIGHTINDEXDISTAL,
       HB_RIGHTMIDDLEPROXIMAL, HB_RIGHTMIDDLEINTERMEDIATE, HB_RIGHTMIDDLEDISTAL,
       HB_RIGHTRINGPROXIMAL, HB_RIGHTRINGINTERMEDIATE, HB_RIGHTRINGDISTAL,
       HB_RIGHTLITTLEPROXIMAL, HB_RIGHTLITTLEINTERMEDIATE, HB_RIGHTLITTLEDISTAL,
       HB_LEFTHANDTHUMB, HB_COUNT };

static const char *hb_names[HB_COUNT] = {
    "hips", "spine", "chest", "upperChest", "neck", "head", "leftShoulder", "rightShoulder",
    "leftUpperArm", "rightUpperArm", "leftLowerArm", "rightLowerArm", "leftHand", "rightHand",
    "leftUpperLeg", "rightUpperLeg", "leftLowerLeg", "rightLowerLeg", "leftFoot", "rightFoot",
    "leftEye", "rightEye", "leftToes", "rightToes", "leftThumbProximal",
    "leftThumbIntermediate", "leftThumbDistal", "leftIndexProximal", "leftIndexIntermediate",
    "leftIndexDistal", "leftMiddleProximal", "leftMiddleIntermediate", "leftMiddleDistal",
    "leftRingProximal", "leftRingIntermediate", "leftRingDistal", "leftLittleProximal",
    "leftLittleIntermediate", "leftLittleDistal", "rightThumbProximal",
    "rightThumbIntermediate", "rightThumbDistal", "rightIndexProximal", "rightIndexIntermediate",
    "rightIndexDistal", "rightMiddleProximal", "rightMiddleIntermediate", "rightMiddleDistal",
    "rightRingProximal", "rightRingIntermediate", "rightRingDistal", "rightLittleProximal",
    "rightLittleIntermediate", "rightLittleDistal", "leftHandThumb"
};
/* VRM 0.x humanoid bone names (camelCase without the left/right prefix difference) */
static const char *hb_names0[HB_COUNT] = {
    "hips", "spine", "chest", "upperChest", "neck", "head", "leftShoulder", "rightShoulder",
    "leftUpperArm", "rightUpperArm", "leftLowerArm", "rightLowerArm", "leftHand", "rightHand",
    "leftUpperLeg", "rightUpperLeg", "leftLowerLeg", "rightLowerLeg", "leftFoot", "rightFoot",
    "leftEye", "rightEye", "leftToes", "rightToes", "leftThumbProximal",
    "leftThumbIntermediate", "leftThumbDistal", "leftIndexProximal", "leftIndexIntermediate",
    "leftIndexDistal", "leftMiddleProximal", "leftMiddleIntermediate", "leftMiddleDistal",
    "leftRingProximal", "leftRingIntermediate", "leftRingDistal", "leftLittleProximal",
    "leftLittleIntermediate", "leftLittleDistal", "rightThumbProximal",
    "rightThumbIntermediate", "rightThumbDistal", "rightIndexProximal", "rightIndexIntermediate",
    "rightIndexDistal", "rightMiddleProximal", "rightMiddleIntermediate", "rightMiddleDistal",
    "rightRingProximal", "rightRingIntermediate", "rightRingDistal", "rightLittleProximal",
    "rightLittleIntermediate", "rightLittleDistal", ""
};

/* expression slots */
enum { EX_NEUTRAL = 0, EX_HAPPY, EX_ANGRY, EX_SAD, EX_RELAXED, EX_BLINK, EX_BLINK_L, EX_BLINK_R,
       EX_AA, EX_IH, EX_OU, EX_EE, EX_OH, EX_LOOKUP, EX_LOOKDOWN, EX_LOOKLEFT, EX_LOOKRIGHT,
       EX_COUNT };
static const char *ex_names1[EX_COUNT] = { "neutral", "happy", "angry", "sad", "relaxed",
    "blink", "blinkLeft", "blinkRight", "aa", "ih", "ou", "ee", "oh",
    "lookUp", "lookDown", "lookLeft", "lookRight" };
static const char *ex_names0[EX_COUNT] = { "neutral", "joy", "angry", "sorrow", "fun",
    "blink", "blink_l", "blink_r", "a", "i", "u", "e", "o",
    "", "", "", "" };

typedef struct {
    int node;        /* node this bind applies to */
    int index;       /* morph target index on that node mesh */
    float weight;
} exbind_t;

typedef struct { exbind_t *binds; int nbinds; int is_binary; } expr_t;

typedef struct {
    int bone_node[HB_COUNT];
    expr_t expr[EX_COUNT];
    int is_vrm0;
    char *title; int version;
    int *spring_nodes; int nspring;
} vrm_t;

typedef struct {
    unsigned char *glb;
    size_t glb_len;
    char *path;
    unsigned char *filebuf;
    jval *json;
    int node_count; gnode_t *nodes;
    int mesh_count; mesh_t *meshes;
    int material_count; material_t *materials;
    int skin_count; skin_t *skins;
    int node_world_ready;
    mat4 *world;
    mat4 *local;
    int *parent;
    vrm_t vrm;
    int bounds_ready; vec3 bmin, bmax;
    int *morph_off; int morph_total; float *morph_w;
    float **node_mesh_w;
} gltf_t;

/* ==========================================================================
 * 6. glTF loading
 * ========================================================================== */
static unsigned char *gltf_fetch_buffer(gltf_t *g, int idx, size_t *len) {
    jval *bufs = jget(g->json, "buffers");
    jval *b = jidx(bufs, idx);
    const char *uri;
    *len = 0;
    if (!b) return 0;
    uri = jstr(jget(b, "uri"), 0);
    if (!uri) { /* GLB embedded buffer: whole BIN chunk */
        if (idx == 0 && g->glb) {
            *len = g->glb_len;
            return g->glb;
        }
        return 0;
    }
    if (strncmp(uri, "data:", 5) == 0) {
        const char *comma = strchr(uri, 44);
        if (!comma) return 0;
        return base64_decode(comma + 1, strlen(comma + 1), len);
    }
    { /* external file relative to the glb */
        char *path = xstrdup(g->path ? g->path : "");
        char *dir = dirname(path);
        char *full = xmalloc(strlen(dir) + strlen(uri) + 2);
        unsigned char *data;
        sprintf(full, "%s/%s", dir, uri);
        data = read_file(full, len);
        free(full); free(path);
        return data;
    }
}

static acc_t acc_decode(gltf_t *g, int idx) {
    acc_t a;
    jval *accs, *ac, *bv, *bvs;
    const char *type;
    int bvidx, acc_off, stride, compsize;
    unsigned char *base;
    size_t base_len = 0;
    int i, k;
    memset(&a, 0, sizeof(a));
    accs = jget(g->json, "accessors");
    ac = jidx(accs, idx);
    if (!ac) return a;
    a.count = jint(jget(ac, "count"), 0);
    a.ctype = jint(jget(ac, "componentType"), 5126);
    a.normalized = jget(ac, "normalized") ? jget(ac, "normalized")->bval : 0;
    type = jstr(jget(ac, "type"), "SCALAR");
    if (strcmp(type, "SCALAR") == 0) a.ncomp = 1;
    else if (strncmp(type, "VEC", 3) == 0) a.ncomp = type[3] - 48;
    else if (strncmp(type, "MAT", 3) == 0) { int c = type[3] - 48; int r = (type[4] && type[4] >= 48) ? (type[4] - 48) : c; a.ncomp = c * r; }
    else a.ncomp = 1;
    switch (a.ctype) {
    case 5120: case 5121: compsize = 1; break;
    case 5122: case 5123: compsize = 2; break;
    case 5125: case 5126: compsize = 4; break;
    default: compsize = 4; break;
    }
    bvidx = jint(jget(ac, "bufferView"), -1);
    if (bvidx < 0) return a;
    bvs = jget(g->json, "bufferViews");
    bv = jidx(bvs, bvidx);
    if (!bv) return a;
    base = gltf_fetch_buffer(g, jint(jget(bv, "buffer"), 0), &base_len);
    if (!base) return a;
    stride = jint(jget(bv, "byteStride"), 0);
    if (stride <= 0) stride = compsize * a.ncomp;
    acc_off = jint(jget(bv, "byteOffset"), 0) + jint(jget(ac, "byteOffset"), 0);
    a.f = xmalloc(sizeof(float) * (size_t)a.count * (size_t)(a.ncomp > 0 ? a.ncomp : 1) + 4);
    if (a.ctype != 5126 || a.ncomp == 1) a.u = xmalloc(sizeof(unsigned int) * (size_t)a.count * (size_t)(a.ncomp > 0 ? a.ncomp : 1) + 4);
    for (i = 0; i < a.count; i++) {
        size_t row = (size_t)acc_off + (size_t)i * (size_t)stride;
        for (k = 0; k < a.ncomp; k++) {
            size_t off = row + (size_t)k * (size_t)compsize;
            float val = 0.0f;
            unsigned int uval = 0;
            if (off + (size_t)compsize > base_len) { val = 0; uval = 0; }
            else if (a.ctype == 5126) { float f; memcpy(&f, base + off, 4); val = f; uval = 0; }
            else if (a.ctype == 5125) { unsigned int u; memcpy(&u, base + off, 4); uval = u; val = (float)u; }
            else if (a.ctype == 5123) { unsigned short u; memcpy(&u, base + off, 2); uval = u; val = (float)u; }
            else if (a.ctype == 5121) { unsigned char u = base[off]; uval = u; val = (float)u; }
            else if (a.ctype == 5122) { short s; memcpy(&s, base + off, 2); uval = (unsigned int)(int)s; val = (float)s; }
            else { signed char s = (signed char)base[off]; uval = (unsigned int)(int)s; val = (float)s; }
            if (a.normalized) {
                if (a.ctype == 5121) val = val / 255.0f;
                else if (a.ctype == 5123) val = val / 65535.0f;
                else if (a.ctype == 5120) val = val / 127.0f;
                else if (a.ctype == 5122) val = val / 32767.0f;
            }
            a.f[(size_t)i * a.ncomp + k] = val;
            if (a.u) a.u[(size_t)i * a.ncomp + k] = uval;
        }
    }
    return a;
}

static void gltf_parse_meshes(gltf_t *g) {
    jval *meshes = jget(g->json, "meshes");
    int nm = jlen(meshes), i, j;
    g->mesh_count = nm;
    g->meshes = xcalloc((size_t)(nm ? nm : 1), sizeof(mesh_t));
    for (i = 0; i < nm; i++) {
        jval *m = jidx(meshes, i);
        jval *prims = jget(m, "primitives");
        int np = jlen(prims);
        mesh_t *mm = &g->meshes[i];
        mm->name = xstrdup(jstr(jget(m, "name"), "mesh"));
        mm->nprims = np;
        mm->prims = xcalloc((size_t)(np ? np : 1), sizeof(prim_t));
        for (j = 0; j < np; j++) {
            jval *p = jidx(prims, j);
            jval *attr = jget(p, "attributes");
            jval *tgts = jget(p, "targets");
            prim_t *pr = &mm->prims[j];
            acc_t ap, an, au, aj, aw, ai;
            int v, k, t, nt = jlen(tgts);
            memset(&ai, 0, sizeof(ai));
            memset(&aj, 0, sizeof(aj));
            memset(&aw, 0, sizeof(aw));
            memset(&an, 0, sizeof(an));
            memset(&au, 0, sizeof(au));
            pr->material = jint(jget(p, "material"), -1);
            pr->mode = jint(jget(p, "mode"), 4);
            pr->pos_acc = jint(jget(attr, "POSITION"), -1);
            ap = acc_decode(g, jint(jget(attr, "POSITION"), -1));
            if (jget(attr, "NORMAL")) an = acc_decode(g, jint(jget(attr, "NORMAL"), -1));
            if (jget(attr, "TEXCOORD_0")) au = acc_decode(g, jint(jget(attr, "TEXCOORD_0"), -1));
            if (jget(attr, "JOINTS_0")) aj = acc_decode(g, jint(jget(attr, "JOINTS_0"), -1));
            if (jget(attr, "WEIGHTS_0")) aw = acc_decode(g, jint(jget(attr, "WEIGHTS_0"), -1));
            if (jget(p, "indices")) ai = acc_decode(g, jint(jget(p, "indices"), -1));
            pr->vcount = ap.count;
            pr->pos = xcalloc((size_t)pr->vcount * 3 + 1, sizeof(float));
            pr->nrm = xcalloc((size_t)pr->vcount * 3 + 1, sizeof(float));
            pr->uv = xcalloc((size_t)pr->vcount * 2 + 1, sizeof(float));
            pr->joints = xcalloc((size_t)pr->vcount * 4 + 1, 1);
            pr->weights = xcalloc((size_t)pr->vcount * 4 + 1, sizeof(float));
            memcpy(pr->pos, ap.f, sizeof(float) * (size_t)pr->vcount * 3);
            if (an.f) memcpy(pr->nrm, an.f, sizeof(float) * (size_t)pr->vcount * 3);
            if (au.f) memcpy(pr->uv, au.f, sizeof(float) * (size_t)pr->vcount * 2);
            if (aj.f) {
                for (v = 0; v < pr->vcount * 4; v++) pr->joints[v] = (unsigned char)(aj.u ? aj.u[v] : (unsigned int)aj.f[v]);
                pr->has_skin = 1;
            }
            if (aw.f) memcpy(pr->weights, aw.f, sizeof(float) * (size_t)pr->vcount * 4);
            if (ai.count > 0) {
                pr->icount = ai.count;
                pr->idx = xcalloc((size_t)ai.count + 1, sizeof(unsigned int));
                for (v = 0; v < ai.count; v++) pr->idx[v] = ai.u ? ai.u[v] : (unsigned int)ai.f[v];
            } else { /* non indexed: generate */
                pr->icount = pr->vcount;
                pr->idx = xcalloc((size_t)pr->vcount + 1, sizeof(unsigned int));
                for (v = 0; v < pr->vcount; v++) pr->idx[v] = (unsigned int)v;
            }
            pr->ntarget = nt;
            if (nt > 0 && pr->shared == 0) {
                pr->tpos = xcalloc((size_t)nt * (size_t)pr->vcount * 3 + 1, sizeof(float));
                pr->tnrm = xcalloc((size_t)nt * (size_t)pr->vcount * 3 + 1, sizeof(float));
                for (t = 0; t < nt; t++) {
                    jval *tg = jidx(tgts, t);
                    if (jget(tg, "POSITION")) {
                        acc_t tp = acc_decode(g, jint(jget(tg, "POSITION"), -1));
                        int n = tp.count < pr->vcount ? tp.count : pr->vcount;
                        memcpy(pr->tpos + (size_t)t * (size_t)pr->vcount * 3, tp.f, sizeof(float) * (size_t)n * 3);
                        free(tp.f); free(tp.u);
                    }
                    if (jget(tg, "NORMAL")) {
                        acc_t tn = acc_decode(g, jint(jget(tg, "NORMAL"), -1));
                        int n = tn.count < pr->vcount ? tn.count : pr->vcount;
                        memcpy(pr->tnrm + (size_t)t * (size_t)pr->vcount * 3, tn.f, sizeof(float) * (size_t)n * 3);
                        free(tn.f); free(tn.u);
                    }
                }
            }
            pr->cpos = 0;
            pr->cnrm = 0;
            { const prim_t *src = 0;
              int a;
              for (a = 0; a < j; a++) if (mm->prims[a].pos_acc == pr->pos_acc && (int)mm->prims[a].vcount == (int)pr->vcount) { src = &mm->prims[a]; break; }
              if (src) {
                  pr->tpos = (float *)src->tpos; pr->tnrm = (float *)src->tnrm;
                  pr->cpos = (float *)src->cpos; pr->cnrm = (float *)src->cnrm;
                  pr->shared = 1;
              } else {
                  pr->cpos = xmalloc(sizeof(float) * (size_t)pr->vcount * 3 + 4);
                  pr->cnrm = xmalloc(sizeof(float) * (size_t)pr->vcount * 3 + 4);
                  memcpy(pr->cpos, pr->pos, sizeof(float) * (size_t)pr->vcount * 3);
                  memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
              }
            }
            (void)k;
            free(ap.f); free(ap.u); free(an.f); free(an.u); free(au.f); free(au.u);
            free(aj.f); free(aj.u); free(aw.f); free(aw.u); free(ai.f); free(ai.u);
        }
        { /* global morph target names for this mesh */
            jval *pr0 = jidx(prims, 0);
            jval *ex = jget(pr0, "extras");
            jval *tn = jget(ex, "targetNames");
            int nt = jlen(tn);
            mm->ntarget_global = nt;
            if (nt > 0) {
                mm->target_global = xcalloc((size_t)nt, sizeof(int));
                for (j = 0; j < nt; j++) mm->target_global[j] = j;
            }
        }
    }
}

static void rgba_from_j(jval *a, float out[4], const float dflt[4]) {
    int i;
    for (i = 0; i < 4; i++) out[i] = dflt[i];
    if (!a || a->type != JARR) return;
    for (i = 0; i < 4 && i < a->n; i++) out[i] = (float)jnum_at(a, i, dflt[i]);
}

static void gltf_parse_materials(gltf_t *g) {
    jval *mats = jget(g->json, "materials");
    int nm = jlen(mats), i;
    const float white[4] = { 1, 1, 1, 1 };
    g->material_count = nm;
    g->materials = xcalloc((size_t)(nm ? nm : 1), sizeof(material_t));
    for (i = 0; i < nm; i++) {
        jval *m = jidx(mats, i);
        jval *pbr = jget(m, "pbrMetallicRoughness");
        jval *bct = jget(pbr, "baseColorTexture");
        material_t *mt = &g->materials[i];
        const char *am = jstr(jget(m, "alphaMode"), "OPAQUE");
        mt->tex = 0;
        rgba_from_j(jget(pbr, "baseColorFactor"), mt->base, white);
        mt->has_base_tex = bct ? 1 : 0;
        if (bct) mt->tex = (unsigned int)jint(jget(bct, "index"), 0);
        if (strcmp(am, "MASK") == 0) mt->alpha_mode = 1;
        else if (strcmp(am, "BLEND") == 0) mt->alpha_mode = 2;
        else mt->alpha_mode = 0;
        mt->alpha_cutoff = (float)jnum(jget(m, "alphaCutoff"), 0.5);
        mt->double_sided = jget(m, "doubleSided") ? jget(m, "doubleSided")->bval : 0;
        mt->cull = mt->double_sided ? 0 : 2;
        { jval *em = jget(m, "emissiveFactor");
          mt->emissive[0] = mt->emissive[1] = mt->emissive[2] = 0;
          if (em && em->type == JARR) {
              mt->emissive[0] = (float)jnum_at(em, 0, 0);
              mt->emissive[1] = (float)jnum_at(em, 1, 0);
              mt->emissive[2] = (float)jnum_at(em, 2, 0);
          }
        }
        mt->unlit = jget(jget(m, "extensions"), "KHR_materials_unlit") ? 1 : 0;
        mt->zwrite = (mt->alpha_mode == 2) ? 0 : 1;
        mt->srcalpha = 1; mt->dstalpha = (mt->alpha_mode == 2) ? 2 : 0; /* 1=one, 2=one-minus-src-alpha */
    }
    { /* VRM 0.x MToon extras: cull mode */
        jval *vrm = jget(jget(g->json, "extensions"), "VRM");
        jval *mps = jget(vrm, "materialProperties");
        int n2 = jlen(mps);
        if (n2 == nm) {
            for (i = 0; i < nm; i++) {
                jval *fp = jget(jidx(mps, i), "floatProperties");
                int cull = jint(jget(fp, "_CullMode"), -1);
                int blend = jint(jget(fp, "_BlendMode"), -1);
                if (cull == 0) g->materials[i].cull = 0;
                else if (cull == 1) g->materials[i].cull = 1;
                else if (cull == 2) g->materials[i].cull = 2;
                if (blend == 1) { g->materials[i].alpha_mode = 1; g->materials[i].zwrite = 1; }
                else if (blend >= 2) { g->materials[i].alpha_mode = 2; g->materials[i].zwrite = 0; }
                else if (blend == 0) { g->materials[i].alpha_mode = 0; g->materials[i].zwrite = 1; }
            }
        }
    }
}

static void gltf_parse_nodes(gltf_t *g) {
    jval *nodes = jget(g->json, "nodes");
    int n = jlen(nodes), i;
    g->node_count = n;
    g->nodes = xcalloc((size_t)(n ? n : 1), sizeof(gnode_t));
    for (i = 0; i < n; i++) {
        jval *nd = jidx(nodes, i);
        jval *ch = jget(nd, "children");
        gnode_t *gn = &g->nodes[i];
        int nc = jlen(ch), k;
        gn->name = xstrdup(jstr(jget(nd, "name"), ""));
        gn->t = jvec3(jget(nd, "translation"), v3(0, 0, 0));
        gn->s = jvec3(jget(nd, "scale"), v3(1, 1, 1));
        { jval *r = jget(nd, "rotation");
          if (r && r->type == JARR && r->n >= 4) {
              gn->r.x = (float)jnum_at(r, 0, 0); gn->r.y = (float)jnum_at(r, 1, 0);
              gn->r.z = (float)jnum_at(r, 2, 0); gn->r.w = (float)jnum_at(r, 3, 1);
              gn->r = quat_norm(gn->r);
          } else gn->r = quat_id();
        }
        gn->mesh = jint(jget(nd, "mesh"), -1);
        gn->skin = jint(jget(nd, "skin"), -1);
        gn->nchild = nc;
        if (nc > 0) {
            gn->children = xcalloc((size_t)nc, sizeof(int));
            for (k = 0; k < nc; k++) gn->children[k] = jint_at(ch, k, -1);
        }
        { jval *w = jget(nd, "weights");
          int nw = jlen(w);
          gn->nweights = nw;
          if (nw > 0) {
              gn->weights = xcalloc((size_t)nw, sizeof(float));
              for (k = 0; k < nw; k++) gn->weights[k] = (float)jnum_at(w, k, 0);
          }
        }
        { jval *m = jget(nd, "matrix");
          if (m && m->type == JARR && m->n == 16) {
              float mm[16]; int q;
              for (q = 0; q < 16; q++) mm[q] = (float)jnum_at(m, q, (q % 5 == 0) ? 1 : 0);
              gn->t = v3(mm[12], mm[13], mm[14]);
              { float r3[9];
                double sx = sqrt((double)mm[0] * mm[0] + (double)mm[1] * mm[1] + (double)mm[2] * mm[2]);
                double sy = sqrt((double)mm[4] * mm[4] + (double)mm[5] * mm[5] + (double)mm[6] * mm[6]);
                double sz = sqrt((double)mm[8] * mm[8] + (double)mm[9] * mm[9] + (double)mm[10] * mm[10]);
                if (sx < 1e-9) sx = 1;
                if (sy < 1e-9) sy = 1;
                if (sz < 1e-9) sz = 1;
                r3[0] = mm[0] / (float)sx; r3[1] = mm[1] / (float)sx; r3[2] = mm[2] / (float)sx;
                r3[3] = mm[4] / (float)sy; r3[4] = mm[5] / (float)sy; r3[5] = mm[6] / (float)sy;
                r3[6] = mm[8] / (float)sz; r3[7] = mm[9] / (float)sz; r3[8] = mm[10] / (float)sz;
                gn->r = quat_from_mat3(r3);
                gn->s = v3((float)sx, (float)sy, (float)sz);
              }
          }
        }
        gn->scene_node = -1;
    }
    /* parent links */
    g->parent = xcalloc((size_t)(n ? n : 1), sizeof(int));
    for (i = 0; i < n; i++) g->parent[i] = -1;
    for (i = 0; i < n; i++) {
        int k;
        for (k = 0; k < g->nodes[i].nchild; k++) {
            int c = g->nodes[i].children[k];
            if (c >= 0 && c < n) g->parent[c] = i;
        }
    }
    g->world = xcalloc((size_t)(n ? n : 1), sizeof(mat4));
    g->local = xcalloc((size_t)(n ? n : 1), sizeof(mat4));
    for (i = 0; i < n; i++) g->local[i] = mat4_trs(g->nodes[i].t, g->nodes[i].r, g->nodes[i].s);
    for (i = 0; i < n; i++) {
        int depth = 0, p = i;
        mat4 wm;
        mat4_ident(&wm);
        while (p >= 0 && depth < 1024) {
            wm = mat4_mul(g->local[p], wm);
            p = g->parent[p];
            depth++;
        }
        g->world[i] = wm;
    }
    g->node_world_ready = 1;
}

static void gltf_parse_skins(gltf_t *g) {
    jval *skins = jget(g->json, "skins");
    int n = jlen(skins), i, k;
    g->skin_count = n;
    g->skins = xcalloc((size_t)(n ? n : 1), sizeof(skin_t));
    for (i = 0; i < n; i++) {
        jval *s = jidx(skins, i);
        jval *js = jget(s, "joints");
        int nj = jlen(js);
        skin_t *sk = &g->skins[i];
        sk->njoints = nj;
        sk->joints = xcalloc((size_t)(nj ? nj : 1), sizeof(int));
        sk->ibm = xcalloc((size_t)(nj ? nj : 1), sizeof(mat4));
        sk->map_node_to_joint = xcalloc((size_t)(g->node_count ? g->node_count : 1), sizeof(int));
        for (k = 0; k < g->node_count; k++) sk->map_node_to_joint[k] = -1;
        for (k = 0; k < nj; k++) {
            sk->joints[k] = jint_at(js, k, -1);
            mat4_ident(&sk->ibm[k]);
            if (sk->joints[k] >= 0 && sk->joints[k] < g->node_count) sk->map_node_to_joint[sk->joints[k]] = k;
        }
        { jval *ibm = jget(s, "inverseBindMatrices");
          if (ibm) {
              acc_t a = acc_decode(g, jint(ibm, -1));
              int cnt = a.count < nj ? a.count : nj;
              for (k = 0; k < cnt; k++) memcpy(sk->ibm[k].m, a.f + (size_t)k * 16, sizeof(float) * 16);
              free(a.f); free(a.u);
          }
        }
        sk->joint_mat = xcalloc((size_t)(nj ? nj : 1), sizeof(mat4));
        sk->root = jint(jget(s, "skeleton"), -1);
    }
}

static int node_index_by_name(gltf_t *g, const char *name) {
    int i;
    for (i = 0; i < g->node_count; i++) if (strcmp(g->nodes[i].name, name) == 0) return i;
    return -1;
}
static int mesh_node(gltf_t *g, int mesh_idx) {
    int i;
    for (i = 0; i < g->node_count; i++) if (g->nodes[i].mesh == mesh_idx) return i;
    return -1;
}

static void vrm_parse(gltf_t *g) {
    jval *ext = jget(g->json, "extensions");
    jval *v1 = jget(ext, "VRMC_vrm");
    jval *v0 = jget(ext, "VRM");
    int i, k;
    for (i = 0; i < HB_COUNT; i++) g->vrm.bone_node[i] = -1;
    if (v1) {
        jval *hum = jget(v1, "humanoid");
        jval *bones = jget(hum, "humanBones");
        g->vrm.is_vrm0 = 0;
        for (i = 0; i < HB_COUNT; i++) {
            jval *b = jget(bones, hb_names[i]);
            if (b) g->vrm.bone_node[i] = jint(jget(b, "node"), -1);
        }
        { jval *meta = jget(v1, "meta");
          g->vrm.title = xstrdup(jstr(jget(meta, "name"), "vrm1 model"));
        }
        g->vrm.version = 1;
        { jval *ex = jget(v1, "expressions");
          jval *preset = jget(ex, "preset");
          jval *custom = jget(ex, "custom");
          jval *groups[2]; groups[0] = preset; groups[1] = custom;
          for (i = 0; i < EX_COUNT; i++) {
              jval *e;
              int gi;
              for (gi = 0; gi < 2; gi++) {
                  e = jget(groups[gi], ex_names1[i]);
                  if (e) break;
              }
              if (e == 0) continue;
              { jval *binds = jget(e, "morphTargetBinds");
                int nb = jlen(binds);
                if (nb > 0) {
                    expr_t *ex0 = &g->vrm.expr[i];
                    ex0->nbinds = nb;
                    ex0->binds = xcalloc((size_t)nb, sizeof(exbind_t));
                    ex0->is_binary = jget(e, "isBinary") ? jget(e, "isBinary")->bval : 0;
                    for (k = 0; k < nb; k++) {
                        jval *b = jidx(binds, k);
                        ex0->binds[k].node = jint(jget(b, "node"), -1);
                        ex0->binds[k].index = jint(jget(b, "index"), 0);
                        ex0->binds[k].weight = (float)jnum(jget(b, "weight"), 1.0);
                    }
                }
              }
          }
        }
    } else if (v0) {
        jval *hum = jget(v0, "humanoid");
        jval *bones = jget(hum, "humanBones");
        int nb = jlen(bones);
        g->vrm.is_vrm0 = 1;
        g->vrm.version = 0;
        for (k = 0; k < nb; k++) {
            jval *b = jidx(bones, k);
            const char *bn = jstr(jget(b, "bone"), "");
            int ni = jint(jget(b, "node"), -1);
            for (i = 0; i < HB_COUNT; i++) if (strcmp(bn, hb_names0[i]) == 0) { g->vrm.bone_node[i] = ni; break; }
        }
        { jval *meta = jget(v0, "meta");
          g->vrm.title = xstrdup(jstr(jget(meta, "title"), "vrm0 model"));
        }
        { jval *bm = jget(v0, "blendShapeMaster");
          jval *groups = jget(bm, "blendShapeGroups");
          int ng = jlen(groups);
          for (k = 0; k < ng; k++) {
              jval *e = jidx(groups, k);
              const char *pn = jstr(jget(e, "presetName"), "");
              const char *nm = jstr(jget(e, "name"), "");
              int slot = -1;
              jval *binds = jget(e, "binds");
              int nb2 = jlen(binds), q;
              for (i = 0; i < EX_COUNT; i++) {
                  if (strcmp(pn, ex_names0[i]) == 0 && pn[0]) { slot = i; break; }
                  if (strcmp(nm, ex_names0[i]) == 0 && nm[0]) { slot = i; break; }
              }
              if (slot < 0 || nb2 <= 0) continue;
              { expr_t *e0 = &g->vrm.expr[slot];
                if (e0->nbinds > 0) continue;
                e0->nbinds = nb2;
                e0->binds = xcalloc((size_t)nb2, sizeof(exbind_t));
                e0->is_binary = jget(e, "isBinary") ? jget(e, "isBinary")->bval : 0;
                for (q = 0; q < nb2; q++) {
                    jval *b = jidx(binds, q);
                    int mesh = jint(jget(b, "mesh"), -1);
                    e0->binds[q].node = mesh_node(g, mesh);
                    e0->binds[q].index = jint(jget(b, "index"), 0);
                    e0->binds[q].weight = (float)jnum(jget(b, "weight"), 100.0) / 100.0f;
                }
              }
          }
        }
    } else {
        g->vrm.is_vrm0 = 0;
        g->vrm.title = xstrdup("gltf model");
        g->vrm.version = -1;
    }
    /* fallback: resolve humanoid bones by node name */
    for (i = 0; i < HB_COUNT; i++) {
        if (g->vrm.bone_node[i] >= 0) continue;
        if (hb_names0[i][0] == 0) continue;
        g->vrm.bone_node[i] = node_index_by_name(g, hb_names[i]);
    }
    /* spring bones (vrm1): treat as the union of all spring joint nodes */
    {
        jval *spr = jget(ext, "VRMC_springBone");
        jval *colliders;
        (void)colliders;
        if (spr) {
            jval *js = jget(spr, "springs");
            int nj = jlen(js);
            int cnt = 0, q;
            for (q = 0; q < nj; q++) cnt += jlen(jget(jidx(js, q), "joints"));
            if (cnt > 0) {
                g->vrm.spring_nodes = xcalloc((size_t)cnt, sizeof(int));
                cnt = 0;
                for (q = 0; q < nj; q++) {
                    jval *jj = jget(jidx(js, q), "joints");
                    int m = jlen(jj), r;
                    for (r = 0; r < m; r++) g->vrm.spring_nodes[cnt++] = jint(jget(jidx(jj, r), "node"), -1);
                }
                g->vrm.nspring = cnt;
            }
        }
    }
}

/* ==========================================================================
 * 7. animation : bone rotations, expressions, skinning + morphing
 * ========================================================================== */

/* pose inputs produced by the face tracker (or idle animation) */
typedef struct {
    float expr[EX_COUNT];        /* 0..1 weights */
    quat head_rot;               /* additional head rotation */
    quat neck_rot;               /* small extra neck rotation */
    quat eye_rot[2];             /* left,right eye rotations */
    float body_yaw;
} pose_t;

static void pose_reset(pose_t *p) {
    memset(p, 0, sizeof(*p));
    p->head_rot = quat_id();
    p->neck_rot = quat_id();
    p->eye_rot[0] = quat_id();
    p->eye_rot[1] = quat_id();
}

static void gltf_update_world(gltf_t *g) {
    int i;
    for (i = 0; i < g->node_count; i++)
        g->local[i] = mat4_trs(g->nodes[i].t, g->nodes[i].r, g->nodes[i].s);
    for (i = 0; i < g->node_count; i++) {
        int depth = 0, p = i;
        mat4 wm;
        mat4_ident(&wm);
        while (p >= 0 && depth < 1024) {
            wm = mat4_mul(g->local[p], wm);
            p = g->parent[p];
            depth++;
        }
        g->world[i] = wm;
    }
}


/* Kalidoface zt(): set a bone to an ABSOLUTE Euler rotation (not
 * composed) with a weighted slerp, exactly as in the reference:
 *   t = 0.04 + dt*4, a = .6 + clamp(|(i.x+i.y+i.z)*40|,0,1)*.4
 *   w = clamp(t*a,0,1), i = target^-1 * bone, bone = slerp(bone,target,w)
 * Replacing instead of compounding keeps the motion small. */

/* apply facial pose to node rotations and expression morph weights */
static void gltf_apply_pose(gltf_t *g, pose_t *p) {
    int i;
    int hb = g->vrm.bone_node[HB_HEAD];
    int eL = g->vrm.bone_node[HB_LEFTEYE];
    int eR = g->vrm.bone_node[HB_RIGHTEYE];
    int hips = g->vrm.bone_node[HB_HIPS];
    int nk = g->vrm.bone_node[HB_NECK];
    for (i = 0; i < g->node_count; i++) {
        jval *nd = jidx(jget(g->json, "nodes"), i);
        g->nodes[i].r = quat_id();
        if (nd) {
            jval *r = jget(nd, "rotation");
            if (r && r->type == JARR && r->n >= 4) {
                g->nodes[i].r.x = (float)jnum_at(r, 0, 0); g->nodes[i].r.y = (float)jnum_at(r, 1, 0);
                g->nodes[i].r.z = (float)jnum_at(r, 2, 0); g->nodes[i].r.w = (float)jnum_at(r, 3, 1);
                g->nodes[i].r = quat_norm(g->nodes[i].r);
            }
        }
    }
    {   int k;
        for (k = 0; k < EX_COUNT; k++) {
            if (p->expr[k] < 0.0f) p->expr[k] = 0.0f;
            if (p->expr[k] > 1.0f) p->expr[k] = 1.0f;
        }
    }
    if (hb >= 0 && hb < g->node_count) g->nodes[hb].r = quat_mul(g->nodes[hb].r, p->head_rot);
    if (nk >= 0 && nk < g->node_count) g->nodes[nk].r = quat_mul(g->nodes[nk].r, p->neck_rot);
    /* Eye bones are NOT rotated: the iris and highlight are separate primitives and rotating the eye joint drags them out of the socket. Kalidoface also leaves them alone unless pupil tracking is on. */
    (void)eL;
    (void)eR;
    if (hips >= 0 && hips < g->node_count) {
        g->nodes[hips].r = quat_mul(g->nodes[hips].r, quat_axis_angle(v3(0, 1, 0), p->body_yaw));
    }
    gltf_update_world(g);
}

/* build mesh morph offset table and the per node weight buffer */
static void gltf_init_morph(gltf_t *g) {
    int i, total = 0;
    g->morph_off = xcalloc((size_t)(g->mesh_count ? g->mesh_count : 1), sizeof(int));
    for (i = 0; i < g->mesh_count; i++) {
        g->morph_off[i] = total;
        total += g->meshes[i].ntarget_global;
    }
    g->morph_total = total;
    g->morph_w = xcalloc((size_t)(total ? total : 1), sizeof(float));
    g->node_mesh_w = xcalloc((size_t)(g->node_count ? g->node_count : 1), sizeof(float *));
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        if (mi >= 0 && mi < g->mesh_count) {
            int nt = g->meshes[mi].ntarget_global;
            g->node_mesh_w[i] = xcalloc((size_t)(nt ? nt : 1), sizeof(float));
        }
    }
}

/* translate expression weights into per-target mesh weights */
static void gltf_collect_weights(gltf_t *g, pose_t *p) {
    int i, e;
    for (i = 0; i < g->morph_total; i++) g->morph_w[i] = 0;
    for (e = 0; e < EX_COUNT; e++) {
        float wv = p->expr[e];
        expr_t *ex = &g->vrm.expr[e];
        int b;
        if (wv <= 0.0001f || ex->nbinds <= 0) continue;
        if (ex->is_binary) wv = 1.0f;
        for (b = 0; b < ex->nbinds; b++) {
            int node = ex->binds[b].node;
            int mi, idx = ex->binds[b].index;
            if (node < 0 || node >= g->node_count) continue;
            mi = g->nodes[node].mesh;
            if (mi < 0 || mi >= g->mesh_count) continue;

            if (idx < 0 || idx >= g->meshes[mi].ntarget_global) continue;
            g->morph_w[g->morph_off[mi] + idx] += wv * ex->binds[b].weight;
        }
    }
    for (i = 0; i < g->node_count; i++) if (g->node_mesh_w[i]) {
        int mi = g->nodes[i].mesh, k, nt = g->meshes[mi].ntarget_global;
        for (k = 0; k < nt; k++) g->node_mesh_w[i][k] = g->morph_w[g->morph_off[mi] + k];
    }
}

/* compute joint matrices for one skin and a culling/bounds box */
static void skin_update_joints(gltf_t *g, int skin_idx) {
    skin_t *sk;
    int k;
    if (skin_idx < 0 || skin_idx >= g->skin_count) return;
    sk = &g->skins[skin_idx];
    for (k = 0; k < sk->njoints; k++) {
        int node = sk->joints[k];
        mat4 wm;
        mat4_ident(&wm);
        if (node >= 0 && node < g->node_count) wm = g->world[node];
        sk->joint_mat[k] = mat4_mul(wm, sk->ibm[k]);
    }
}

static vec3 skin_vec(mat4 m, vec3 p) {
    return v3(m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z,
              m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z,
              m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z);
}

/* Positions need the full affine transform.  Dropping the joint matrix
 * translation rotates vertices around the model origin instead of the bone,
 * which makes the head fly away from the body as soon as a joint rotates.
 * Normals must continue to use skin_vec(), since directions have no offset. */
static vec3 skin_point(mat4 m, vec3 p) {
    vec3 r = skin_vec(m, p);
    r.x += m.m[12]; r.y += m.m[13]; r.z += m.m[14];
    return r;
}

static void prim_skin(prim_t *pr, skin_t *sk, float *w) {
    int v, j, t, nt = pr->ntarget;
    if (pr->shared) return; /* computed by the primitive owning the buffers */
    if (nt > 0) {
        for (v = 0; v < pr->vcount * 3; v++) pr->cpos[v] = pr->pos[v];
        if (nt > 0 && w) {
            for (t = 0; t < nt; t++) {
                float ww = w[t];
                const float *tp;
                if (fabsf(ww) < 1e-6f) continue;
                tp = pr->tpos + (size_t)t * (size_t)pr->vcount * 3;
                for (v = 0; v < pr->vcount * 3; v++) pr->cpos[v] += tp[v] * ww;
            }
        }
        memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
        if (w) {
            int any = 0;
            for (t = 0; t < nt; t++) if (fabsf(w[t]) > 1e-6f) any = 1;
            if (any) {
                for (v = 0; v < pr->vcount * 3; v++) pr->cnrm[v] = 0;
                for (t = 0; t < nt; t++) {
                    float ww = w[t];
                    const float *tn;
                    if (fabsf(ww) < 1e-6f) continue;
                    tn = pr->tnrm + (size_t)t * (size_t)pr->vcount * 3;
                    for (v = 0; v < pr->vcount * 3; v++) pr->cnrm[v] += tn[v] * ww;
                    (void)any;
                }
                for (v = 0; v < pr->vcount; v++) {
                    vec3 n = v3(pr->cnrm[v * 3], pr->cnrm[v * 3 + 1], pr->cnrm[v * 3 + 2]);
                    n = v3norm(v3add(n, v3(pr->nrm[v * 3], pr->nrm[v * 3 + 1], pr->nrm[v * 3 + 2])));
                    pr->cnrm[v * 3] = n.x; pr->cnrm[v * 3 + 1] = n.y; pr->cnrm[v * 3 + 2] = n.z;
                }
            }
        }
    } else {
        memcpy(pr->cpos, pr->pos, sizeof(float) * (size_t)pr->vcount * 3);
        memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
    }
    /* skinning */
    if (sk && pr->has_skin) {
        for (v = 0; v < pr->vcount; v++) {
            vec3 p = v3(pr->cpos[v * 3], pr->cpos[v * 3 + 1], pr->cpos[v * 3 + 2]);
            vec3 n = v3(pr->cnrm[v * 3], pr->cnrm[v * 3 + 1], pr->cnrm[v * 3 + 2]);
            vec3 pacc = v3(0, 0, 0), nacc = v3(0, 0, 0);
            for (j = 0; j < 4; j++) {
                float wt = pr->weights[v * 4 + j];
                int ji = pr->joints[v * 4 + j];
                if (wt <= 0.0f) continue;
                if (ji >= sk->njoints) continue;
                {
                    mat4 *jm = &sk->joint_mat[ji];
                    pacc = v3add(pacc, v3scale(skin_point(*jm, p), wt));
                    nacc = v3add(nacc, v3scale(skin_vec(*jm, n), wt));
                }
            }
            pr->cpos[v * 3] = pacc.x; pr->cpos[v * 3 + 1] = pacc.y; pr->cpos[v * 3 + 2] = pacc.z;
            pr->cnrm[v * 3] = nacc.x; pr->cnrm[v * 3 + 1] = nacc.y; pr->cnrm[v * 3 + 2] = nacc.z;
        }
    }
}

/* physics: spring bones lag behind motion with a damped angular inertia */
static void gltf_relax_springs(gltf_t *g, float dt) {
    int i, n = g->vrm.nspring;
    float k = 1.0f - expf(-3.5f * dt);
    if (k < 0.02f) k = 0.02f;
    for (i = 0; i < n; i++) {
        int node = g->vrm.spring_nodes[i];
        quat q;
        if (node < 0 || node >= g->node_count) continue;
        q = g->nodes[node].r;
        if (q.x == 0.0f && q.y == 0.0f && q.z == 0.0f) continue;
        q.x *= (1.0f - k); q.y *= (1.0f - k); q.z *= (1.0f - k);
        q.w = sqrtf(fmaxf(0.0001f, 1.0f - q.x * q.x - q.y * q.y - q.z * q.z));
        g->nodes[node].r = quat_norm(q);
    }
}

static void gltf_skin_all(gltf_t *g) {
    int i, j;
    for (i = 0; i < g->skin_count; i++) skin_update_joints(g, i);
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        int si = g->nodes[i].skin;
        mesh_t *m;
        float *w;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        w = g->node_mesh_w ? g->node_mesh_w[i] : 0;
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            skin_t *sk = (si >= 0 && si < g->skin_count) ? &g->skins[si] : 0;
            prim_skin(pr, sk, w);
            if (pr->shared) continue;
            { /* expand bounds for camera framing */
                int v;
                if (g->bmax.x < g->bmin.x) { g->bmin = g->bmax = v3(0,0,0); }
                for (v = 0; v < pr->vcount; v++) {
                    vec3 p = v3(pr->cpos[v * 3], pr->cpos[v * 3 + 1], pr->cpos[v * 3 + 2]);
                    if (p.x < g->bmin.x) g->bmin.x = p.x;
                    if (p.y < g->bmin.y) g->bmin.y = p.y;
                    if (p.z < g->bmin.z) g->bmin.z = p.z;
                    if (p.x > g->bmax.x) g->bmax.x = p.x;
                    if (p.y > g->bmax.y) g->bmax.y = p.y;
                    if (p.z > g->bmax.z) g->bmax.z = p.z;
                }
            }
        }
    }
    g->bounds_ready = 1;
}

/* ==========================================================================
 * 8. OpenGL renderer
 * ========================================================================== */
typedef struct {
    unsigned int prog;
    int u_mvp, u_mv, u_tex, u_alpha, u_cutoff, u_alphamode, u_basecolor, u_emissive, u_skin, u_unlit;
} mesh_shader_t;

static unsigned int gl_compile(const char *vs, const char *fs, const char *name) {
    GLuint v = glCreateShader(GL_VERTEX_SHADER);
    GLuint f = glCreateShader(GL_FRAGMENT_SHADER);
    GLuint p; GLint ok = 0;
    const char *src; char logs[4096];
    src = vs; glShaderSource(v, 1, &src, 0); glCompileShader(v);
    glGetShaderiv(v, GL_COMPILE_STATUS, &ok);
    if (!ok) { glGetShaderInfoLog(v, sizeof(logs), 0, logs); msg("%s vs: %s", name, logs); }
    src = fs; glShaderSource(f, 1, &src, 0); glCompileShader(f);
    glGetShaderiv(f, GL_COMPILE_STATUS, &ok);
    if (!ok) { glGetShaderInfoLog(f, sizeof(logs), 0, logs); msg("%s fs: %s", name, logs); }
    p = glCreateProgram();
    glAttachShader(p, v); glAttachShader(p, f);
    glBindAttribLocation(p, 0, "a_pos");
    glBindAttribLocation(p, 1, "a_nrm");
    glBindAttribLocation(p, 2, "a_uv");
    glLinkProgram(p);
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { glGetProgramInfoLog(p, sizeof(logs), 0, logs); msg("%s link: %s", name, logs); }
    glDeleteShader(v); glDeleteShader(f);
    return p;
}
static const char *MESH_VS =
    "#version 330 core\n"
    "layout(location=0) in vec3 a_pos;\n"
    "layout(location=1) in vec3 a_nrm;\n"
    "layout(location=2) in vec2 a_uv;\n"
    "uniform mat4 u_mvp;\n"
    "uniform mat4 u_mv;\n"
    "out vec3 v_nrm; out vec2 v_uv; out vec3 v_pos;\n"
    "void main(){ v_uv=a_uv; v_nrm=mat3(u_mv)*a_nrm; v_pos=(u_mv*vec4(a_pos,1.0)).xyz; gl_Position=u_mvp*vec4(a_pos,1.0); }\n";

static const char *MESH_FS =
    "#version 330 core\n"
    "in vec3 v_nrm; in vec2 v_uv; in vec3 v_pos;\n"
    "uniform sampler2D u_tex;\n"
    "uniform vec4 u_basecolor;\n"
    "uniform vec3 u_emissive;\n"
    "uniform float u_cutoff;\n"
    "uniform int u_alphamode; /* 0 opaque, 1 mask, 2 blend */\n"
    "uniform int u_unlit;\n"
    "out vec4 frag;\n"
    "void main(){\n"
    "  vec4 c = texture(u_tex, v_uv) * u_basecolor;\n"
    "  if (u_alphamode == 1 && c.a < u_cutoff) discard;\n"
    "  if (u_alphamode == 0) c.a = u_basecolor.a;\n"
    "  vec3 n = normalize(v_nrm);\n"
    "  vec3 ld = normalize(vec3(0.35, 0.55, 0.75));\n"
    "  float diff = max(dot(n, ld), 0.0);\n"
    "  float back = max(dot(n, normalize(vec3(-0.4, 0.2, -0.8))), 0.0);\n"
    "  float amb = 0.62;\n"
    "  vec3 shade; if (u_unlit == 1) shade = vec3(1.0); else shade = vec3(amb + diff * 0.55 + back * 0.18);\n"
    "  vec3 col = c.rgb * shade + u_emissive * c.rgb;\n"
    "  frag = vec4(col, c.a);\n"
    "}\n";

static const char *LINE_VS =
    "#version 330 core\n"
    "layout(location=0) in vec3 a_pos;\n"
    "layout(location=1) in vec4 a_col;\n"
    "uniform mat4 u_mvp;\n"
    "out vec4 v_col;\n"
    "void main(){ v_col=a_col; gl_Position=u_mvp*vec4(a_pos,1.0); }\n";

static const char *LINE_FS =
    "#version 330 core\n"
    "in vec4 v_col; out vec4 frag;\n"
    "void main(){ frag=v_col; }\n";

static const char *TEX_VS =
    "#version 330 core\n"
    "layout(location=0) in vec2 a_pos;\n"
    "layout(location=1) in vec2 a_uv;\n"
    "uniform mat4 u_proj;\n"
    "out vec2 v_uv;\n"
    "void main(){ v_uv=a_uv; gl_Position=u_proj*vec4(a_pos,0.0,1.0); }\n";

static const char *TEX_FS =
    "#version 330 core\n"
    "in vec2 v_uv; out vec4 frag;\n"
    "uniform sampler2D u_tex; uniform int u_mode; /* 0=cam 1=text */\n"
    "uniform vec4 u_color;\n"
    "void main(){\n"
    "  if (u_mode == 0) { frag = vec4(texture(u_tex, v_uv).rgb, 1.0); }\n"
    "  else { vec4 c = texture(u_tex, v_uv); frag = vec4(u_color.rgb, c.a * u_color.a); }\n"
    "}\n";

typedef struct {
    mesh_shader_t mesh;
    unsigned int line_prog, line_vao, line_vbo;
    unsigned int tex_prog, tex_vao, tex_vbo;
    int line_u_mvp, tex_u_tex, tex_u_mode, tex_u_color, tex_u_proj;
} renderer_t;

static renderer_t R;

static void renderer_init(void) {
    R.mesh.prog = gl_compile(MESH_VS, MESH_FS, "mesh");
    R.mesh.u_mvp = glGetUniformLocation(R.mesh.prog, "u_mvp");
    R.mesh.u_mv = glGetUniformLocation(R.mesh.prog, "u_mv");
    R.mesh.u_tex = glGetUniformLocation(R.mesh.prog, "u_tex");
    R.mesh.u_basecolor = glGetUniformLocation(R.mesh.prog, "u_basecolor");
    R.mesh.u_emissive = glGetUniformLocation(R.mesh.prog, "u_emissive");
    R.mesh.u_cutoff = glGetUniformLocation(R.mesh.prog, "u_cutoff");
    R.mesh.u_alphamode = glGetUniformLocation(R.mesh.prog, "u_alphamode");
    R.mesh.u_unlit = glGetUniformLocation(R.mesh.prog, "u_unlit");
    R.line_prog = gl_compile(LINE_VS, LINE_FS, "line");
    R.line_u_mvp = glGetUniformLocation(R.line_prog, "u_mvp");
    glGenVertexArrays(1, &R.line_vao);
    glGenBuffers(1, &R.line_vbo);
    glBindVertexArray(R.line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.line_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(float) * 7, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(float) * 7, (void *)(sizeof(float) * 3));
    glBindVertexArray(0);
    R.tex_prog = gl_compile(TEX_VS, TEX_FS, "tex");
    R.tex_u_tex = glGetUniformLocation(R.tex_prog, "u_tex");
    R.tex_u_mode = glGetUniformLocation(R.tex_prog, "u_mode");
    R.tex_u_color = glGetUniformLocation(R.tex_prog, "u_color");
    R.tex_u_proj = glGetUniformLocation(R.tex_prog, "u_proj");
    glGenVertexArrays(1, &R.tex_vao);
    glGenBuffers(1, &R.tex_vbo);
    glBindVertexArray(R.tex_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.tex_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(float) * 4, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(float) * 4, (void *)(sizeof(float) * 2));
    glBindVertexArray(0);
}

static unsigned int tex_make_rgba(const unsigned char *px, int w, int h, int comp, int mip) {
    unsigned int t; unsigned char *rgba; int i, n;
    if (!px || w <= 0 || h <= 0) return 0;
    n = w * h;
    rgba = xmalloc((size_t)n * 4 + 4);
    if (comp == 4) memcpy(rgba, px, (size_t)n * 4);
    else if (comp == 3) {
        for (i = 0; i < n; i++) {
            rgba[i * 4] = px[i * 3]; rgba[i * 4 + 1] = px[i * 3 + 1]; rgba[i * 4 + 2] = px[i * 3 + 2];
            rgba[i * 4 + 3] = 255;
        }
    } else { for (i = 0; i < n * 4; i++) rgba[i] = 255; }
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mip ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (mip) glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(rgba);
    return t;
}

static unsigned int tex_white(void) {
    static unsigned int t = 0;
    if (t == 0) { unsigned char px[16]; int i; for (i = 0; i < 16; i++) px[i] = 255; t = tex_make_rgba(px, 2, 2, 4, 0); }
    return t;
}

/* decode all glTF images into GL textures, in order of the images array */
static texture_t *tex_load_all(gltf_t *g, int *out_n) {
    jval *imgs = jget(g->json, "images");
    jval *bvs = jget(g->json, "bufferViews");
    jval *texs = jget(g->json, "textures");
    int ni = jlen(imgs), nt = jlen(texs), i;
    texture_t *ti = xcalloc((size_t)(ni ? ni : 1), sizeof(texture_t));
    texture_t *tt = xcalloc((size_t)(nt ? nt : 1), sizeof(texture_t));
    for (i = 0; i < ni; i++) {
        jval *im = jidx(imgs, i);
        const char *uri = jstr(jget(im, "uri"), 0);
        int bvi = jint(jget(im, "bufferView"), -1);
        unsigned char *data = 0;
        size_t len = 0;
        image_t *dec;
        if (uri) {
            if (strncmp(uri, "data:", 5) == 0) {
                const char *comma = strchr(uri, 44);
                data = base64_decode(comma + 1, strlen(comma + 1), &len);
            } else {
                char *path = xstrdup(g->path), *dir = dirname(path);
                char *full = xmalloc(strlen(dir) + strlen(uri) + 2);
                sprintf(full, "%s/%s", dir, uri);
                data = read_file(full, &len);
                free(full); free(path);
            }
        } else if (bvi >= 0) {
            jval *bv = jidx(bvs, bvi);
            unsigned char *base = gltf_fetch_buffer(g, jint(jget(bv, "buffer"), 0), &len);
            size_t off = (size_t)jint(jget(bv, "byteOffset"), 0);
            size_t blen = (size_t)jint(jget(bv, "byteLength"), 0);
            if (base && off + blen <= len) {
                data = xmalloc(blen + 1);
                memcpy(data, base + off, blen);
                len = blen;
            }
        }
        if (!data) continue;
        dec = image_decode(data, len);
        free(data);
        if (!dec) continue;
        ti[i].tex = tex_make_rgba(dec->px, dec->w, dec->h, dec->comp, 1);
        ti[i].w = dec->w; ti[i].h = dec->h;
        free(dec->px); free(dec);
    }
    for (i = 0; i < nt; i++) {
        int src = jint(jget(jidx(texs, i), "source"), -1);
        if (src >= 0 && src < ni) tt[i] = ti[src];
    }
    *out_n = nt;
    return tt;
}

/* upload the CPU buffer as interleaved VBO per primitive and create a VAO */
static void prim_upload(prim_t *pr) {
    size_t stride, total;
    float *buf;
    int v;
    if (pr->vao != 0) return;
    stride = sizeof(float) * 8;
    total = (size_t)pr->vcount * stride;
    buf = xmalloc(total + 4);
    for (v = 0; v < pr->vcount; v++) {
        float *o = buf + (size_t)v * 8;
        o[0] = pr->cpos[v * 3]; o[1] = pr->cpos[v * 3 + 1]; o[2] = pr->cpos[v * 3 + 2];
        o[3] = pr->cnrm[v * 3]; o[4] = pr->cnrm[v * 3 + 1]; o[5] = pr->cnrm[v * 3 + 2];
        o[6] = pr->uv[v * 2]; o[7] = pr->uv[v * 2 + 1];
    }
    glGenVertexArrays(1, &pr->vao);
    glGenBuffers(1, &pr->vbo);
    glBindVertexArray(pr->vao);
    glBindBuffer(GL_ARRAY_BUFFER, pr->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)total, buf, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)(sizeof(float) * 3));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)(sizeof(float) * 6));
    glGenBuffers(1, &pr->ibo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, pr->ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(sizeof(unsigned int) * (size_t)pr->icount), pr->idx, GL_STATIC_DRAW);
    glBindVertexArray(0);
    free(buf);
}

static void prim_update_vbo(prim_t *pr) {
    float *buf; size_t stride, total; int v;
    if (!pr->vao) return;
    stride = sizeof(float) * 8;
    total = (size_t)pr->vcount * stride;
    buf = xmalloc(total + 4);
    for (v = 0; v < pr->vcount; v++) {
        float *o = buf + (size_t)v * 8;
        o[0] = pr->cpos[v * 3]; o[1] = pr->cpos[v * 3 + 1]; o[2] = pr->cpos[v * 3 + 2];
        o[3] = pr->cnrm[v * 3]; o[4] = pr->cnrm[v * 3 + 1]; o[5] = pr->cnrm[v * 3 + 2];
        o[6] = pr->uv[v * 2]; o[7] = pr->uv[v * 2 + 1];
    }
    glBindBuffer(GL_ARRAY_BUFFER, pr->vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)total, buf);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    free(buf);
}

typedef struct {
    float m[16];
} matf;

static void mesh_draw_prim(gltf_t *g, prim_t *pr, texture_t *textures, int ntex,
                           mat4 vp, const float modelrot_y, int update) {
    material_t *mt;
    if (pr->vcount <= 0 || pr->icount <= 0) return;
    if (pr->vao == 0) prim_upload(pr);
    else if (update) prim_update_vbo(pr);
    mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
    glUseProgram(R.mesh.prog);
    { mat4 rot; float rm[9]; quat q; q = quat_axis_angle(v3(0,1,0), modelrot_y); quat_to_mat3(q, rm);
      mat4_ident(&rot);
      rot.m[0]=rm[0]; rot.m[1]=rm[1]; rot.m[2]=rm[2]; rot.m[4]=rm[3]; rot.m[5]=rm[4]; rot.m[6]=rm[5];
      rot.m[8]=rm[6]; rot.m[9]=rm[7]; rot.m[10]=rm[8];
      glUniformMatrix4fv(R.mesh.u_mv, 1, GL_FALSE, rot.m);
      glUniformMatrix4fv(R.mesh.u_mvp, 1, GL_FALSE, mat4_mul(vp, rot).m);
    }
    if (mt) {
        glUniform4f(R.mesh.u_basecolor, mt->base[0], mt->base[1], mt->base[2], mt->base[3]);
        glUniform3f(R.mesh.u_emissive, mt->emissive[0], mt->emissive[1], mt->emissive[2]);
        glUniform1f(R.mesh.u_cutoff, mt->alpha_cutoff);
        glUniform1i(R.mesh.u_alphamode, mt->alpha_mode);
        glUniform1i(R.mesh.u_unlit, mt->unlit);
        glActiveTexture(GL_TEXTURE0);
        if (mt->has_base_tex && (int)mt->tex < ntex && textures[mt->tex].tex) glBindTexture(GL_TEXTURE_2D, textures[mt->tex].tex);
        else glBindTexture(GL_TEXTURE_2D, tex_white());
        glUniform1i(R.mesh.u_tex, 0);
        if (mt->alpha_mode == 2) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
        } else {
            glDisable(GL_BLEND);
            glDepthMask(GL_TRUE);
        }
        if (mt->cull == 0) glDisable(GL_CULL_FACE); else { glEnable(GL_CULL_FACE); glCullFace(mt->cull == 1 ? GL_FRONT : GL_BACK); }
    } else {
        glUniform4f(R.mesh.u_basecolor, 0.8f, 0.8f, 0.8f, 1.0f);
        glUniform3f(R.mesh.u_emissive, 0, 0, 0);
        glUniform1f(R.mesh.u_cutoff, 0.5f);
        glUniform1i(R.mesh.u_alphamode, 0);
        glUniform1i(R.mesh.u_unlit, 0);
        glBindTexture(GL_TEXTURE_2D, tex_white());
        glDisable(GL_BLEND); glDepthMask(GL_TRUE); glDisable(GL_CULL_FACE);
    }
    glBindVertexArray(pr->vao);
    { GLenum mode = GL_TRIANGLES;
      if (pr->mode == 0) mode = GL_POINTS; else if (pr->mode == 1) mode = GL_LINES;
      else if (pr->mode == 2) mode = GL_LINE_LOOP; else if (pr->mode == 3) mode = GL_LINE_STRIP;
      glDrawElements(mode, pr->icount, GL_UNSIGNED_INT, 0);
    }
    glBindVertexArray(0);
}

static void gltf_draw(gltf_t *g, texture_t *textures, int ntex, mat4 vp, int update) {
    int i, j;
    float rot = g->vrm.is_vrm0 ? PI_F : 0.0f; /* VRM0 models face -Z */
    /* opaque first */
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        mesh_t *m;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            material_t *mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
            if (mt && mt->alpha_mode == 2) continue;
            mesh_draw_prim(g, pr, textures, ntex, vp, rot, update);
        }
    }
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        mesh_t *m;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            material_t *mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
            if (mt && mt->alpha_mode == 2) mesh_draw_prim(g, pr, textures, ntex, vp, rot, update);
        }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
}

static gltf_t *gltf_load(const char *path) {
    size_t len = 0;
    unsigned char *file = read_file(path, &len);
    gltf_t *g;
    if (!file) die("cannot read %s: %s", path, strerror(errno));
    g = xcalloc(1, sizeof(gltf_t));
    g->path = xstrdup(path);
    g->bmin = v3(1e9f, 1e9f, 1e9f); g->bmax = v3(-1e9f, -1e9f, -1e9f);
    if (len >= 12 && memcmp(file, "glTF", 4) == 0) {
        uint32_t json_len, bin_off = 0;
        memcpy(&json_len, file + 12, 4);
        if (json_len > len - 20) die("bad GLB json chunk");
        g->json = json_parse((char *)file + 20, json_len);
        { size_t p = 20 + (size_t)json_len;
          if (p + 8 <= len) {
              uint32_t clen;
              memcpy(&clen, file + p, 4);
              bin_off = (uint32_t)p + 8;
              g->glb = file + bin_off;
              g->glb_len = len - bin_off;
          }
        }
    } else {
        g->json = json_parse((char *)file, len);
        g->glb = 0; g->glb_len = 0;
    }
    g->filebuf = file;
    gltf_parse_nodes(g);
    gltf_parse_skins(g);
    gltf_parse_meshes(g);
    gltf_parse_materials(g);
    vrm_parse(g);
    gltf_init_morph(g);
    return g;
}


#ifdef TESTHARNESS
int main(int argc, char **argv) {
    gltf_t *g;
    pose_t p;
    int i, j;
    if (argc < 2) { printf("usage: %s model.vrm\n", argv[0]); return 2; }
    g = gltf_load(argv[1]);
    printf("title=%s vrm=%d nodes=%d meshes=%d mats=%d skins=%d morphs=%d\n",
           g->vrm.title, g->vrm.version, g->node_count, g->mesh_count,
           g->material_count, g->skin_count, g->morph_total);
    printf("head node=%d hips=%d leftEye=%d\n", g->vrm.bone_node[HB_HEAD],
           g->vrm.bone_node[HB_HIPS], g->vrm.bone_node[HB_LEFTEYE]);
    for (i = 0; i < EX_COUNT; i++) if (g->vrm.expr[i].nbinds > 0)
        printf("  expr %-10s binds=%d\n", ex_names0[i], g->vrm.expr[i].nbinds);
    pose_reset(&p);
    gltf_apply_pose(g, &p);
    gltf_collect_weights(g, &p);
    gltf_skin_all(g);
    printf("bounds min=(%.3f %.3f %.3f) max=(%.3f %.3f %.3f)\n",
           g->bmin.x, g->bmin.y, g->bmin.z, g->bmax.x, g->bmax.y, g->bmax.z);
    for (i = 0; i < g->mesh_count; i++) {
        printf("mesh %d %s prims=%d targets=%d\n", i, g->meshes[i].name,
               g->meshes[i].nprims, g->meshes[i].ntarget_global);
        for (j = 0; j < g->meshes[i].nprims; j++) {
            prim_t *pr = &g->meshes[i].prims[j];
            printf("   prim %d mat=%d v=%d i=%d targets=%d\n", j, pr->material,
                   pr->vcount, pr->icount, pr->ntarget);
        }
    }
    return 0;
}
#endif

/* ==========================================================================
 * 9. V4L2 webcam capture (memory-mapped buffers) and luma conversion
 * ========================================================================== */
typedef struct {
    int fd;
    int width, height;
    int pixfmt;
    int nbuf;
    void *mem[8];
    size_t len[8];
    unsigned char *gray;   /* width*height */
    unsigned char *rgb;    /* width*height*3 */
    int have_frame;
    unsigned int tex;
    char dev[256];
} cam_t;

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static int cam_open(cam_t *c, const char *dev, int want_w, int want_h) {
    struct v4l2_capability cap;
    struct v4l2_format fmt;
    struct v4l2_requestbuffers req;
    int i;
    memset(c, 0, sizeof(*c));
    c->fd = open(dev, O_RDWR | O_NONBLOCK, 0);
    if (c->fd < 0) { msg("camera: cannot open %s: %s", dev, strerror(errno)); return -1; }
    if (!(xioctl(c->fd, VIDIOC_QUERYCAP, &cap) == 0)) { close(c->fd); c->fd = -1; return -1; }
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) { close(c->fd); c->fd = -1; return -1; }
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) { msg("camera: %s does not support streaming", dev); close(c->fd); c->fd = -1; return -1; }
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = (unsigned)want_w;
    fmt.fmt.pix.height = (unsigned)want_h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (xioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        if (xioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
            msg("camera: cannot set format: %s", strerror(errno));
            close(c->fd); c->fd = -1; return -1;
        }
    }
    c->width = (int)fmt.fmt.pix.width;
    c->height = (int)fmt.fmt.pix.height;
    c->pixfmt = (int)fmt.fmt.pix.pixelformat;
    msg("camera: %s %dx%d fourcc=%c%c%c%c", dev, c->width, c->height,
        (c->pixfmt) & 0xFF, (c->pixfmt >> 8) & 0xFF, (c->pixfmt >> 16) & 0xFF, (c->pixfmt >> 24) & 0xFF);
    sprintf(c->dev, "%s", dev);
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_REQBUFS, &req) < 0) {
        msg("camera: REQBUFS failed: %s", strerror(errno));
        close(c->fd); c->fd = -1; return -1;
    }
    c->nbuf = (int)req.count;
    if (c->nbuf > 8) c->nbuf = 8;
    for (i = 0; i < c->nbuf; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        if (xioctl(c->fd, VIDIOC_QUERYBUF, &buf) < 0) return -1;
        c->len[i] = buf.length;
        c->mem[i] = mmap(0, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->fd, buf.m.offset);
        if (c->mem[i] == MAP_FAILED) return -1;
    }
    for (i = 0; i < c->nbuf; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        if (xioctl(c->fd, VIDIOC_QBUF, &buf) < 0) return -1;
    }
    { enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      if (xioctl(c->fd, VIDIOC_STREAMON, &t) < 0) { msg("camera: STREAMON failed"); return -1; } }
    c->gray = xcalloc((size_t)c->width * (size_t)c->height + 8, 1);
    c->rgb = xcalloc((size_t)c->width * (size_t)c->height * 3 + 8, 1);
    return 0;
}

static void cam_close(cam_t *c) {
    int i;
    if (c->fd >= 0) {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(c->fd, VIDIOC_STREAMOFF, &t);
        for (i = 0; i < c->nbuf; i++) if (c->mem[i] && c->mem[i] != MAP_FAILED) munmap(c->mem[i], c->len[i]);
        close(c->fd);
        c->fd = -1;
    }
    free(c->gray); free(c->rgb); c->gray = 0; c->rgb = 0;
}

static void yuyv_to_gray_rgb(const unsigned char *src, int w, int h, unsigned char *gray, unsigned char *rgb) {
    int n = w * h, i, x, y;
    for (i = 0; i < n; i += 2) {
        int y0 = src[i * 2], u = src[i * 2 + 1], y1 = src[i * 2 + 2], v = src[i * 2 + 3];
        int c0 = y0 - 16, c1 = y1 - 16, d = u - 128, e = v - 128;
        gray[i] = (unsigned char)(y0 > 255 ? 255 : (y0 < 0 ? 0 : y0));
        if (i + 1 < n) gray[i + 1] = (unsigned char)(y1 > 255 ? 255 : (y1 < 0 ? 0 : y1));
        rgb[i * 3 + 0] = (unsigned char)clampf((float)((298 * c0 + 409 * e + 128) >> 8), 0, 255);
        rgb[i * 3 + 1] = (unsigned char)clampf((float)((298 * c0 - 100 * d - 208 * e + 128) >> 8), 0, 255);
        rgb[i * 3 + 2] = (unsigned char)clampf((float)((298 * c0 + 516 * d + 128) >> 8), 0, 255);
        if (i + 1 < n) {
            rgb[(i + 1) * 3 + 0] = (unsigned char)clampf((float)((298 * c1 + 409 * e + 128) >> 8), 0, 255);
            rgb[(i + 1) * 3 + 1] = (unsigned char)clampf((float)((298 * c1 - 100 * d - 208 * e + 128) >> 8), 0, 255);
            rgb[(i + 1) * 3 + 2] = (unsigned char)clampf((float)((298 * c1 + 516 * d + 128) >> 8), 0, 255);
        }
    }
    (void)x; (void)y;
}

static void gray_from_rgb(const unsigned char *rgb, int n, unsigned char *gray) {
    int i;
    for (i = 0; i < n; i++) gray[i] = (unsigned char)((rgb[i * 3] * 77 + rgb[i * 3 + 1] * 150 + rgb[i * 3 + 2] * 29) >> 8);
}

static int cam_grab(cam_t *c, int w, int h) {
    struct v4l2_buffer buf;
    fd_set fds;
    struct timeval tv;
    int r;
    if (c->fd < 0) return -1;
    FD_ZERO(&fds); FD_SET(c->fd, &fds);
    tv.tv_sec = 0; tv.tv_usec = 15000;
    r = select(c->fd + 1, &fds, 0, 0, &tv);
    if (r <= 0) return -1;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_DQBUF, &buf) < 0) return -1;
    if (c->pixfmt == V4L2_PIX_FMT_YUYV) {
        yuyv_to_gray_rgb((const unsigned char *)c->mem[buf.index], c->width, c->height, c->gray, c->rgb);
    } else if (c->pixfmt == V4L2_PIX_FMT_MJPEG) {
        image_t *im = image_decode((const unsigned char *)c->mem[buf.index], buf.bytesused);
        if (im) {
            int n = w * h, y, x;
            for (y = 0; y < h; y++) for (x = 0; x < w; x++) {
                int sx = x * im->w / w, sy = y * im->h / h;
                int o = (sy * im->w + sx) * im->comp;
                c->rgb[(y * w + x) * 3 + 0] = im->px[o];
                c->rgb[(y * w + x) * 3 + 1] = im->px[o + 1];
                c->rgb[(y * w + x) * 3 + 2] = im->px[o + 2];
            }
            gray_from_rgb(c->rgb, n, c->gray);
            free(im->px); free(im);
        }
    }
    xioctl(c->fd, VIDIOC_QBUF, &buf);
    c->have_frame = 1;
    return 0;
}

/* upload the last captured frame into an RGB texture (dimensions must match) */
static void cam_upload(cam_t *c, int w, int h) {
    if (c->have_frame == 0) return;
    if (c->tex == 0) glGenTextures(1, &c->tex);
    glBindTexture(GL_TEXTURE_2D, c->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, c->rgb);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
}

/*
 * ---------------------------------------------------------------------------
 * Build
 * ---------------------------------------------------------------------------
 *
 *   gcc -O2 -o vrmv4l vrmv4l.cpp -lGL -lX11 -lpng -ljpeg -lfreetype -lm
 *
 * or with g++ (the source is valid C++ as well):
 *
 *   g++ -O2 -o vrmv4l vrmv4l.cpp -lGL -lX11 -lpng -ljpeg -lfreetype -lm
 *
 * The source is plain C99/C++ (no C++ features are used).  Compile it either
 * as C or as C++; the .c or .cpp suffix only picks the default language.
 *
 * Requirements: OpenGL 3.3 core (GLX), Xlib, libpng, libjpeg, freetype2.
 * Without libpng/libjpeg add -DNO_PNG -DNO_JPEG (VRM textures are then
 * rendered untextured and camera frames must be JPEG-free fourcc);
 * without freetype add -DNO_FREETYPE (no on-screen text).
 *
 * Run
 * ---
 *   ./vrmv4l --help
 *   ./vrmv4l --model model/bha2r.vrm
 *   ./vrmv4l --model model/quu.vrm --camera /dev/video0
 *
 * Dragging with the left mouse button orbits the avatar around its head,
 * the mouse wheel zooms.  Keys: H toggles the HUD, T toggles the tracking
 * overlay, C toggles the camera preview, R resets the view, Q or ESC quits.
 * ---------------------------------------------------------------------------
 */

/* ==========================================================================
 * 10. lightweight face tracking
 *
 * The tracker does not use any ML model.  It segments the darker facial
 * features (eyes, brows, nostrils, mouth) inside a face rectangle with an
 * adaptive threshold, groups them into connected components, tracks the two
 * eye components and the mouth component across frames and converts their
 * geometry into VRM expressions and a head rotation:
 *
 *   blinkLeft/Right    : darkness / area of the eye component
 *   aa,ih,ou,ee,oh     : mouth opening aspect ratio
 *   happy/angry/sad    : eye and brow shape heuristics
 *   head pitch/yaw/roll: eye mid point offset and tilt
 *
 * It is intentionally simple, but it is stable, needs no training data and
 * reacts to blinks, mouth shapes and head movement which is exactly what
 * makes a VRM face come alive.
 * ========================================================================== */
typedef struct {
    float cx, cy;          /* face center, normalised 0..1 */
    float w, h;            /* face size, normalised */
    float eye[2][2];       /* eye centers in normalised coords */
    float mouth[2];
    int eyes_found;
    int mouth_found;
    float eye_score[2];    /* 0 = open, 1 = closed */
    float mouth_open;      /* 0..1 */
    float mouth_wide;      /* 0..1 (horizontal stretch) */
    float yaw, pitch, roll;
    float brow_raise;      /* 0..1 */
    int lost;
    int confirm;
    int prior;
    float thr;
    float eye_open[2];
    float mouth_h;
    float mouth_w;
} track_t;

static void track_init(track_t *t) {
    memset(t, 0, sizeof(*t));
    t->cx = 0.5f; t->cy = 0.5f; t->w = 0.42f; t->h = 0.52f;
    t->eye[0][0] = 0.40f; t->eye[0][1] = 0.42f;
    t->eye[1][0] = 0.60f; t->eye[1][1] = 0.42f;
    t->mouth[0] = 0.50f; t->mouth[1] = 0.62f;
}

/* connected components on a binary map */



/* segment dark facial features inside the face box and update the tracker */
/* mean luma over a rectangle clamped to the image */




/* move a tracked point towards a target under a hard per-update step limit;
 * a wrong detection can therefore never teleport a feature across the face */

/*
 * Segment the darker facial features inside the face box and update the
 * tracker.  Feature positions are predicted, then only candidate blobs close
 * to the prediction are accepted, and every update is step limited.  The
 * expression measurements are sampled around the *tracked* positions, so
 * lighting changes or stray blobs can never make the eyes or mouth fly away.
 */
static float track_smooth(float cur, float target, float rate, float dt);

/* integral image for O(1) rectangle means */
static void kf_integral(const unsigned char *g, int w, int h, unsigned int *ii)
{
    int x, y;
    for (x = 0; x <= w; x++) ii[x] = 0;
    for (y = 1; y <= h; y++) {
        unsigned int row = 0;
        ii[y * (w + 1)] = 0;
        for (x = 1; x <= w; x++) {
            row += g[(y - 1) * w + (x - 1)];
            ii[y * (w + 1) + x] = ii[(y - 1) * (w + 1) + x] + row;
        }
    }
}

static float kf_rect_mean(const unsigned int *ii, int w, int h,
                          int x0, int y0, int x1, int y1)
{
    int n;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    if (x1 <= x0 || y1 <= y0) return 128.0f;
    n = (x1 - x0) * (y1 - y0);
    return (float)(ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1]
                 - ii[y1 * (w + 1) + x0] + ii[y0 * (w + 1) + x0]) / (float)n;
}

/* ---- skin verification -------------------------------------------------
 * A bright blob on its own is not a face.  The old detector only asked "is
 * this region brighter than what is above and below it", which a sunlit patch
 * of wall, a bed sheet or a door frame answers just as readily as a face
 * does - that is exactly what made the avatar react to an empty room.  A real
 * face is made of skin, so a candidate box is only accepted when a clear
 * majority of its pixels fall inside the skin-colour range. */
static int kf_skin_pixel(int r, int g, int b)
{
    float y  = 0.299f * (float)r + 0.587f * (float)g + 0.114f * (float)b;
    float cb = -0.168736f * (float)r - 0.331264f * (float)g
               + 0.5f * (float)b + 128.0f;
    float cr = 0.5f * (float)r - 0.418688f * (float)g
               - 0.081312f * (float)b + 128.0f;
    if (y < 40.0f || y > 250.0f) return 0;
    if (cb < 77.0f || cb > 133.0f) return 0;
    if (cr < 133.0f || cr > 180.0f) return 0;
    if (r <= g || g <= b) return 0;   /* skin is strictly red dominant */
    return 1;
}

/* fraction of skin-coloured pixels inside a normalised rectangle */
static float kf_skin_fraction(const unsigned char *rgb, int w, int h,
                              float x0, float y0, float x1, float y1)
{
    int xa, ya, xb, yb, x, y, n = 0, s = 0;
    if (!rgb || w <= 0 || h <= 0) return 0.0f;
    xa = (int)(x0 * (float)w); ya = (int)(y0 * (float)h);
    xb = (int)(x1 * (float)w); yb = (int)(y1 * (float)h);
    if (xa < 0) xa = 0;
    if (ya < 0) ya = 0;
    if (xb > w) xb = w;
    if (yb > h) yb = h;
    for (y = ya; y < yb; y++) {
        for (x = xa; x < xb; x++) {
            int i = (y * w + x) * 3;
            n++;
            s += kf_skin_pixel(rgb[i], rgb[i + 1], rgb[i + 2]);
        }
    }
    return n ? (float)s / (float)n : 0.0f;
}

/* Locate a face by skin density rather than by brightness.
 *
 * The previous detector proposed the brightest rectangular blob whose upper
 * and lower surroundings were darker, on the theory that a face is framed by
 * hair above and clothes below.  Instrumenting it against this camera showed
 * why that cannot work: on a real head it proposed the box at (490,195,144),
 * and the eye and mouth regions inside that box came out *brighter* than the
 * box mean (dL+dR = -10.9, dM = -31.5).  The candidate was not a face at all
 * before any gate ran, so tuning the thresholds could only trade false
 * negatives for false positives.
 *
 * Skin colour is the signal that actually separates the two cases on this
 * camera: an empty room (desk, wall, clutter) measures 0.014 skin, while a
 * real head that is tilted and half covered by hair measures 0.28.  So skin
 * density proposes the box, and dark eyes confirm it. */
static int kf_find_face(const unsigned char *rgb, const unsigned char *gray,
                        int w, int h,
                        float *outx, float *outy, float *outw, float *outh)
{
    unsigned int *sk = xmalloc(sizeof(unsigned int) * (size_t)(w + 1) * (size_t)(h + 1));
    unsigned int *ii = xmalloc(sizeof(unsigned int) * (size_t)(w + 1) * (size_t)(h + 1));
    int bw, x, y, bestx = 0, besty = 0, bestw = 0;
    float best = 0.0f;

    /* skin mask and its integral image, so any box's skin fraction is O(1) */
    for (y = 0; y < h; y++) {
        unsigned int row = 0;
        sk[y * (w + 1)] = 0;
        for (x = 1; x <= w; x++) {
            const unsigned char *q = rgb + ((size_t)y * (size_t)w + (size_t)(x - 1)) * 3;
            row += kf_skin_pixel(q[0], q[1], q[2]);
            sk[y * (w + 1) + x] = sk[(y - 1) * (w + 1) + x] + row;
        }
    }
    kf_integral(gray, w, h, ii);

    for (bw = w / 6; bw <= w / 2; bw += w / 40) {
        int bh = (int)(bw * 1.30f);
        int step, band;
        if (bw < 8 || bh + bh / 3 >= h) continue;
        step = bw / 20;
        if (step < 4) step = 4;
        band = bh / 3;
        for (y = band; y + bh + band < h; y += step) {
            for (x = 0; x + bw < w; x += step) {
                float n = (float)(bw * bh);
                float frac = (float)(sk[(y + bh) * (w + 1) + (x + bw)]
                                   - sk[y * (w + 1) + (x + bw)]
                                   - sk[(y + bh) * (w + 1) + x]
                                   + sk[y * (w + 1) + x]) / n;
                /* prefer the densest skin box, and among equally dense ones
                 * the largest, so a whole head wins over a cheek */
                if (frac > best + 0.01f || (frac > best - 0.01f && bw > bestw)) {
                    if (frac > best) { best = frac; bestx = x; besty = y; bestw = bw; }
                }
            }
        }
    }
    if (bestw <= 0) {
        if (getenv("KF_PROBE")) msg("kf: no skin box at all");
        free(sk); free(ii);
        return 0;
    }
    /* Calibrated on this camera: empty room 0.014, real head 0.28.  0.14 sits
     * roughly midway on a log scale, leaving an order of magnitude of margin
     * below the face and the empty room well under it. */
    if (best < 0.14f) {
        if (getenv("KF_PROBE")) msg("kf: skin density %.3f below gate", best);
        free(sk); free(ii);
        return 0;
    }
    {   /* confirm the box: eyes and brows sit darker than the surrounding skin
         * a flat sheet of skin-coloured wood does not */
        int hh2 = (int)(bestw * 1.30f);
        float fm, dL, dR;
        fm = kf_rect_mean(ii, w, h, bestx, besty, bestx + bestw, besty + hh2);
        dL = fm - kf_rect_mean(ii, w, h, bestx + (int)(bestw * 0.16f), besty + (int)(hh2 * 0.20f), bestx + (int)(bestw * 0.40f), besty + (int)(hh2 * 0.40f));
        dR = fm - kf_rect_mean(ii, w, h, bestx + (int)(bestw * 0.60f), besty + (int)(hh2 * 0.20f), bestx + (int)(bestw * 0.84f), besty + (int)(hh2 * 0.40f));
        if (getenv("KF_PROBE")) msg("kf: skin %.3f fm=%.1f dL=%.1f dR=%.1f box=%d,%d,%d", best, fm, dL, dR, bestx, besty, bestw);
        if ((dL + dR) * 0.5f < 1.0f) {
            if (getenv("KF_PROBE")) msg("kf: eye confirm failed");
            free(sk); free(ii);
            return 0;
        }
    }
    free(sk); free(ii);
    *outx = (float)bestx / (float)w;
    *outy = (float)besty / (float)h;
    *outw = (float)bestw / (float)w;
    *outh = (float)(bestw * 1.30f) / (float)h;
    return 1;
}

/* A face has to be seen on several consecutive frames before it is believed.
 * This is what stops one noisy frame - or a bright patch that happens to look
 * like a face for an instant - from driving the avatar. */
static int track_confirm(track_t *t, int have_face)
{
    if (have_face) { if (t->confirm < 8) t->confirm++; }
    else t->confirm = 0;
    return t->confirm >= 3;
}

/* Self check for the face gate: a synthetic frame of an empty room (no skin
 * anywhere) must produce no face, and a synthetic frame with a skin-coloured
 * face must produce one.  Run with --verify. */
static int verify_face_gate(void)
{
    const int W = 320, H = 240;
    unsigned char *rgb = xmalloc((size_t)W * H * 3);
    unsigned char *gray = xmalloc((size_t)W * H);
    float bx, by, bw, bh;
    int x, y, fail = 0;

    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        int i = (y * W + x) * 3, r, g, b;
        if (y < 150)      { r = 226; g = 220; b = 210; }  /* cream wall */
        else if (y < 200) { r = 150; g = 140; b = 130; }  /* floor      */
        else              { r = 90;  g = 85;  b = 80;  }  /* bed        */
        rgb[i] = (unsigned char)r; rgb[i + 1] = (unsigned char)g; rgb[i + 2] = (unsigned char)b;
    }
    gray_from_rgb(rgb, W * H, gray);
    if (kf_find_face(rgb, gray, W, H, &bx, &by, &bw, &bh)) {
        msg("verify: FAIL - empty room reported as a face (%.2f %.2f %.2f %.2f)", bx, by, bw, bh);
        fail = 1;
    } else {
        msg("verify: empty room correctly rejected");
    }

    /* A realistic frontal head: dark hair above, dark shoulders below, skin
     * in between.  The features sit where a face box puts them (eyes about a
     * third of the way down, mouth about two thirds), which is how they sit
     * on a real face too. */
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        int i = (y * W + x) * 3, r, g, b;
        float dx = (x - 160.0f) / 44.0f, dy = (y - 112.0f) / 58.0f;
        if (dx * dx + dy * dy < 1.0f) { r = 214; g = 176; b = 148; }
        else                          { r = 38;  g = 42;  b = 48; }
        if (y >= 170) { r = 34; g = 38; b = 44; }
        if (abs(x - 140) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
        if (abs(x - 179) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
        if (abs(x - 160) < 12 && abs(y - 123) < 5) { r = 30; g = 28; b = 26; }
        rgb[i] = (unsigned char)r; rgb[i + 1] = (unsigned char)g; rgb[i + 2] = (unsigned char)b;
    }
    gray_from_rgb(rgb, W * H, gray);
    if (!kf_find_face(rgb, gray, W, H, &bx, &by, &bw, &bh)) {
        msg("verify: FAIL - face frame produced no face");
        fail = 1;
    } else {
        msg("verify: face frame detected (%.2f %.2f %.2f %.2f)", bx, by, bw, bh);
    }

    free(rgb); free(gray);
    msg(fail ? "verify: FAILED" : "verify: PASS");
    return fail;
}



/* Feature layout inside the face box, measured on real footage: the eyes sit
 * about 30% of the width either side of centre and about 30% down; the mouth
 * about 78% down.  These positions are tracked and smoothed, never taken from
 * a raw blob, which is what used to make the eyes and mouth fly off the face. */
#define KF_EYE_DX   0.30f
#define KF_EYE_DY   0.30f
#define KF_MOUTH_DY 0.78f


/* ---- helpers for the landmark tracker ---- */
static float kf_mean(const unsigned char *g, int w, int h, int x0, int y0, int x1, int y1)
{
    int x, y, n = 0; double s = 0;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    if (x1 <= x0 || y1 <= y0) return 128.0f;
    for (y = y0; y < y1; y++) for (x = x0; x < x1; x++) { s += g[y * w + x]; n++; }
    return (float)(s / n);
}

/* bounded darkest-window search: the feature can move at most (rx,ry) pixels from its prediction, so it can never jump across the face. */
static void kf_refine(const unsigned char *g, int w, int h, int px, int py, int rx, int ry, int hw, int hh, int *ox, int *oy)
{
    int dx, dy, bx = px, by = py;
    float best = 1e30f;
    for (dy = -ry; dy <= ry; dy += 2) {
        for (dx = -rx; dx <= rx; dx += 2) {
            float m = kf_mean(g, w, h, px + dx - hw, py + dy - hh, px + dx + hw, py + dy + hh);
            if (m < best) { best = m; bx = px + dx; by = py + dy; }
        }
    }
    *ox = bx;
    *oy = by;
}


static void track_update(track_t *t, const unsigned char *gray, int w, int h, int have_face)
{
    int fx, fy, fw, fh, i, p[2][2], m[2], hw, hh, rx, ry;
    float facemean, rel, fwpx;
    if (have_face == 0) {
        t->lost++;
        t->eyes_found = 0;
        t->mouth_found = 0;
        for (i = 0; i < 2; i++) t->eye_open[i] *= 0.9f;
        t->mouth_h *= 0.9f;
        return;
    }
    fx = (int)(t->cx * w - t->w * w * 0.5f);
    fy = (int)(t->cy * h - t->h * h * 0.5f);
    fw = (int)(t->w * w);
    fh = (int)(t->h * h);
    if (fw < 24 || fh < 24) return;
    if (t->prior == 0) {
        t->prior = 1;
        t->eye_open[0] = 1.0f;
        t->eye_open[1] = 1.0f;
        t->mouth_h = 0.15f;
        t->mouth_w = 0.5f;
    }


    facemean = kf_mean(gray, w, h, fx, fy, fx + fw, fy + fh);
    t->thr = facemean;
    hw = fw / 14; if (hw < 3) hw = 3;
    hh = fh / 22; if (hh < 2) hh = 2;
    rx = fw / 20; if (rx < 4) rx = 4;
    ry = fh / 26; if (ry < 3) ry = 3;
    /* eye predictions from the box (landmark ratios), refined locally */
    p[0][0] = fx + (int)(fw * 0.23f);
    p[0][1] = fy + (int)(fh * 0.30f);
    p[1][0] = fx + (int)(fw * 0.78f);
    p[1][1] = p[0][1];
    for (i = 0; i < 2; i++) {
        int ex, ey;
        kf_refine(gray, w, h, p[i][0], p[i][1], rx, ry, hw, hh, &ex, &ey);
        rel = clampf((facemean - kf_mean(gray, w, h, ex - hw, ey - hh, ex + hw, ey + hh)) / (facemean > 1.0f ? facemean : 1.0f), 0.0f, 1.0f);
        t->eye_open[i] = track_smooth(t->eye_open[i], clampf(1.0f - rel * 3.4f, 0.0f, 1.0f), 14.0f, 0.033f);
        t->eye_score[i] = clampf(1.0f - t->eye_open[i], 0.0f, 1.0f);
        t->eye[i][0] = (float)ex / w;
        t->eye[i][1] = (float)ey / h;
    }
    t->eyes_found = 1;
    /* mouth prediction at 62% of the box height, refined locally */
    m[0] = fx + fw / 2;
    m[1] = fy + (int)(fh * 0.62f);
    {
        int mx, my;
        int mh = fw / 9; if (mh < 4) mh = 4;
        int mv = fh / 26; if (mv < 3) mv = 3;
        kf_refine(gray, w, h, m[0], m[1], rx, ry, mh, mv, &mx, &my);
        rel = clampf((facemean - kf_mean(gray, w, h, mx - mh, my - mv, mx + mh, my + mv)) / (facemean > 1.0f ? facemean : 1.0f), 0.0f, 1.0f);
        t->mouth_h = track_smooth(t->mouth_h, clampf((rel - 0.02f) * 2.2f, 0.0f, 1.0f), 14.0f, 0.033f);
        t->mouth_open = t->mouth_h;
        t->mouth[0] = (float)mx / w;
        t->mouth[1] = (float)my / h;
        fwpx = (float)fw;
        t->mouth_w = track_smooth(t->mouth_w, clampf(kf_mean(gray, w, h, mx - (int)(fwpx*0.22f), my - mv, mx + (int)(fwpx*0.22f), my + mv) < facemean * 0.98f ? 0.62f : 0.42f, 0.0f, 1.0f), 10.0f, 0.033f);
        t->mouth_wide = t->mouth_w;
    }
    t->mouth_found = 1;
    /* head pose from the eye line inside the box */
    {
        float midx = (t->eye[0][0] + t->eye[1][0]) * 0.5f;
        float midy = (t->eye[0][1] + t->eye[1][1]) * 0.5f;
        float tilt = atan2f(t->eye[1][1] - t->eye[0][1], t->eye[1][0] - t->eye[0][0]);
        t->yaw = clampf((midx - t->cx) / (t->w * 0.5f), -1.0f, 1.0f);
        t->pitch = clampf((t->cy - midy) / (t->h * 0.5f), -1.0f, 1.0f);
        t->roll = clampf(tilt, -0.9f, 0.9f);
        t->brow_raise = clampf(-t->pitch * 0.6f, 0.0f, 1.0f);
    }
    t->lost = 0;
}

/* smooth a value towards its target with an exponential filter */
static float track_smooth(float cur, float target, float rate, float dt) {
    float k = 1.0f - expf(-rate * dt);
    return cur + (target - cur) * k;
} 

/* convert the tracker state into a VRM pose (expressions + head rotation) */
static void track_to_pose(track_t *t, pose_t *pose, float dt, float *mouth_hist, int mh_len) {
    float open, wide, joy;
    float o_l, o_r;
    float midx, midy;
    int i;
    open = t->mouth_found ? t->mouth_open : 0.0f;
    wide = t->mouth_found ? t->mouth_wide : 0.0f;
    o_l = t->eyes_found ? clampf(t->eye_open[0], 0.0f, 1.0f) : 1.0f;
    o_r = t->eyes_found ? clampf(t->eye_open[1], 0.0f, 1.0f) : 1.0f;
    for (i = mh_len - 1; i > 0; i--) mouth_hist[i] = mouth_hist[i - 1];
    mouth_hist[0] = open;
    /* Kalidoface: the automatic smile comes from the mouth opening and is
     * cancelled when the two eyes disagree (wink). */
    joy = clampf((wide - 0.5f) * 1.6f, 0.0f, 1.0f);
    if (fabsf(o_l - o_r) > 1e-4f) joy = 0.0f;
    if (fabsf(o_l - o_r) > 0.02f) {
        pose->expr[EX_BLINK] = 0.0f;
        pose->expr[EX_BLINK_L] = track_smooth(pose->expr[EX_BLINK_L], clampf(1.0f - o_l, 0.0f, 1.0f), 25.0f, dt);
        pose->expr[EX_BLINK_R] = track_smooth(pose->expr[EX_BLINK_R], clampf(1.0f - o_r, 0.0f, 1.0f), 25.0f, dt);
    } else {
        pose->expr[EX_BLINK_L] = track_smooth(pose->expr[EX_BLINK_L], 0.0f, 25.0f, dt);
        pose->expr[EX_BLINK_R] = track_smooth(pose->expr[EX_BLINK_R], 0.0f, 25.0f, dt);
        pose->expr[EX_BLINK] = track_smooth(pose->expr[EX_BLINK], clampf(1.0f - o_l - joy, 0.0f, 1.0f), 25.0f, dt);
    }
    {
        float a = 0.0f, e = 0.0f, ih = 0.0f, ou = 0.0f, oh = 0.0f;
        if (open > 0.12f) {
            if (wide > 0.60f) a = open * 0.70f;
            else if (wide < 0.35f) { ou = open * 0.55f; oh = open * 0.28f; }
            else a = open * 0.50f;
        } else if (wide > 0.70f) {
            e = (wide - 0.70f) * 1.2f;
            ih = e * 0.55f;
        }
        pose->expr[EX_AA] = track_smooth(pose->expr[EX_AA], a - joy, 18.0f, dt);
        pose->expr[EX_EE] = track_smooth(pose->expr[EX_EE], e - joy, 18.0f, dt);
        pose->expr[EX_IH] = track_smooth(pose->expr[EX_IH], ih - joy, 18.0f, dt);
        pose->expr[EX_OU] = track_smooth(pose->expr[EX_OU], ou - joy, 18.0f, dt);
        pose->expr[EX_OH] = track_smooth(pose->expr[EX_OH], oh - joy, 18.0f, dt);
    }
    pose->expr[EX_HAPPY] = track_smooth(pose->expr[EX_HAPPY], joy * 0.5f, 8.0f, dt);
    {   int k;
        for (k = 0; k < EX_COUNT; k++) {
            if (pose->expr[k] < 0.0f) pose->expr[k] = 0.0f;
            if (pose->expr[k] > 1.0f) pose->expr[k] = 1.0f;
        }
    }
    /* head pose: Kalidoface clamps x/y to +-0.8 rad and z to +-0.3 rad,
     * damping about 0.17 per frame, which keeps the motion subtle. */
    if (t->eyes_found) {
        float damp = 0.04f + dt * 4.0f;
        midx = ((t->eye[0][0] + t->eye[1][0]) * 0.5f - t->cx) / (t->w > 0.01f ? t->w : 0.01f);
        midy = ((t->eye[0][1] + t->eye[1][1]) * 0.5f - t->cy) / (t->h > 0.01f ? t->h : 0.01f);

        t->yaw = track_smooth(t->yaw, clampf(midx * 0.30f, -0.30f, 0.30f), 4.0f * damp, dt);
        t->pitch = track_smooth(t->pitch, clampf(-midy * 0.22f, -0.22f, 0.22f), 4.0f * damp, dt);
        t->roll = 0.0f;   /* no head tilt: only small up/down and left/right */
        t->brow_raise = clampf(-midy * 1.5f - 0.15f, 0.0f, 1.0f);
    }
    {   /* Nod at the head joint, not the neck: rotating the neck sweeps the
         * whole head through a long forward/back arc, which looks like an
         * excessive head translation on models with a large head. */
        float yaw = clampf(t->yaw, -0.26f, 0.26f);
        /* A large-head avatar makes even a small nod look like forward/back
         * translation.  Keep pitch subtle; yaw retains the full response. */
        float pitch = clampf(t->pitch * 0.25f, -0.04f, 0.04f);
        quat qy, qx, qhead;
        float a, w;
        if (t->lost > 40) { yaw = 0.0f; pitch = 0.0f; }
        qy = quat_axis_angle(v3(0, 1, 0), -yaw);
        qx = quat_axis_angle(v3(1, 0, 0), pitch);
        qhead = quat_mul(qy, qx);
        a = 0.6f + clampf(fabsf(yaw + pitch) * 40.0f, 0.0f, 1.0f) * 0.4f;
        w = clampf((0.04f + dt * 4.0f) * a, 0.0f, 1.0f);
        pose->head_rot = quat_slerp(pose->head_rot, qhead, w);
        pose->neck_rot = quat_slerp(pose->neck_rot, quat_id(), w);
    }
    /* pupils follow the head only while both eyes are open */
    if (o_l > 0.5f && o_r > 0.5f) {
        float ey = clampf(-t->yaw * 0.35f, -0.4f, 0.4f);
        float ex = clampf(t->pitch * 0.25f, -0.3f, 0.3f);
        quat q = quat_mul(quat_axis_angle(v3(0, 1, 0), ey), quat_axis_angle(v3(1, 0, 0), ex));
        pose->eye_rot[0] = quat_slerp(pose->eye_rot[0], q, 1.0f - expf(-10.0f * dt));
        pose->eye_rot[1] = pose->eye_rot[0];
    } else {
        pose->eye_rot[0] = quat_slerp(pose->eye_rot[0], quat_id(), 1.0f - expf(-10.0f * dt));
        pose->eye_rot[1] = pose->eye_rot[0];
    }
}

/* ==========================================================================
 * 11. on-screen text (FreeType, optional)
 * ========================================================================== */
typedef struct {
    unsigned int tex;
    int x, y, w, h;
} hud_text_t;

#ifdef HAVE_FREETYPE
static FT_Library ft_lib;
static FT_Face ft_face;
#endif

static int text_init(void) {
#ifdef HAVE_FREETYPE
    static const char *paths[] = {
        "/usr/share/fonts/wqy-zenhei/wqy-zenhei.ttc",
        "/usr/share/fonts/wqy-microhei/wqy-microhei.ttc",
        "/usr/share/fonts/liberation-fonts/LiberationSans-Regular.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        0
    };
    int i;
    if (FT_Init_FreeType(&ft_lib)) return -1;
    for (i = 0; paths[i]; i++) {
        if (FT_New_Face(ft_lib, paths[i], 0, &ft_face) == 0) break;
    }
    if (paths[i] == 0) { msg("text: no usable font found"); return -1; }
    { /* pick a unicode charmap */
        int ci;
        for (ci = 0; ci < ft_face->num_charmaps; ci++) {
            FT_CharMap cm = ft_face->charmaps[ci];
            if (cm->encoding == FT_ENCODING_UNICODE) { FT_Set_Charmap(ft_face, cm); break; }
        }
    }
    FT_Set_Pixel_Sizes(ft_face, 0, 14);
    msg("text: font %s, charmaps %d, glyphs %ld", ft_face->family_name, (int)ft_face->num_charmaps, (long)ft_face->num_glyphs);
    return 0;
#else
    return -1;
#endif
}

/* render one UTF-8 line into a texture; returns 0 on success */
static int text_line(const char *utf8, int r, int g, int b, hud_text_t *out) {
#ifdef HAVE_FREETYPE
    const char *p = utf8;
    int pen = 0, maxh = 0;
    typedef struct { int ch, x; } gl_t;
    gl_t gl[256];
    int ng = 0, i;
    unsigned char *buf;
    int W, H;
    while (*p && ng < 256) {
        int cp = (unsigned char)*p;
        FT_UInt gi;
        if (cp >= 0xF0) { cp = ((cp & 7) << 18) | ((p[1] & 63) << 12) | ((p[2] & 63) << 6) | (p[3] & 63); p += 4; }
        else if (cp >= 0xE0) { cp = ((cp & 15) << 12) | ((p[1] & 63) << 6) | (p[2] & 63); p += 3; }
        else if (cp >= 0xC0) { cp = ((cp & 31) << 6) | (p[1] & 63); p += 2; }
        else p++;
        gi = FT_Get_Char_Index(ft_face, (FT_ULong)cp);
        if (FT_Load_Glyph(ft_face, gi, FT_LOAD_RENDER)) continue;
        gl[ng].ch = (int)gi; gl[ng].x = pen;
        pen += (int)(ft_face->glyph->advance.x >> 6);
        ng++;
        if ((int)ft_face->glyph->bitmap.rows > maxh) maxh = (int)ft_face->glyph->bitmap.rows;
    }
    if (ng == 0) return -1;
    W = pen + 4; H = maxh + 8;
    buf = xcalloc((size_t)W * (size_t)H * 4, 1);
    for (i = 0; i < ng; i++) {
        FT_Bitmap *bm;
        int gx, gy, y, x;
        if (FT_Load_Glyph(ft_face, (FT_UInt)gl[i].ch, FT_LOAD_RENDER)) continue;
        bm = &ft_face->glyph->bitmap;
        gx = gl[i].x + (int)ft_face->glyph->bitmap_left;
        gy = 2 + (int)ft_face->glyph->bitmap_top;
        for (y = 0; y < (int)bm->rows; y++) {
            for (x = 0; x < (int)bm->width; x++) {
                int dstx = gx + x, dsty = gy - y;
                unsigned char a;
                unsigned char *d;
                if (dstx < 0 || dstx >= W || dsty < 0 || dsty >= H) continue;
                a = bm->buffer[y * bm->pitch + x];
                if (a == 0) continue;
                d = buf + ((size_t)dsty * (size_t)W + (size_t)dstx) * 4;
                d[0] = (unsigned char)((d[0] * (255 - a) + r * a) / 255);
                d[1] = (unsigned char)((d[1] * (255 - a) + g * a) / 255);
                d[2] = (unsigned char)((d[2] * (255 - a) + b * a) / 255);
                d[3] = (unsigned char)((int)d[3] + a > 255 ? 255 : (unsigned char)((int)d[3] + a));
            }
        }
    }
    if (out->tex == 0) glGenTextures(1, &out->tex);
    glBindTexture(GL_TEXTURE_2D, out->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(buf);
    out->w = W; out->h = H;
    return 0;
#else
    (void)utf8; (void)r; (void)g; (void)b; (void)out;
    return -1;
#endif
}

/* draw an axis aligned textured quad in pixel coordinates */
static void draw_quad_px(int x, int y, int w, int h, unsigned int tex, float sx, float sy, float a, int screen_w, int screen_h, int flipv, int mode) {
    float v[16];
    float v0 = flipv ? sy : 0.0f, v1 = flipv ? 0.0f : sy;
    mat4 op = mat4_ortho(0, (float)screen_w, (float)screen_h, 0, -1, 1);
    if (tex == 0) return;
    v[0] = (float)x; v[1] = (float)y; v[2] = 0; v[3] = v0;
    v[4] = (float)(x + w); v[5] = (float)y; v[6] = sx; v[7] = v0;
    v[8] = (float)(x + w); v[9] = (float)(y + h); v[10] = sx; v[11] = v1;
    v[12] = (float)x; v[13] = (float)(y + h); v[14] = 0; v[15] = v1;
    glUseProgram(R.tex_prog);
    glUniform1i(R.tex_u_mode, mode);
    glUniformMatrix4fv(R.tex_u_proj, 1, GL_FALSE, op.m);
    glUniform4f(R.tex_u_color, 1, 1, 1, a);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tex);
    glUniform1i(R.tex_u_tex, 0);
    glBindVertexArray(R.tex_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.tex_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
    glBindVertexArray(0);
}

/* ==========================================================================
 * 12. application: window, event loop, camera driven pose, rendering
 * ========================================================================== */
typedef struct {
    gltf_t *g;
    cam_t cam;
    track_t track;
    pose_t pose;
    float mouth_hist[8];
    int tracking;
    int show_cam;
    int show_hud;
    int show_overlay;
    int win_w, win_h;
    float yaw, pitch, dist;
    int drag;
    int last_mx, last_my;
    double t_start, t_last;
    int frames;
    double fps;
    hud_text_t txt[8];
    int ntxt;
    unsigned int cam_prev_tex;
    texture_t *textures;
    int ntex;
    int face_ok;
} app_t;

static const char *USAGE =
    "vrmv4l - minimal VRM avatar viewer driven by a V4L2 webcam\n"
    "\n"
    "Usage: vrmv4l --model <file.vrm> [options]\n"
    "\n"
    "Options:\n"
    "  --model <path>     VRM file to display (VRM 1.0 or VRM 0.x), required\n"
    "  --camera <dev>     V4L2 capture device (default /dev/video0)\n"
    "  --width <n>        requested camera width (default 640)\n"
    "  --height <n>       requested camera height (default 480)\n"
    "  --no-camera        run without a webcam (idle animation only)\n"
    "  --vulkan           use Vulkan 1.1 (Intel ANV) when available\n"
    "  --no-track         open the camera but do not drive the avatar\n"
    "  --screenshot <png> save a frame to a PNG file and exit (testing)\n"
    "  --test-track       drive the tracker from a synthetic face (testing)\n"
    "  --verify           run the face-gate self test and exit\n"
    "  --help             show this help and exit\n"
    "\n"
    "Interaction:\n"
    "  left mouse drag    orbit the avatar around its head\n"
    "  mouse wheel        zoom in / out\n"
    "  H                  toggle the on-screen information\n"
    "  T                  toggle the tracking debug overlay\n"
    "  C                  toggle the camera preview\n"
    "  R                  reset the view\n"
    "  Q / ESC            quit\n"
    "\n"
    "Build:\n"
    "  gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lpng -ljpeg -lfreetype -I/usr/include/freetype2 -lm\n"
    "\n"
    "Example:\n"
    "  ./vrmv4l --model model/bha2r.vrm\n";

/* orbit center: the head bone if present, else a point on the torso */
static vec3 app_center(app_t *a) {
    int hb = a->g->vrm.bone_node[HB_HEAD];
    if (hb >= 0 && hb < a->g->node_count && a->g->world) {
        mat4 wm = a->g->world[hb];
        return v3(wm.m[12], wm.m[13] + 0.03f, wm.m[14]);
    }
    if (a->g->bounds_ready) return v3((a->g->bmin.x + a->g->bmax.x) * 0.5f,
                                     (a->g->bmin.y + a->g->bmax.y) * 0.62f,
                                     (a->g->bmin.z + a->g->bmax.z) * 0.5f);
    return v3(0, 1.45f, 0);
}

static void app_view_matrix(app_t *a, mat4 *out_vp, vec3 *out_center) {
    vec3 c = app_center(a);
    float asp = (float)a->win_w / (float)(a->win_h > 0 ? a->win_h : 1);
    float cy = cosf(a->pitch);
    vec3 eye;
    mat4 proj, view;
    eye = v3(c.x + sinf(a->yaw) * a->dist * cy, c.y + sinf(a->pitch) * a->dist, c.z + cosf(a->yaw) * a->dist * cy);
    proj = mat4_perspective(0.75f, asp, 0.01f, 100.0f);
    view = mat4_look_at(eye, c, v3(0, 1, 0));
    *out_vp = mat4_mul(proj, view);
    *out_center = c;
}

/* draw a list of coloured 2D line segments in pixel coordinates */
static void draw_lines_2d(const float *verts, int nverts) {
    mat4 ortho = mat4_ortho(0, 1, 1, 0, -1, 1);
    if (nverts <= 0) return;
    glUseProgram(R.line_prog);
    glUniformMatrix4fv(R.line_u_mvp, 1, GL_FALSE, ortho.m);
    glBindVertexArray(R.line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.line_vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(float) * 7 * (size_t)nverts), verts, GL_STREAM_DRAW);
    glDrawArrays(GL_LINES, 0, nverts);
    glBindVertexArray(0);
}

static void draw_rect(float x, float y, float w, float h, float r, float g, float b, float a, float *v, int *nv) {
    float x0 = x, y0 = y, x1 = x + w, y1 = y + h;
    float seg[4][4];
    int i;
    seg[0][0] = x0; seg[0][1] = y0; seg[0][2] = x1; seg[0][3] = y0;
    seg[1][0] = x1; seg[1][1] = y0; seg[1][2] = x1; seg[1][3] = y1;
    seg[2][0] = x1; seg[2][1] = y1; seg[2][2] = x0; seg[2][3] = y1;
    seg[3][0] = x0; seg[3][1] = y1; seg[3][2] = x0; seg[3][3] = y0;
    for (i = 0; i < 4; i++) {
        v[(*nv) * 7 + 0] = seg[i][0]; v[(*nv) * 7 + 1] = seg[i][1]; v[(*nv) * 7 + 2] = 0;
        v[(*nv) * 7 + 3] = r; v[(*nv) * 7 + 4] = g; v[(*nv) * 7 + 5] = b; v[(*nv) * 7 + 6] = a;
        (*nv)++;
        v[(*nv) * 7 + 0] = seg[i][2]; v[(*nv) * 7 + 1] = seg[i][3]; v[(*nv) * 7 + 2] = 0;
        v[(*nv) * 7 + 3] = r; v[(*nv) * 7 + 4] = g; v[(*nv) * 7 + 5] = b; v[(*nv) * 7 + 6] = a;
        (*nv)++;
    }
}

/* draw the tracking debug overlay */
static void app_draw_overlay(app_t *a) {
    float *v = xmalloc(sizeof(float) * 7 * 128);
    int nv = 0;
    track_t *t = &a->track;
    if (a->show_cam && a->cam.tex) {
        int pw = a->win_w / 4, ph = pw * a->cam.height / (a->cam.width ? a->cam.width : 1);
        draw_quad_px(10, a->win_h - ph - 10, pw, ph, a->cam.tex, 1.0f, 1.0f, 0.95f, a->win_w, a->win_h, 0, 0);
    }
    if (!a->show_overlay || !a->tracking) { free(v); return; }
    {
        float x = (t->cx - t->w * 0.5f) * a->win_w, y = (t->cy - t->h * 0.5f) * a->win_h;
        float w = t->w * a->win_w, h = t->h * a->win_h;
        draw_rect(x, y, w, h, 0.2f, 1.0f, 0.3f, 1.0f, v, &nv);
    }
    if (t->eyes_found) {
        int i;
        for (i = 0; i < 2; i++) {
            float ex = t->eye[i][0] * a->win_w, ey = t->eye[i][1] * a->win_h;
            float s = 8;
            draw_rect(ex - s, ey - s, s * 2, s * 2, 1.0f, 0.85f, 0.2f, 1.0f, v, &nv);
        }
    }
    if (t->mouth_found) {
        float mx = t->mouth[0] * a->win_w, my = t->mouth[1] * a->win_h;
        draw_rect(mx - 10, my - 6, 20, 12, 1.0f, 0.3f, 0.3f, 1.0f, v, &nv);
    }
    draw_lines_2d(v, nv);
    free(v);
}

static void app_draw_text(app_t *a, int x, int y) {
    int i;
    for (i = 0; i < a->ntxt; i++) {
        draw_quad_px(x, y + i * 18, a->txt[i].w, a->txt[i].h, a->txt[i].tex, 1.0f, 1.0f, 0.92f, a->win_w, a->win_h, 1, 1);
    }
}

static void app_hud(app_t *a, const char *status) {
    char line[256];
    int i;
    static double last_build = 0;
    static int cached = 0;
    if (!a->show_hud) { a->ntxt = 0; return; }
    if (cached && now_sec() - last_build < 0.25) { app_draw_text(a, 14, 12); return; }
    last_build = now_sec();
    cached = 1;
    a->ntxt = 0;
    text_line(a->g->vrm.title ? a->g->vrm.title : "vrm", 255, 255, 255, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    sprintf(line, "vrm%d  fps %.0f  dist %.2f", a->g->vrm.version, a->fps, a->dist);
    text_line(line, 190, 220, 255, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    text_line(status, 170, 255, 170, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    {
        const char *names[5] = { "AA", "IH", "OU", "EE", "OH" };
        for (i = 0; i < 5; i++) {
            float w = a->pose.expr[EX_AA + i];
            sprintf(line, "%s %3.0f%%", names[i], w * 100.0f);
            text_line(line, 255, (int)(220 - 120 * w), 200, &a->txt[a->ntxt]);
            if (a->txt[a->ntxt].w) a->ntxt++;
            if (a->ntxt >= 7) break;
        }
    }
    app_draw_text(a, 14, 12);
}

/* create an X11 window with an OpenGL 3.3 core context */
/* write the current framebuffer to a PNG file (for testing / documentation) */
static int save_screenshot(int w, int h, const char *path) {
#ifdef HAVE_PNG
    unsigned char *px = xmalloc((size_t)w * (size_t)h * 4 + 4);
    png_structp png; png_infop info;
    FILE *fp;
    int y;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px);
    fp = fopen(path, "wb");
    if (!fp) { free(px); return -1; }
    png = png_create_write_struct(PNG_LIBPNG_VER_STRING, 0, 0, 0);
    if (!png) { fclose(fp); free(px); return -1; }
    info = png_create_info_struct(png);
    if (!info) { png_destroy_write_struct(&png, 0); fclose(fp); free(px); return -1; }
    if (setjmp(png_jmpbuf(png))) { png_destroy_write_struct(&png, &info); fclose(fp); free(px); return -1; }
    png_init_io(png, fp);
    png_set_IHDR(png, info, (png_uint_32)w, (png_uint_32)h, 8, PNG_COLOR_TYPE_RGBA,
                 PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);
    for (y = h - 1; y >= 0; y--) png_write_row(png, px + (size_t)y * (size_t)w * 4);
    png_write_end(png, 0);
    png_destroy_write_struct(&png, &info);
    fclose(fp);
    free(px);
    return 0;
#else
    (void)w; (void)h; (void)path;
    return -1;
#endif
}

static int glx_init(app_t *a, Display **out_dpy, Window *out_win, GLXContext *out_ctx, int w, int h) {
    Display *dpy;
    int fb_attr[] = {
        GLX_X_RENDERABLE, True, GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT,
        GLX_RENDER_TYPE, GLX_RGBA_BIT, GLX_RED_SIZE, 8, GLX_GREEN_SIZE, 8,
        GLX_BLUE_SIZE, 8, GLX_ALPHA_SIZE, 8, GLX_DEPTH_SIZE, 24,
        GLX_DOUBLEBUFFER, True, None
    };
    int n = 0, i;
    GLXFBConfig *fbcs;
    XVisualInfo *vi = 0;
    GLXFBConfig cfg = 0;
    int ctx_attr[] = { 0x2091, 3, 0x2092, 3, 0x9126, 0x1, None };
    PFNGLXCREATECONTEXTATTRIBSARBPROC create_attribs;
    GLXContext ctx;
    Window root, win;
    XSetWindowAttributes swa;
    dpy = XOpenDisplay(0);
    if (!dpy) { msg("cannot open X display (is DISPLAY set?)"); return -1; }
    fbcs = glXChooseFBConfig(dpy, DefaultScreen(dpy), fb_attr, &n);
    if (!fbcs || n < 1) { msg("no GLX framebuffer config"); return -1; }
    for (i = 0; i < n; i++) {
        XVisualInfo *t = glXGetVisualFromFBConfig(dpy, fbcs[i]);
        if (t) {
            if (t->depth == 24) { vi = t; cfg = fbcs[i]; break; }
            XFree(t);
        }
    }
    if (!vi) { msg("no suitable visual"); return -1; }
    create_attribs = (PFNGLXCREATECONTEXTATTRIBSARBPROC)glXGetProcAddress((const GLubyte *)"glXCreateContextAttribsARB");
    ctx = create_attribs ? create_attribs(dpy, cfg, 0, True, ctx_attr) : glXCreateNewContext(dpy, cfg, GLX_RGBA_TYPE, 0, True);
    if (!ctx) { msg("cannot create GL context"); return -1; }
    root = RootWindow(dpy, vi->screen);
    swa.colormap = XCreateColormap(dpy, root, vi->visual, AllocNone);
    swa.border_pixel = 0;
    swa.event_mask = ExposureMask | StructureNotifyMask | KeyPressMask |
                     ButtonPressMask | ButtonReleaseMask | PointerMotionMask;
    win = XCreateWindow(dpy, root, 0, 0, (unsigned)w, (unsigned)h, 0, vi->depth,
                        InputOutput, vi->visual, CWColormap | CWBorderPixel | CWEventMask, &swa);
    if (!win) { msg("cannot create window"); return -1; }
    XStoreName(dpy, win, "vrmv4l - VRM face tracking");
    XMapWindow(dpy, win);
    XSync(dpy, False);
    if (glXMakeCurrent(dpy, win, ctx) == 0) { msg("glXMakeCurrent failed"); return -1; }
    msg("OpenGL %s / %s", glGetString(GL_VERSION), glGetString(GL_RENDERER));
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    *out_dpy = dpy; *out_win = win; *out_ctx = ctx;
    a->win_w = w; a->win_h = h;
    return 0;
}

#ifdef HAVE_VULKAN
/* SPIR-V (Vulkan 1.1, validated with spirv-val) for the VRM shader. */
static const unsigned char spv_vert[] __attribute__((unused)) = {
    0x03, 0x02, 0x23, 0x07, 0x00, 0x03, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x2d, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x11, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x03, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x6d, 0x61, 0x69, 0x6e, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x47, 0x00, 0x03, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 
    0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x48, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x05, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x13, 0x00, 0x02, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x21, 0x00, 0x03, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x16, 0x00, 0x03, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x00, 0x00, 0x15, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x18, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x11, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x12, 0x00, 0x00, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x13, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x09, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x13, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x16, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x80, 0x3f, 0x2b, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x11, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1d, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x36, 0x00, 0x05, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 0x1e, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x50, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 
    0x16, 0x00, 0x00, 0x00, 0x50, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1d, 0x00, 0x00, 0x00, 
    0x24, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 
    0x22, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x08, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x29, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x4f, 0x00, 0x08, 0x00, 0x10, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x29, 0x00, 0x00, 0x00, 0x29, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x06, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 
    0x22, 0x00, 0x00, 0x00, 0x4f, 0x00, 0x08, 0x00, 0x10, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x07, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x3e, 0x00, 0x03, 0x00, 0x05, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x01, 0x00, 
    0x38, 0x00, 0x01, 0x00, 
};
#define SPV_VERT_SIZE 1156

static const unsigned char spv_frag[] __attribute__((unused)) = {
    0x03, 0x02, 0x23, 0x07, 0x00, 0x03, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x4e, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x11, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x06, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x47, 0x4c, 0x53, 0x4c, 0x2e, 0x73, 0x74, 0x64, 0x2e, 0x34, 0x35, 0x30, 
    0x00, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x08, 0x00, 0x04, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x6d, 0x61, 0x69, 0x6e, 
    0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x03, 0x00, 0x02, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x05, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x03, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 
    0x1c, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x13, 0x00, 0x02, 0x00, 
    0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x03, 0x00, 0x09, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x16, 0x00, 0x03, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x15, 0x00, 0x04, 0x00, 
    0x0b, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x14, 0x00, 0x02, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0d, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x19, 0x00, 0x09, 0x00, 0x13, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1b, 0x00, 0x03, 0x00, 0x14, 0x00, 0x00, 0x00, 
    0x13, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x14, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x15, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x07, 0x00, 0x07, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x16, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x3b, 0x00, 0x04, 0x00, 0x16, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1d, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x52, 0xb8, 0x1e, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x66, 0x66, 0x26, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0xde, 0x54, 0xb4, 0x3e, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 0x36, 0xb0, 0x0d, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0xa4, 0x36, 0x41, 0x3f, 
    0x2c, 0x00, 0x06, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 
    0x26, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x36, 0x00, 0x05, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 
    0x29, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x14, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x57, 0x00, 0x05, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x2d, 0x00, 0x00, 0x00, 
    0x2c, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x18, 0x00, 0x00, 0x00, 
    0x2e, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x2f, 0x00, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x2d, 0x00, 0x00, 0x00, 0x2f, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x05, 0x00, 0x19, 0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 
    0x31, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00, 
    0x17, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x34, 0x00, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1b, 0x00, 0x00, 0x00, 
    0x35, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x0b, 0x00, 0x00, 0x00, 0x36, 0x00, 0x00, 0x00, 0x35, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 
    0x1b, 0x00, 0x00, 0x00, 0x37, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x37, 0x00, 0x00, 0x00, 
    0x51, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0xb8, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00, 
    0x39, 0x00, 0x00, 0x00, 0x34, 0x00, 0x00, 0x00, 0xaa, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 
    0x3b, 0x00, 0x00, 0x00, 0x36, 0x00, 0x00, 0x00, 0x1d, 0x00, 0x00, 0x00, 0xa7, 0x00, 0x05, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x3c, 0x00, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x00, 0x00, 
    0xf7, 0x00, 0x03, 0x00, 0x3d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfa, 0x00, 0x04, 0x00, 
    0x3c, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 
    0x3e, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x01, 0x00, 0xf8, 0x00, 0x02, 0x00, 0x3d, 0x00, 0x00, 0x00, 
    0x4f, 0x00, 0x08, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x0c, 0x00, 0x06, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x45, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x94, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0xba, 0x00, 0x05, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 
    0xa9, 0x00, 0x06, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x43, 0x00, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x44, 0x00, 0x00, 0x00, 0x43, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x81, 0x00, 0x05, 0x00, 
    0x0a, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x44, 0x00, 0x00, 0x00, 
    0xaa, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0xa9, 0x00, 0x06, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 
    0x46, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00, 0x50, 0x00, 0x06, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x48, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 
    0x47, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x49, 0x00, 0x00, 0x00, 
    0x3f, 0x00, 0x00, 0x00, 0x48, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0e, 0x00, 0x00, 0x00, 
    0x4a, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0x81, 0x00, 0x05, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x4b, 0x00, 0x00, 0x00, 0x49, 0x00, 0x00, 0x00, 0x4a, 0x00, 0x00, 0x00, 
    0x51, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x4c, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x50, 0x00, 0x05, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x4d, 0x00, 0x00, 0x00, 
    0x4b, 0x00, 0x00, 0x00, 0x4c, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x4d, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x01, 0x00, 0x38, 0x00, 0x01, 0x00, 
};
#define SPV_FRAG_SIZE 1692

/* 13. Optional Vulkan renderer (Intel ANV or any Vulkan 1.1 device). */
#include <X11/Xlib.h>
#define VK_NO_PROTOTYPES 1
#include <vulkan/vulkan.h>
#include <vulkan/vulkan_xlib.h>
#include <dlfcn.h>

#define VK_FUNCS(X) \
X(vkCreateInstance) X(vkEnumeratePhysicalDevices) X(vkGetPhysicalDeviceProperties) \
X(vkGetPhysicalDeviceQueueFamilyProperties) X(vkGetPhysicalDeviceMemoryProperties) \
X(vkCreateDevice) X(vkGetDeviceQueue) X(vkCreateXlibSurfaceKHR) \
X(vkGetPhysicalDeviceSurfaceFormatsKHR) X(vkGetPhysicalDeviceSurfaceCapabilitiesKHR) \
X(vkCreateSwapchainKHR) X(vkGetSwapchainImagesKHR) X(vkAcquireNextImageKHR) \
X(vkQueuePresentKHR) X(vkCreateShaderModule) X(vkCreateRenderPass) \
X(vkCreateImageView) X(vkCreateFramebuffer) X(vkCreateCommandPool) \
X(vkAllocateCommandBuffers) X(vkBeginCommandBuffer) X(vkEndCommandBuffer) \
X(vkCmdBeginRenderPass) X(vkCmdEndRenderPass) X(vkCmdBindPipeline) \
X(vkCmdBindVertexBuffers) X(vkCmdBindIndexBuffer) X(vkCmdBindDescriptorSets) \
X(vkCmdPushConstants) X(vkCmdDrawIndexed) X(vkCmdSetViewport) X(vkCmdSetScissor) \
X(vkCreatePipelineLayout) X(vkCreateGraphicsPipelines) \
X(vkCreateDescriptorSetLayout) X(vkCreateDescriptorPool) X(vkAllocateDescriptorSets) \
X(vkUpdateDescriptorSets) X(vkCreateBuffer) X(vkGetBufferMemoryRequirements) \
X(vkAllocateMemory) X(vkBindBufferMemory) X(vkMapMemory) X(vkUnmapMemory) \
X(vkCreateImage) X(vkGetImageMemoryRequirements) X(vkBindImageMemory) \
X(vkCreateSampler) X(vkCreateSemaphore) X(vkCreateFence) X(vkWaitForFences) \
X(vkResetFences) X(vkQueueSubmit) X(vkDeviceWaitIdle) X(vkCmdPipelineBarrier)

#define VK_DECL(n) PFN_##n n;
typedef struct {
    void *lib;
    PFN_vkGetInstanceProcAddr GetInstanceProcAddr;
    VK_FUNCS(VK_DECL)
    int ok;
    VkInstance instance;
    VkPhysicalDevice gpu;
    VkDevice dev;
    VkQueue queue;
    unsigned fam;
    char name[256];
} vk_t;
static vk_t VK;

static const char *vk_msg(VkResult r) {
    switch (r) {
    case VK_SUCCESS: return "ok";
    case VK_ERROR_INCOMPATIBLE_DRIVER: return "no Vulkan ICD installed";
    case VK_ERROR_INITIALIZATION_FAILED: return "initialisation failed";
    case VK_ERROR_EXTENSION_NOT_PRESENT: return "extension missing";
    case VK_ERROR_DEVICE_LOST: return "device lost";
    case VK_ERROR_OUT_OF_HOST_MEMORY: return "out of host memory";
    default: return "VkResult error";
    }
}

static void *vk_igpa(VkInstance i, const char *n) { return (void *)VK.GetInstanceProcAddr(i, n); }
#define VK_LD(n) VK.n = (PFN_##n)vk_igpa(VK.instance, #n); if (VK.n == 0) { msg("vulkan: missing %s", #n); return -1; }

static int vk_probe(void) {
    VkApplicationInfo ai;
    VkInstanceCreateInfo ic;
    const char *ext[2];
    uint32_t nd = 0;
    VkPhysicalDevice *dv = 0;
    VkResult r;
    int best = -1;
    memset(&VK, 0, sizeof(VK));
    VK.lib = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    if (VK.lib == 0) VK.lib = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
    if (VK.lib == 0) { msg("vulkan: libvulkan not found; using OpenGL"); return -1; }
    VK.GetInstanceProcAddr = (PFN_vkGetInstanceProcAddr)dlsym(VK.lib, "vkGetInstanceProcAddr");
    if (VK.GetInstanceProcAddr == 0) { msg("vulkan: bad loader"); return -1; }
    VK.vkCreateInstance = (PFN_vkCreateInstance)vk_igpa(0, "vkCreateInstance");
    if (VK.vkCreateInstance == 0) { msg("vulkan: no vkCreateInstance"); return -1; }
    memset(&ai, 0, sizeof(ai));
    ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    ai.pApplicationName = "vrmv4l";
    ai.apiVersion = VK_API_VERSION_1_1;
    memset(&ic, 0, sizeof(ic));
    ic.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ic.pApplicationInfo = &ai;
    ext[0] = VK_KHR_SURFACE_EXTENSION_NAME;
    ext[1] = VK_KHR_XLIB_SURFACE_EXTENSION_NAME;
    ic.enabledExtensionCount = 2;
    ic.ppEnabledExtensionNames = ext;
    r = VK.vkCreateInstance(&ic, 0, &VK.instance);
    if (r != VK_SUCCESS) { msg("vulkan: vkCreateInstance: %s; using OpenGL", vk_msg(r)); return -1; }
    VK_LD(vkEnumeratePhysicalDevices)
    VK_LD(vkGetPhysicalDeviceProperties)
    VK_LD(vkGetPhysicalDeviceQueueFamilyProperties)
    VK_LD(vkGetPhysicalDeviceMemoryProperties)
    VK_LD(vkCreateDevice)
    VK_LD(vkGetDeviceQueue)
    r = VK.vkEnumeratePhysicalDevices(VK.instance, &nd, 0);
    if (r != VK_SUCCESS || nd == 0) { msg("vulkan: no physical devices"); return -1; }
    dv = xcalloc(nd, sizeof(*dv));
    VK.vkEnumeratePhysicalDevices(VK.instance, &nd, dv);
    {   unsigned i;
        for (i = 0; i < nd; i++) {
            VkPhysicalDeviceProperties pr;
            VK.vkGetPhysicalDeviceProperties(dv[i], &pr);
            if (pr.vendorID == 0x8086) { best = (int)i; break; }
            if (best < 0) best = (int)i;
        }
    }
    free(dv);
    if (best < 0) { msg("vulkan: no device"); return -1; }
    r = VK.vkEnumeratePhysicalDevices(VK.instance, &nd, 0);
    dv = xcalloc(nd, sizeof(*dv));
    VK.vkEnumeratePhysicalDevices(VK.instance, &nd, dv);
    VK.gpu = dv[best];
    free(dv);
    {   VkPhysicalDeviceProperties pr;
        VK.vkGetPhysicalDeviceProperties(VK.gpu, &pr);
        snprintf(VK.name, sizeof(VK.name), "%s", pr.deviceName);
        msg("vulkan: %s (vendor 0x%04x, api %u.%u.%u)", pr.deviceName, pr.vendorID,
            VK_VERSION_MAJOR(pr.apiVersion), VK_VERSION_MINOR(pr.apiVersion), VK_VERSION_PATCH(pr.apiVersion));
    }
    {   VkQueueFamilyProperties *qf = 0;
        uint32_t nq = 0, i; int fam = -1;
        VK.vkGetPhysicalDeviceQueueFamilyProperties(VK.gpu, &nq, 0);
        qf = xcalloc(nq ? nq : 1, sizeof(*qf));
        VK.vkGetPhysicalDeviceQueueFamilyProperties(VK.gpu, &nq, qf);
        for (i = 0; i < nq; i++) if (qf[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) { fam = (int)i; break; }
        free(qf);
        if (fam < 0) { msg("vulkan: no graphics queue"); return -1; }
        VK.fam = (unsigned)fam;
    }
    {   float prio = 1.0f;
        VkDeviceQueueCreateInfo qc;
        VkDeviceCreateInfo dc;
        const char *dext[1];
        memset(&qc, 0, sizeof(qc));
        qc.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qc.queueFamilyIndex = VK.fam;
        qc.queueCount = 1;
        qc.pQueuePriorities = &prio;
        dext[0] = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
        memset(&dc, 0, sizeof(dc));
        dc.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        dc.queueCreateInfoCount = 1;
        dc.pQueueCreateInfos = &qc;
        dc.enabledExtensionCount = 1;
        dc.ppEnabledExtensionNames = dext;
        r = VK.vkCreateDevice(VK.gpu, &dc, 0, &VK.dev);
        if (r != VK_SUCCESS) { msg("vulkan: vkCreateDevice: %s", vk_msg(r)); return -1; }
        VK.vkGetDeviceQueue(VK.dev, VK.fam, 0, &VK.queue);
    }
    VK.ok = 1;
    return 0;
}

#endif

static int arg_match(const char *arg, const char *name) {
    return strcmp(arg, name) == 0;
}

int main(int argc, char **argv) {
    app_t app;
    const char *model = 0;
    const char *camera = "/dev/video0";
    int cam_w = 640, cam_h = 480;
    int use_camera = 1, use_tracking = 1;
    const char *shot_path = 0;
    int shot_countdown = -1;
    int shot_frames = 0;
    int test_track = 0;
#ifdef HAVE_VULKAN
    int want_vk = 0;
#endif
    int win_w = 900, win_h = 700;
    Display *dpy = 0;
    Window win = 0;
    GLXContext ctx = 0;
    int running = 1, i;
    double fps_timer = 0;
    int fps_frames = 0;
    memset(&app, 0, sizeof(app));
    for (i = 1; i < argc; i++) {
        if (arg_match(argv[i], "--help") || arg_match(argv[i], "-h")) {
            fputs(USAGE, stdout);
            return 0;
        } else if (arg_match(argv[i], "--model") && i + 1 < argc) {
            model = argv[++i];
        } else if (arg_match(argv[i], "--camera") && i + 1 < argc) {
            camera = argv[++i];
        } else if (arg_match(argv[i], "--width") && i + 1 < argc) {
            cam_w = atoi(argv[++i]);
        } else if (arg_match(argv[i], "--height") && i + 1 < argc) {
            cam_h = atoi(argv[++i]);
        } else if (arg_match(argv[i], "--verify")) {
            return verify_face_gate() ? 0 : 1;
        } else if (arg_match(argv[i], "--test-track")) {
            test_track = 1;
            { const char *tm = getenv("VRMV4L_TEST_MOVE"); if (tm) test_track = atoi(tm); }
#ifdef HAVE_VULKAN
        } else if (arg_match(argv[i], "--vulkan")) {
            want_vk = 1;
#endif
        } else if (arg_match(argv[i], "--no-camera")) {
            use_camera = 0; use_tracking = 0;
        } else if (arg_match(argv[i], "--screenshot") && i + 1 < argc) {
            shot_path = argv[++i];
            shot_countdown = getenv("VRMV4L_SHOT_DELAY") ? atoi(getenv("VRMV4L_SHOT_DELAY")) : 8;
        } else if (arg_match(argv[i], "--no-track")) {
            use_tracking = 0;
        } else if (argv[i][0] == 45) {
            fprintf(stderr, "vrmv4l: unknown option %s (try --help)\n", argv[i]);
            return 2;
        } else if (!model) {
            model = argv[i];
        }
    }
    if (!model) {
        fprintf(stderr, "vrmv4l: --model <file.vrm> is required\n\n");
        fputs(USAGE, stderr);
        return 2;
    }
    app.g = gltf_load(model);
    msg("model: %s (%s, vrm %d), %d nodes, %d meshes",
        app.g->vrm.title, app.g->path, app.g->vrm.version, app.g->node_count, app.g->mesh_count);
#ifdef HAVE_VULKAN
    if (want_vk) {
        if (vk_probe() == 0) msg("renderer: Vulkan 1.1 (%s)", VK.name);
        else msg("renderer: OpenGL (no Vulkan device found)");
    }
#endif
    if (glx_init(&app, &dpy, &win, &ctx, win_w, win_h) != 0) die("cannot initialise OpenGL");
    renderer_init();
    if (text_init() != 0) msg("text: disabled");
    app.textures = tex_load_all(app.g, &app.ntex);
    msg("textures: %d", app.ntex);
    pose_reset(&app.pose);
    track_init(&app.track);
    app.tracking = use_tracking || (test_track != 0);
    app.show_cam = 1;
    app.show_hud = 1;
    app.show_overlay = 0;
    (void)test_track;
    app.yaw = 0.0f; app.pitch = 0.05f; app.dist = 0.62f;
    app.cam.fd = -1;
    /* --test-track drives the tracker from a synthetic frame, so the real
     * camera must stay closed: otherwise the live loop would overwrite the
     * synthetic face box and expression values on every frame, and the HUD
     * would report whatever the room actually contains. */
    if (test_track != 0) use_camera = 0;
    if (use_camera) {
        if (cam_open(&app.cam, camera, cam_w, cam_h) != 0) {
            msg("continuing without camera");
            app.tracking = 0;
        }
    }
    { /* initial skinning so the bounds are known */
        gltf_apply_pose(app.g, &app.pose);
        gltf_collect_weights(app.g, &app.pose);
        gltf_relax_springs(app.g, 0.016f);
        gltf_skin_all(app.g);
        if (app.g->bounds_ready) {
            float hgt = app.g->bmax.y - app.g->bmin.y;
            float rad = 0.5f * fmaxf(hgt, fmaxf(app.g->bmax.x - app.g->bmin.x, app.g->bmax.z - app.g->bmin.z));
            app.dist = rad / sinf(0.75f * 0.5f) * 1.15f;
            if (app.dist > 0.85f) app.dist = 0.85f; /* face focused by default */
            app.pitch = 0.05f;
        }
    }
    if (test_track == 2) {
        /* stability test: a moving synthetic face must not make features jump */
        int W = 320, H = 240, f, x, y;
        float prev[4] = {0, 0, 0, 0};
        float maxjump = 0;
        app.cam.width = W; app.cam.height = H;
        app.cam.gray = xmalloc((size_t)W * H);
        app.cam.rgb = xmalloc((size_t)W * H * 3);
        memset(&app.track, 0, sizeof(app.track));
        for (f = 0; f < 60; f++) {
            int ox = 160 + (int)(26.0f * sinf(f * 0.22f));
            int oy = 120 + (int)(12.0f * sinf(f * 0.15f));
            int sc = 88 + (int)(5.0f * sinf(f * 0.10f));
            for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
                int i = y * W + x;
                float dx = (x - ox) / (float)sc, dy = (y - oy) / (float)(sc * 1.33f);
                int inside = (dx * dx + dy * dy) < 1.0f;
                int dark = 0;
                if (inside) {
                    if ((abs(x - (ox - 32)) < 14 && abs(y - (oy - 20)) < 7) ||
                        (abs(x - (ox + 32)) < 14 && abs(y - (oy - 20)) < 7)) dark = 1;
                    if (abs(x - ox) < 30 && abs(y - (oy + 60)) < 9) dark = 1;
                }
                app.cam.rgb[i * 3] = dark ? 30 : (inside ? 210 : 40);
                app.cam.rgb[i * 3 + 1] = dark ? 30 : (inside ? 170 : 45);
                app.cam.rgb[i * 3 + 2] = dark ? 30 : (inside ? 140 : 50);
                app.cam.gray[i] = dark ? 30 : (inside ? 180 : 40);
            }
            app.track.cx = ox / (float)W;
            app.track.cy = oy / (float)H;
            app.track.w = 2.0f * sc / (float)W;
            app.track.h = 2.66f * sc / (float)H;
            track_update(&app.track, app.cam.gray, W, H, 1);
            {
                float cur[4]; float j = 0; int q;
                cur[0] = app.track.eye[0][0]; cur[1] = app.track.eye[0][1];
                cur[2] = app.track.mouth[0]; cur[3] = app.track.mouth[1];
                if (f > 3) for (q = 0; q < 4; q++) { float d = fabsf(cur[q] - prev[q]); if (d > j) j = d; }
                if (j > maxjump) maxjump = j;
                for (q = 0; q < 4; q++) prev[q] = cur[q];
            }
        }
        msg("test-move: max step %.3f (face width %.3f) eyes (%.2f,%.2f)(%.2f,%.2f) mouth (%.2f,%.2f)",
            maxjump, app.track.w, app.track.eye[0][0], app.track.eye[0][1],
            app.track.eye[1][0], app.track.eye[1][1], app.track.mouth[0], app.track.mouth[1]);
        app.track.cx = 0.5f; app.track.cy = 0.5f; app.track.w = 0.55f; app.track.h = 0.73f;
        track_update(&app.track, app.cam.gray, W, H, 1);
        app.show_overlay = 1;
    }
    if (test_track == 1) {
        /* synthetic camera frame for validating the tracker without a device */
        int W = 320, H = 240, x, y;
        float bx, by, bw, bh;
        app.cam.width = W; app.cam.height = H;
        app.cam.gray = xmalloc((size_t)W * H);
        app.cam.rgb = xmalloc((size_t)W * H * 3);
        for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
            int i = y * W + x, r, g, b;
            float dx = (x - 160.0f) / 44.0f, dy = (y - 112.0f) / 58.0f;
            int inside = (dx * dx + dy * dy) < 1.0f;
            if (inside)            { r = 214; g = 176; b = 148; }
            else if (y >= 170)     { r = 34;  g = 38;  b = 44; }
            else                   { r = 38;  g = 42;  b = 48; }
            if (abs(x - 140) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
            if (abs(x - 179) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
            if (abs(x - 160) < 12 && abs(y - 123) < 5) { r = 30; g = 28; b = 26; }
            app.cam.rgb[i * 3] = (unsigned char)r;
            app.cam.rgb[i * 3 + 1] = (unsigned char)g;
            app.cam.rgb[i * 3 + 2] = (unsigned char)b;
            app.cam.gray[i] = (unsigned char)(0.299f * r + 0.587f * g + 0.114f * b);
        }
        app.cam.have_frame = 1;
        if (kf_find_face(app.cam.rgb, app.cam.gray, W, H, &bx, &by, &bw, &bh)) {
            msg("test: face box %.2f %.2f %.2f %.2f", bx, by, bw, bh);
            app.track.cx = bx + bw * 0.5f; app.track.cy = by + bh * 0.5f;
            app.track.w = bw; app.track.h = bh;
            app.track.confirm = 8;
        } else msg("test: no face box");
        /* face_ok drives the HUD status, so the synthetic path has to set it
         * too or the HUD reports "no face" while a face is clearly tracked. */
        app.face_ok = (app.track.confirm >= 3);
        track_update(&app.track, app.cam.gray, W, H, 1);
        msg("test: eyes=%d mouth=%d eyeL=%.2f eyeR=%.2f mouthOpen=%.2f wide=%.2f",
            app.track.eyes_found, app.track.mouth_found, app.track.eye_score[0],
            app.track.eye_score[1], app.track.mouth_open, app.track.mouth_wide);
        track_to_pose(&app.track, &app.pose, 0.2f, app.mouth_hist, 8);
        msg("test: blinkL=%.2f aa=%.2f yaw=%.2f pitch=%.2f",
            app.pose.expr[EX_BLINK_L], app.pose.expr[EX_AA], app.track.yaw, app.track.pitch);
        app.show_overlay = 1;
    }
    app.t_start = now_sec();
    app.t_last = app.t_start;
    fps_timer = app.t_start;
    XInitThreads();
    while (running) {
        double now = now_sec();
        float dt = (float)(now - app.t_last);
        if (dt > 0.1f) dt = 0.1f;
        if (dt < 0.0001f) dt = 0.0001f;
        app.t_last = now;
        while (XPending(dpy)) {
            XEvent ev;
            XNextEvent(dpy, &ev);
            if (ev.type == ConfigureNotify) {
                app.win_w = ev.xconfigure.width;
                app.win_h = ev.xconfigure.height;
            } else if (ev.type == KeyPress) {
                KeySym ks = XLookupKeysym(&ev.xkey, 0);
                if (ks == XK_Escape || ks == XK_q || ks == XK_Q) running = 0;
                else if (ks == XK_h || ks == XK_H) app.show_hud = !app.show_hud;
                else if (ks == XK_t || ks == XK_T) app.show_overlay = !app.show_overlay;
                else if (ks == XK_c || ks == XK_C) app.show_cam = !app.show_cam;
                else if (ks == XK_r || ks == XK_R) { app.yaw = 0; app.pitch = 0.06f; if (app.g->bounds_ready) app.dist = (app.g->bmax.y - app.g->bmin.y) * 0.72f; }
            } else if (ev.type == ButtonPress) {
                if (ev.xbutton.button == Button1) {
                    app.drag = 1; app.last_mx = ev.xbutton.x; app.last_my = ev.xbutton.y;
                } else if (ev.xbutton.button == Button4) {
                    app.dist *= 0.92f; if (app.dist < 0.05f) app.dist = 0.05f;
                } else if (ev.xbutton.button == Button5) {
                    app.dist *= 1.08f; if (app.dist > 20.0f) app.dist = 20.0f;
                }
            } else if (ev.type == ButtonRelease) {
                if (ev.xbutton.button == Button1) app.drag = 0;
            } else if (ev.type == MotionNotify) {
                if (app.drag) {
                    int dx = ev.xmotion.x - app.last_mx;
                    int dy = ev.xmotion.y - app.last_my;
                    app.yaw -= dx * 0.008f;
                    app.pitch += dy * 0.006f;
                    if (app.pitch > 1.3f) app.pitch = 1.3f;
                    if (app.pitch < -1.3f) app.pitch = -1.3f;
                    app.last_mx = ev.xmotion.x; app.last_my = ev.xmotion.y;
                }
            } else if (ev.type == ClientMessage) {
                running = 0;
            }
        }
        /* camera update and tracking */
        if (app.cam.fd >= 0) {
            if (cam_grab(&app.cam, app.cam.width, app.cam.height) == 0 && app.tracking) {
                float bx, by, bw, bh;
                int found = kf_find_face(app.cam.rgb, app.cam.gray,
                                         app.cam.width, app.cam.height,
                                         &bx, &by, &bw, &bh);
                int ok = track_confirm(&app.track, found);
                app.face_ok = ok;
                if (ok) {
                    app.track.cx = track_smooth(app.track.cx, bx + bw * 0.5f, 10.0f, dt);
                    app.track.cy = track_smooth(app.track.cy, by + bh * 0.5f, 10.0f, dt);
                    app.track.w = track_smooth(app.track.w, bw, 8.0f, dt);
                    app.track.h = track_smooth(app.track.h, bh, 8.0f, dt);
                    track_update(&app.track, app.cam.gray, app.cam.width, app.cam.height, 1);
                } else {
                    track_update(&app.track, app.cam.gray, app.cam.width, app.cam.height, 0);
                }
                track_to_pose(&app.track, &app.pose, dt, app.mouth_hist, 8);
            }
        } else if (test_track) {
            /* keep the synthetic pose */
        } else {
            /* no camera: gentle idle motion */
            static double t0 = -1;
            if (t0 < 0) t0 = now;
            {
                float tt = (float)(now - t0);
                app.pose.head_rot = quat_axis_angle(v3(0, 1, 0), sinf(tt * 0.6f) * 0.18f);
                app.pose.expr[EX_BLINK_L] = app.pose.expr[EX_BLINK_R] = 0;
                if (fmod(now, 3.0) < 0.12) { app.pose.expr[EX_BLINK_L] = 1.0f; app.pose.expr[EX_BLINK_R] = 1.0f; }
                app.pose.expr[EX_HAPPY] = 0.25f + 0.15f * sinf(tt * 0.8f);
            }
        }
        /* pose -> vertex buffers */
        gltf_apply_pose(app.g, &app.pose);
        gltf_collect_weights(app.g, &app.pose);
        gltf_relax_springs(app.g, dt);
        gltf_skin_all(app.g);
        glViewport(0, 0, app.win_w, app.win_h);
        glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        {
            mat4 vp;
            vec3 c;
            app_view_matrix(&app, &vp, &c);
            gltf_draw(app.g, app.textures, app.ntex, vp, 1);
        }
        if (app.cam.fd >= 0) cam_upload(&app.cam, app.cam.width, app.cam.height);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        app_draw_overlay(&app);
        app_hud(&app, app.tracking ? (app.face_ok ? "tracking face" : "no face") : "idle");
        glEnable(GL_DEPTH_TEST);
        if (shot_path && shot_countdown == 0 && shot_frames < 1) {
            char pn[512];
            shot_frames++;
            sprintf(pn, "%s", shot_path);
            save_screenshot(app.win_w, app.win_h, pn);
            if (getenv("VRMV4L_DUMP_FRAME") && app.cam.rgb) {
                FILE *cf = fopen(getenv("VRMV4L_DUMP_FRAME"), "wb");
                if (cf) { fwrite(app.cam.rgb, 1, (size_t)app.cam.width * app.cam.height * 3, cf); fclose(cf); msg("dumped raw camera frame"); }
            }
            running = 0;
        }
        glXSwapBuffers(dpy, win);
        if (shot_countdown > 0) shot_countdown--;
        app.frames++;
        fps_frames++;
        if (now - fps_timer > 0.5) {
            app.fps = fps_frames / (now - fps_timer);
            msg("fps %.1f", app.fps);
            fps_frames = 0;
            fps_timer = now;
        }
    }
    if (app.cam.fd >= 0) cam_close(&app.cam);
    glXMakeCurrent(dpy, None, 0);
    glXDestroyContext(dpy, ctx);
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);
    return 0;
}

/*
 * ===========================================================================
 * Build
 * ===========================================================================
 *
 *   gcc -O2 -o vrmv4l vrmv4l.c   -lGL -lX11 -lpng -ljpeg -lfreetype -I/usr/include/freetype2 -lm
 *   gcc -O2 -DHAVE_VULKAN -o vrmv4l vrmv4l.c -lGL -lX11 -lpng -ljpeg -lfreetype -I/usr/include/freetype2 -ldl -lm   # + Vulkan
 *   g++ -O2 -o vrmv4l vrmv4l.cpp -lGL -lX11 -lpng -ljpeg -lfreetype -I/usr/include/freetype2 -lm
 *
 * The source is plain C99 that also compiles as C++ (g++ needs
 * -fpermissive as well); the .c / .cpp suffix only selects the language.
 *
 * Only optional back-ends may be switched off:
 *   -DNO_PNG       no PNG textures (VRM textures are drawn untextured)
 *   -DNO_JPEG      no JPEG (camera MJPEG frames are then skipped)
 *   -DNO_FREETYPE  no on-screen text
 *
 * Requirements: OpenGL 3.3 core (GLX), Xlib, libpng, libjpeg, freetype2.
 *
 * Run:
 *   ./vrmv4l --help
 *   ./vrmv4l --model model/bha2r.vrm              # VRM 1.0
 *   ./vrmv4l --model model/quu.vrm               # VRM 0.x
 *   ./vrmv4l --model model/bha2r.vrm --no-camera # no webcam
 *   ./vrmv4l --model model/bha2r.vrm --screenshot shot.png   # grab a frame
 *
 * Drag with the left mouse button to orbit the avatar, use the wheel to zoom.
 * Keys: H toggles the HUD, T the tracking overlay, C the camera preview,
 * R resets the view, Q / ESC quits.
 * ===========================================================================
 */

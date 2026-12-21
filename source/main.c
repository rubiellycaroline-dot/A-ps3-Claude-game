/*
 * ============================================================================
 *  NOITE MORTA  -  porte para PlayStation 3 (PSL1GHT + Tiny3D 2.0)
 *  FPS de sobrevivencia contra ondas de zumbis num patio murado.
 *
 *  - C11 puro (-std=c11), sem texturas/modelos externos: tudo e geometria
 *    procedural (caixas e cilindros com sombreamento por face na cor dos
 *    vertices) + fonte bitmap 8x8 embutida para o libfont.
 *  - Controles DualShock 3:
 *      Analogico ESQ / direcional  mover (empurrao total = correr, L3 tambem corre)
 *      Analogico DIR  olhar (yaw/pitch)
 *      R2  atirar      L2  mirar (zoom)       L1  liga/desliga lanterna (R1 nao faz nada)
 *      QUADRADO recarregar   TRIANGULO trocar arma   CIRCULO comprar (abrigo)
 *      START  iniciar / pausar / reiniciar
 *  - Vibracao (DualShock 3): tiros (AK leve / escopeta forte), dano recebido
 *    (intensidade proporcional ao golpe) e cartucho entrando na escopeta.
 *
 *  Makefile tipico (PSL1GHT):  CFLAGS += -std=c11 -O2
 *                              LIBS   += -ltiny3d -lfont -lsimdmath -lgcm_sys -lio -lsysutil -lrt -llv2 -lm
 *  (ajuste os nomes das libs ao seu ps3dev).
 * ============================================================================
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>

#include <tiny3d.h>
#include <matrix.h>
#include <libfont.h>
#include <io/pad.h>

#ifdef NM_USE_SYSUTIL            /* opcional: saida limpa pelo menu do botao PS */
#include <sysutil/sysutil.h>
#endif

/* ------------------------------------------------------------------------ */
/*  1. CONFIGURACAO E CONVENCOES DO TINY3D                                  */
/*     Se a imagem sair espelhada/invertida/zoom estranho, mexa AQUI.        */
/* ------------------------------------------------------------------------ */
#define T3D_BASE_FOV_DEG   90.0f  /* FOV horizontal assumido do tiny3d_Project3D() */
#define T3D_EYE_Z_SIGN    -1.0f   /*  1: camera olha p/ -Z (estilo OpenGL); -1: olha p/ +Z */
#define T3D_ROT_SIGN       1.0f   /* sinal dos angulos de MatrixRotationX/Y/Z               */
#define T3D_MUL_AB_FIRST   1      /* 1: MatrixMultiply(a,b) aplica 'a' primeiro (vetor-linha) */

#define SCR_W              848.0f /* espaco 2D do tiny3d_Project2D() */
#define SCR_H              512.0f
#define VTX_BUDGET         22000  /* limite de vertices 3D por quadro (buffer de 1 MB) */
#define FAR_DIST           62.0f  /* distancia maxima de desenho (a neblina ja apagou) */

#define LOOK_INVERT_Y      0      /* 1 = eixo Y invertido na mira */
#define HEADSHOT_MULT      2.0f   /* headshot = 2x dano */
#define FOV_HIP            72.0f
#define FOV_ADS            52.0f

#define PI_F   3.14159265358979f
#define TAU_F  6.28318530717959f

/* ------------------------------------------------------------------------ */
/*  2. MATEMATICA BASICA                                                    */
/* ------------------------------------------------------------------------ */
typedef struct { float x, y, z; } V3;
typedef struct { float m[9]; } R3;           /* rotacao 3x3, vetor-coluna */

static inline V3 v3(float x, float y, float z) { V3 v = { x, y, z }; return v; }
static inline V3 vadd(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 vmul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline V3 vmulv(V3 a, V3 b) { return v3(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float vlen(V3 a) { return sqrtf(vdot(a, a)); }
static inline V3 vnorm(V3 a) { float l = vlen(a); return l > 1e-8f ? vmul(a, 1.0f / l) : v3(0, 0, 0); }
static inline V3 vcross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline V3 vlerp(V3 a, V3 b, float t) { return vadd(a, vmul(vsub(b, a), t)); }

static inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline float smooth01(float x) { x = clampf(x, 0.0f, 1.0f); return x * x * (3.0f - 2.0f * x); }
static inline float minf_(float a, float b) { return a < b ? a : b; }
static inline float maxf_(float a, float b) { return a > b ? a : b; }
static float wrap_pi(float a) { while (a > PI_F) a -= TAU_F; while (a < -PI_F) a += TAU_F; return a; }

static R3 r3_id(void) { R3 r = { { 1, 0, 0, 0, 1, 0, 0, 0, 1 } }; return r; }
static R3 r3_mul(R3 a, R3 b)
{
    R3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
    return r;
}
static V3 r3_app(const R3 *a, V3 v)
{
    return v3(a->m[0] * v.x + a->m[1] * v.y + a->m[2] * v.z,
              a->m[3] * v.x + a->m[4] * v.y + a->m[5] * v.z,
              a->m[6] * v.x + a->m[7] * v.y + a->m[8] * v.z);
}
static V3 r3_appT(const R3 *a, V3 v)         /* multiplica pela transposta (inversa) */
{
    return v3(a->m[0] * v.x + a->m[3] * v.y + a->m[6] * v.z,
              a->m[1] * v.x + a->m[4] * v.y + a->m[7] * v.z,
              a->m[2] * v.x + a->m[5] * v.y + a->m[8] * v.z);
}
static R3 r3_rx(float a) { float c = cosf(a), s = sinf(a); R3 r = { { 1, 0, 0, 0, c, -s, 0, s, c } }; return r; }
static R3 r3_ry(float a) { float c = cosf(a), s = sinf(a); R3 r = { { c, 0, s, 0, 1, 0, -s, 0, c } }; return r; }
static R3 r3_rz(float a) { float c = cosf(a), s = sinf(a); R3 r = { { c, -s, 0, s, c, 0, 0, 0, 1 } }; return r; }

static unsigned g_rng = 2463534242u;         /* xorshift32 */
static float frand(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
    return (float)(g_rng & 0xFFFFFFu) / 16777216.0f;
}

static V3 hex3(unsigned h) { return v3(((h >> 16) & 255) / 255.0f, ((h >> 8) & 255) / 255.0f, (h & 255) / 255.0f); }
static float hue2(float p, float q, float t)
{
    if (t < 0) t += 1;
    if (t > 1) t -= 1;
    if (t < 1.0f / 6) return p + (q - p) * 6 * t;
    if (t < 0.5f) return q;
    if (t < 2.0f / 3) return p + (q - p) * (2.0f / 3 - t) * 6;
    return p;
}
static V3 hsl3(float h, float s, float l)
{
    float q = l < 0.5f ? l * (1 + s) : l + s - l * s, p = 2 * l - q;
    return v3(hue2(p, q, h + 1.0f / 3), hue2(p, q, h), hue2(p, q, h - 1.0f / 3));
}
static unsigned pack_rgba(V3 c, float a)
{
    unsigned r = (unsigned)(clampf(c.x, 0, 1) * 255.0f + 0.5f);
    unsigned g = (unsigned)(clampf(c.y, 0, 1) * 255.0f + 0.5f);
    unsigned b = (unsigned)(clampf(c.z, 0, 1) * 255.0f + 0.5f);
    unsigned al = (unsigned)(clampf(a, 0, 1) * 255.0f + 0.5f);
    return (r << 24) | (g << 16) | (b << 8) | al;
}

/* ------------------------------------------------------------------------ */
/*  3. TRANSFORMACOES HIERARQUICAS (matrix.h + espelho em CPU)              */
/*     Cada Xf carrega a MATRIX do Tiny3D (local->view) e, em paralelo, a   */
/*     rotacao/posicao no mundo - usadas p/ iluminacao e raycast.           */
/* ------------------------------------------------------------------------ */
typedef struct {
    MATRIX m;      /* modelview acumulada (objeto -> olho) */
    R3 r;          /* rotacao acumulada no mundo (ou no espaco da camera, se vs) */
    V3 p;          /* posicao da origem no mundo (ou espaco da camera) */
    float s;       /* escala uniforme acumulada */
    bool lib;      /* atualizar tambem a MATRIX (false = so calculo de CPU) */
    bool vs;       /* true: espaco da camera (arma em 1a pessoa) */
} Xf;

/* aplica 'first' primeiro e depois 'second' */
static MATRIX mx_then(MATRIX first, MATRIX second)
{
#if T3D_MUL_AB_FIRST
    return MatrixMultiply(first, second);
#else
    return MatrixMultiply(second, first);
#endif
}
static MATRIX mx_rx(float a) { return MatrixRotationX(T3D_ROT_SIGN * a); }
static MATRIX mx_ry(float a) { return MatrixRotationY(T3D_ROT_SIGN * a); }
static MATRIX mx_rz(float a) { return MatrixRotationZ(T3D_ROT_SIGN * a); }

/* world->view: T(-cam) * Ry(-yaw) * Rx(-pitch) * Rz(-roll) * zoom */
static MATRIX build_view(V3 cam, float yaw, float pitch, float roll, float zoom)
{
    MATRIX m = MatrixTranslation(-cam.x, -cam.y, -cam.z);
    m = mx_then(m, mx_ry(-yaw));
    m = mx_then(m, mx_rx(-pitch));
    m = mx_then(m, mx_rz(-roll));
    m = mx_then(m, MatrixScale(zoom, zoom, T3D_EYE_Z_SIGN));
    return m;
}
static Xf xf_world(MATRIX view, bool lib)
{
    Xf x; x.m = view; x.r = r3_id(); x.p = v3(0, 0, 0); x.s = 1.0f; x.lib = lib; x.vs = false; return x;
}
static Xf xf_viewspace(float zoom)
{
    Xf x; x.m = MatrixScale(zoom, zoom, T3D_EYE_Z_SIGN); x.r = r3_id(); x.p = v3(0, 0, 0);
    x.s = 1.0f; x.lib = true; x.vs = true; return x;
}
static void xf_translate(Xf *x, V3 o)
{
    x->p = vadd(x->p, r3_app(&x->r, vmul(o, x->s)));
    if (x->lib) x->m = mx_then(MatrixTranslation(o.x, o.y, o.z), x->m);
}
static void xf_rotx(Xf *x, float a) { x->r = r3_mul(x->r, r3_rx(a)); if (x->lib) x->m = mx_then(mx_rx(a), x->m); }
static void xf_roty(Xf *x, float a) { x->r = r3_mul(x->r, r3_ry(a)); if (x->lib) x->m = mx_then(mx_ry(a), x->m); }
static void xf_rotz(Xf *x, float a) { x->r = r3_mul(x->r, r3_rz(a)); if (x->lib) x->m = mx_then(mx_rz(a), x->m); }
static void xf_scale(Xf *x, float s) { x->s *= s; if (x->lib) x->m = mx_then(MatrixScale(s, s, s), x->m); }

/* ------------------------------------------------------------------------ */
/*  4. ILUMINACAO (por face, na cor dos vertices) E NEBLINA                 */
/* ------------------------------------------------------------------------ */
typedef struct { V3 pos; V3 col; float s, rad, k; } PLight;
#define MAX_PL 12
static PLight g_pl[MAX_PL];
static int g_npl;
static int g_light_flash = -1;             /* indice da luz do clarao */


/* ------------------------------------------------------------------------ */
/*  AUDIO: mixer em thread (libaudio). Sons = mesmos do Noite Morta HTML,   */
/*  pre-renderizados em PCM 48 kHz mono 16-bit (sounds.bin, na USRDIR).     */
/* ------------------------------------------------------------------------ */
#include <audio/audio.h>
#include <sys/thread.h>
#include <unistd.h>

enum { SND_SHOT, SND_HIT, SND_CLICK, SND_HURT, SND_KILL, SND_BUY,
       SND_GROAN0, SND_GROAN1, SND_GROAN2, SND_GROAN3, SND_DRONE,
       SND_AK_T, SND_AK_E, SND_SG_SHOT, SND_SG_PB, SND_SG_PF, SND_SG_INS, SND_SG_SHELL, SND_SG_ST,
       SND_COUNT };
static const char *SND_NAME[SND_COUNT] = { "shot", "hit", "click", "hurt", "kill", "buy",
    "groan0", "groan1", "groan2", "groan3", "drone",
    "ak_t", "ak_e", "sg_shot", "sg_pb", "sg_pf", "sg_ins", "sg_shell", "sg_st" };
typedef struct { const short *d; int n; } SndBuf;
static SndBuf g_snd[SND_COUNT];
static short *g_sndmem;
#define NVOICE 24
typedef struct { volatile const short *d; volatile int n, pos; volatile float vol; volatile int loop, tag, on; } Voice;
static Voice g_voice[NVOICE];
static volatile int g_audio_run, g_audio_ok;
static float g_master = 0.8f;

static bool snd_parse(const unsigned char *buf, long sz)
{
    if (sz < 8 || memcmp(buf, "NMSN", 4) != 0) return false;
    unsigned cnt = ((unsigned)buf[4] << 24) | (buf[5] << 16) | (buf[6] << 8) | buf[7];
    size_t dataoff = 8 + (size_t)cnt * 24;
    for (unsigned i = 0; i < cnt; i++) {
        const unsigned char *e = buf + 8 + i * 24;
        unsigned off = ((unsigned)e[16] << 24) | (e[17] << 16) | (e[18] << 8) | e[19];
        unsigned len = ((unsigned)e[20] << 24) | (e[21] << 16) | (e[22] << 8) | e[23];
        for (int k = 0; k < SND_COUNT; k++)
            if (strncmp((const char *)e, SND_NAME[k], 16) == 0) {
                g_snd[k].d = (const short *)(buf + dataoff + (size_t)off * 2); g_snd[k].n = (int)len;
            }
    }
    g_sndmem = (short *)(void *)buf;   /* PPC e big-endian: PCM ja nativo */
    return true;
}

/* Sons embutidos no codigo (source/sounds_data.h). Se o arquivo nao existir, tenta sounds.bin na USRDIR. */
#if defined(__has_include)
#if __has_include("sounds_data.h")
#include "sounds_data.h"
#define NM_EMBEDDED_SOUNDS 1
#endif
#endif

static void snd_load(const char *dir)
{
#ifdef NM_EMBEDDED_SOUNDS
    (void)dir;
    snd_parse(NM_SOUNDS, (long)sizeof NM_SOUNDS);
#else
    char path[512];
    snprintf(path, sizeof path, "%ssounds.bin", dir);
    FILE *f = fopen(path, "rb");
    if (!f) return;
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    unsigned char *buf = (unsigned char *)malloc((size_t)sz);
    if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) { fclose(f); free(buf); return; }
    fclose(f);
    if (!snd_parse(buf, sz)) free(buf);
#endif
}

static int snd_play(int id, float vol, int loop, int tag)
{
    if (!g_audio_ok || id < 0 || id >= SND_COUNT || !g_snd[id].d) return -1;
    for (int i = 0; i < NVOICE; i++)
        if (!g_voice[i].on) {
            Voice *v = &g_voice[i];
            v->d = g_snd[id].d; v->n = g_snd[id].n; v->pos = 0; v->vol = vol; v->loop = loop; v->tag = tag;
            v->on = 1;
            return i;
        }
    return -1;
}
#define SFX(id, vol) snd_play((id), (vol), 0, 0)
#define TAG_CLIP 1
static void snd_stop_tag(int tag)
{
    for (int i = 0; i < NVOICE; i++) if (g_voice[i].on && g_voice[i].tag == tag) g_voice[i].on = 0;
}

static void audio_thread(void *arg)
{
    (void)arg;
    audioPortParam params; audioPortConfig cfg; u32 port;
    if (audioInit() != 0) { sysThreadExit(0); return; }
    params.numChannels = AUDIO_PORT_2CH; params.numBlocks = AUDIO_BLOCK_16; params.attrib = 0; params.level = 1;
    if (audioPortOpen(&params, &port) != 0) { sysThreadExit(0); return; }
    audioGetPortConfig(port, &cfg);
    audioPortStart(port);
    volatile u64 *rd = (volatile u64 *)(u64)cfg.readIndex;
    float *base = (float *)(u64)cfg.audioDataStart;
    u32 idx = 1;
    g_audio_ok = 1;
    while (g_audio_run) {
        while (idx != (u32)*rd) {
            float *out = base + 2 * AUDIO_BLOCK_SAMPLES * idx;
            for (int i = 0; i < AUDIO_BLOCK_SAMPLES; i++) {
                float m = 0;
                for (int k = 0; k < NVOICE; k++) {
                    Voice *v = &g_voice[k];
                    if (!v->on) continue;
                    m += (float)v->d[v->pos] * (1.0f / 32768.0f) * v->vol;
                    if (++v->pos >= v->n) { if (v->loop) v->pos = 0; else v->on = 0; }
                }
                m *= g_master;
                if (m > 1) m = 1; else if (m < -1) m = -1;
                out[i * 2] = m; out[i * 2 + 1] = m;
            }
            idx = (idx + 1) % AUDIO_BLOCK_16;
        }
        usleep(1500);
    }
    audioPortStop(port); audioPortClose(port); audioQuit();
    sysThreadExit(0);
}

static void audio_start(const char *argv0)
{
    char dir[512] = "/dev_hdd0/game/NMORTA001/USRDIR/";
    if (argv0 && argv0[0] == '/') {
        snprintf(dir, sizeof dir, "%s", argv0);
        char *sl = strrchr(dir, '/');
        if (sl) sl[1] = 0;
    }
    snd_load(dir);
    if (!g_sndmem) snd_load("./");
    if (!g_sndmem) return;
    sys_ppu_thread_t tid;
    g_audio_run = 1;
    sysThreadCreate(&tid, audio_thread, NULL, 1000, 64 * 1024, 0, "audio");
}

static V3 g_cam = { 0, 1.5f, 6 };          /* posicao da camera no mundo */
static V3 g_fwd = { 0, 0, -1 };            /* direcao da camera */
static float g_flash;                      /* clarao do tiro (s restantes) */
static bool g_torch = true;                /* lanterna ligada? (L1) */
static float g_tt;                         /* tempo de jogo */
static int g_vtx;                          /* vertices 3D emitidos no quadro */

static const V3 MOON_DIR = { -0.549f, 0.768f, 0.329f };
static const V3 MOON_COL = { 0.34f, 0.42f, 0.66f };
static const V3 HEMI_SKY = { 0.13f, 0.17f, 0.30f };
static const V3 HEMI_GND = { 0.06f, 0.055f, 0.05f };
static const V3 FOG_COL = { 0.027f, 0.039f, 0.071f };
#define FOG_DENS  0.030f
#define PL_GAIN   2.6f
#define SPOT_COS_OUT 0.886f                /* cos(27.5 graus) */
#define SPOT_COS_IN  0.972f

static V3 shade_world(V3 p, V3 n, V3 base)
{
    float hemi = n.y * 0.5f + 0.5f;
    V3 L = vlerp(HEMI_GND, HEMI_SKY, hemi);
    float ml = maxf_(0.0f, vdot(n, MOON_DIR));
    L = vadd(L, vmul(MOON_COL, ml));
    for (int i = 0; i < g_npl; i++) {
        const PLight *l = &g_pl[i];
        if (l->k <= 0.001f) continue;
        V3 d = vsub(l->pos, p);
        float dist = vlen(d);
        if (dist >= l->rad || dist < 1e-4f) continue;
        float a = 1.0f - dist / l->rad; a *= a;
        float ndl = clampf(vdot(n, vmul(d, 1.0f / dist)) * 0.8f + 0.2f, 0.0f, 1.0f);
        L = vadd(L, vmul(l->col, l->s * l->k * a * ndl * PL_GAIN));
    }
    /* lanterna presa a camera */
    {
        V3 d = vsub(p, g_cam);
        float dist = vlen(d);
        if (g_torch && dist < 32.0f && dist > 1e-4f) {
            V3 dn = vmul(d, 1.0f / dist);
            float ca = vdot(dn, g_fwd);
            if (ca > SPOT_COS_OUT) {
                float t = smooth01((ca - SPOT_COS_OUT) / (SPOT_COS_IN - SPOT_COS_OUT));
                float at = powf(1.0f - dist / 32.0f, 1.4f);
                float ndl = maxf_(0.0f, -vdot(n, dn));
                L = vadd(L, vmul(v3(1.0f, 0.94f, 0.82f), 1.9f * t * at * (0.25f + 0.75f * ndl)));
            }
        }
    }
    V3 c = vmulv(base, L);
    {
        float dist = vlen(vsub(p, g_cam));
        float q = FOG_DENS * dist;
        float f = 1.0f - expf(-q * q);
        c = vlerp(c, FOG_COL, f);
    }
    return c;
}

/* luz fixa no espaco da camera, para a arma em primeira pessoa */
static V3 shade_view(V3 n, V3 base)
{
    static const V3 key = { -0.30f, 0.80f, 0.52f };
    float ndl = maxf_(0.0f, vdot(n, key));
    float fr = maxf_(0.0f, n.z);
    float L = 0.30f + 0.52f * ndl + 0.28f * fr;
    if (g_flash > 0.0f) L += 0.55f * fr + 0.25f;
    V3 tint = v3(1.0f, 0.97f, 0.92f);
    return vmulv(base, vmul(tint, L));
}

/* ------------------------------------------------------------------------ */
/*  5. PRIMITIVAS 3D: caixa e cilindro com sombreamento por face            */
/* ------------------------------------------------------------------------ */
static const float FN[6][3] = { { 0, 0, 1 }, { 0, 0, -1 }, { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 } };
static const signed char FV[6][4][3] = {
    { { -1, -1, 1 }, { 1, -1, 1 }, { 1, 1, 1 }, { -1, 1, 1 } },
    { { 1, -1, -1 }, { -1, -1, -1 }, { -1, 1, -1 }, { 1, 1, -1 } },
    { { 1, -1, 1 }, { 1, -1, -1 }, { 1, 1, -1 }, { 1, 1, 1 } },
    { { -1, -1, -1 }, { -1, -1, 1 }, { -1, 1, 1 }, { -1, 1, -1 } },
    { { -1, 1, 1 }, { 1, 1, 1 }, { 1, 1, -1 }, { -1, 1, -1 } },
    { { -1, -1, -1 }, { 1, -1, -1 }, { 1, -1, 1 }, { -1, -1, 1 } }
};

static inline void vtx(float x, float y, float z, unsigned rgba)
{
    tiny3d_VertexPos(x, y, z);
    tiny3d_VertexColor(rgba);
}

/* retorna false se o objeto esta atras da camera / longe demais */
static bool cull_ok(const Xf *x, V3 wc, float rad)
{
    if (x->vs) return true;
    V3 d = vsub(wc, g_cam);
    float lim = FAR_DIST + rad;
    if (vdot(d, d) > lim * lim) return false;
    if (vdot(d, g_fwd) < -rad) return false;
    return true;
}

/* c = centro local, h = meia-extensao. mode 0 = iluminado, 1 = chapado (emissivo) */
static void gl_box(const Xf *x, V3 c, V3 h, V3 base, int mode)
{
    if (g_vtx > VTX_BUDGET) return;
    V3 wc = vadd(x->p, r3_app(&x->r, vmul(c, x->s)));
    if (!cull_ok(x, wc, vlen(h) * x->s)) return;
    V3 eye = x->vs ? v3(0, 0, 0) : g_cam;
    unsigned col[6]; bool vis[6]; int nv = 0;
    for (int f = 0; f < 6; f++) {
        V3 n = v3(FN[f][0], FN[f][1], FN[f][2]);
        V3 nw = r3_app(&x->r, n);
        V3 fl = v3(c.x + n.x * h.x, c.y + n.y * h.y, c.z + n.z * h.z);
        V3 fw = vadd(x->p, r3_app(&x->r, vmul(fl, x->s)));
        vis[f] = vdot(nw, vsub(eye, fw)) > 0.0f;
        if (!vis[f]) continue;
        nv++;
        V3 cc = mode ? base : (x->vs ? shade_view(nw, base) : shade_world(fw, nw, base));
        col[f] = pack_rgba(cc, 1.0f);
    }
    if (!nv) return;
    tiny3d_SetMatrixModelView((MATRIX *)&x->m);
    tiny3d_SetPolygon(TINY3D_QUADS);
    for (int f = 0; f < 6; f++) {
        if (!vis[f]) continue;
        for (int k = 0; k < 4; k++)
            vtx(c.x + FV[f][k][0] * h.x, c.y + FV[f][k][1] * h.y, c.z + FV[f][k][2] * h.z, col[f]);
    }
    tiny3d_End();
    g_vtx += nv * 4;
}

/* cilindro/cone de eixo Y, centrado em c, altura h, raios rt (topo) e rb (base) */
#define MAX_SIDES 16
static void gl_cyl(const Xf *x, V3 c, float rt, float rb, float h, V3 base, int sides, bool caps, int mode)
{
    if (g_vtx > VTX_BUDGET) return;
    if (sides > MAX_SIDES) sides = MAX_SIDES;
    V3 wc = vadd(x->p, r3_app(&x->r, vmul(c, x->s)));
    float rr = sqrtf(maxf_(rt, rb) * maxf_(rt, rb) + h * h * 0.25f) * x->s;
    if (!cull_ok(x, wc, rr)) return;
    V3 eye = x->vs ? v3(0, 0, 0) : g_cam;
    float hh = h * 0.5f;
    unsigned col[MAX_SIDES]; bool vis[MAX_SIDES]; int nv = 0;
    for (int i = 0; i < sides; i++) {
        float am = ((float)i + 0.5f) * TAU_F / sides;
        V3 n = v3(cosf(am), 0, sinf(am));
        V3 nw = r3_app(&x->r, n);
        float rm = (rt + rb) * 0.5f;
        V3 fw = vadd(x->p, r3_app(&x->r, vmul(v3(c.x + n.x * rm, c.y, c.z + n.z * rm), x->s)));
        vis[i] = vdot(nw, vsub(eye, fw)) > 0.0f;
        if (!vis[i]) continue;
        nv++;
        V3 cc = mode ? base : (x->vs ? shade_view(nw, base) : shade_world(fw, nw, base));
        col[i] = pack_rgba(cc, 1.0f);
    }
    unsigned ctop = 0, cbot = 0; bool vtop = false, vbot = false;
    if (caps) {
        V3 nt = r3_app(&x->r, v3(0, 1, 0));
        V3 ft = vadd(x->p, r3_app(&x->r, vmul(v3(c.x, c.y + hh, c.z), x->s)));
        V3 fb = vadd(x->p, r3_app(&x->r, vmul(v3(c.x, c.y - hh, c.z), x->s)));
        vtop = vdot(nt, vsub(eye, ft)) > 0.0f;
        vbot = vdot(nt, vsub(eye, fb)) < 0.0f;
        if (vtop) ctop = pack_rgba(mode ? base : (x->vs ? shade_view(nt, base) : shade_world(ft, nt, base)), 1.0f);
        if (vbot) { V3 nb = vmul(nt, -1.0f); cbot = pack_rgba(mode ? base : (x->vs ? shade_view(nb, base) : shade_world(fb, nb, base)), 1.0f); }
    }
    if (!nv && !vtop && !vbot) return;
    tiny3d_SetMatrixModelView((MATRIX *)&x->m);
    if (nv) {
        tiny3d_SetPolygon(TINY3D_QUADS);
        for (int i = 0; i < sides; i++) {
            if (!vis[i]) continue;
            float a0 = (float)i * TAU_F / sides, a1 = (float)(i + 1) * TAU_F / sides;
            float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);
            vtx(c.x + c1 * rb, c.y - hh, c.z + s1 * rb, col[i]);
            vtx(c.x + c0 * rb, c.y - hh, c.z + s0 * rb, col[i]);
            vtx(c.x + c0 * rt, c.y + hh, c.z + s0 * rt, col[i]);
            vtx(c.x + c1 * rt, c.y + hh, c.z + s1 * rt, col[i]);
        }
        tiny3d_End();
        g_vtx += nv * 4;
    }
    if (vtop || vbot) {
        tiny3d_SetPolygon(TINY3D_TRIANGLES);
        for (int i = 0; i < sides; i++) {
            float a0 = (float)i * TAU_F / sides, a1 = (float)(i + 1) * TAU_F / sides;
            if (vtop) {
                vtx(c.x, c.y + hh, c.z, ctop);
                vtx(c.x + cosf(a1) * rt, c.y + hh, c.z + sinf(a1) * rt, ctop);
                vtx(c.x + cosf(a0) * rt, c.y + hh, c.z + sinf(a0) * rt, ctop);
                g_vtx += 3;
            }
            if (vbot) {
                vtx(c.x, c.y - hh, c.z, cbot);
                vtx(c.x + cosf(a0) * rb, c.y - hh, c.z + sinf(a0) * rb, cbot);
                vtx(c.x + cosf(a1) * rb, c.y - hh, c.z + sinf(a1) * rb, cbot);
                g_vtx += 3;
            }
        }
        tiny3d_End();
    }
}

/* cilindro deitado ao longo de Z (canos das armas) */
static void gl_cylz(const Xf *x, V3 c, float r, float len, V3 base, int sides, int mode)
{
    Xf t = *x;
    xf_translate(&t, c);
    xf_rotx(&t, PI_F * 0.5f);
    gl_cyl(&t, v3(0, 0, 0), r, r, len, base, sides, true, mode);
}

/* segmento (caixa) de A ate B, secao w (x) por d (y) - bracos, carregador, coronha */
static void gl_limb(const Xf *x, V3 a, V3 b, float w, float d, V3 base)
{
    V3 dir = vsub(b, a);
    float len = vlen(dir);
    if (len < 1e-5f) return;
    dir = vmul(dir, 1.0f / len);
    float yaw = atan2f(dir.x, dir.z);
    float pit = -asinf(clampf(dir.y, -1.0f, 1.0f));
    Xf t = *x;
    xf_translate(&t, vmul(vadd(a, b), 0.5f));
    xf_roty(&t, yaw);
    xf_rotx(&t, pit);
    gl_box(&t, v3(0, 0, 0), v3(w * 0.5f, d * 0.5f, len * 0.5f), base, 0);
}

/* ------------------------------------------------------------------------ */
/*  4b. VIBRACAO (ioPadSetActuator)                                         */
/*      motor pequeno = liga/desliga, motor grande = 0..255.                */
/*      rumble(pequeno_on, forca_grande, duracao_s): pedidos simultaneos    */
/*      se combinam (vale a maior forca e a maior duracao).                 */
/* ------------------------------------------------------------------------ */
typedef struct { float st, lt; int lv; } Rumble;
static Rumble g_rum;
static int g_rum_ls = -1, g_rum_ll = -1;
static int g_pad_port = 0;

static void rumble(int small_on, int large, float dur)
{
    if (small_on && dur > g_rum.st) g_rum.st = dur;
    if (large > 0) {
        if (large > g_rum.lv || g_rum.lt <= 0.0f) g_rum.lv = large > 255 ? 255 : large;
        if (dur > g_rum.lt) g_rum.lt = dur;
    }
}
static void rumble_apply(void)
{
    int s = g_rum.st > 0.0f ? 1 : 0;
    int l = g_rum.lt > 0.0f ? g_rum.lv : 0;
    if (s != g_rum_ls || l != g_rum_ll) {
        padActParam act = {0};
        act.small_motor = (u8)s;
        act.large_motor = (u8)l;
        ioPadSetActDirect((u32)g_pad_port, &act);
        g_rum_ls = s; g_rum_ll = l;
    }
}
static void rumble_update(float dt)
{
    if (g_rum.st > 0.0f) g_rum.st -= dt;
    if (g_rum.lt > 0.0f) { g_rum.lt -= dt; if (g_rum.lt <= 0.0f) g_rum.lv = 0; }
    rumble_apply();
}
static void rumble_stop(void) { memset(&g_rum, 0, sizeof g_rum); rumble_apply(); }

/* ------------------------------------------------------------------------ */
/*  6. MUNDO: patio murado, abrigo, carro, barris, postes, arvores          */
/* ------------------------------------------------------------------------ */
enum { PR_BOX, PR_CYL, PR_GLOW };
typedef struct { int type; V3 pos; V3 dim; float rx, rz; V3 col; int sides; bool top; } Prop;
typedef struct { V3 mn, mx; } Aabb;
typedef struct { float x, z, hx, hz; } Col;

#define MAX_PROPS  340
#define MAX_COLS   64
static Prop g_props[MAX_PROPS];   static int g_nprops;
static Aabb g_solids[MAX_PROPS];  static int g_nsolids;
static Col  g_cols[MAX_COLS];     static int g_ncols;
static int  g_barrel_flame[3];    static int g_nbarrel;
static V3   g_stars[160][3];      static int g_nstars;

#define SHOP_X  (-14.0f)
#define SHOP_Z  (-13.3f)

static void add_solid(V3 mn, V3 mx) { if (g_nsolids < MAX_PROPS) { g_solids[g_nsolids].mn = mn; g_solids[g_nsolids].mx = mx; g_nsolids++; } }
static int add_box(float x, float y, float z, float hx, float hy, float hz, unsigned col, bool solid)
{
    if (g_nprops >= MAX_PROPS) return -1;
    Prop *p = &g_props[g_nprops];
    memset(p, 0, sizeof *p);
    p->type = PR_BOX; p->pos = v3(x, y, z); p->dim = v3(hx, hy, hz); p->col = hex3(col);
    if (solid) add_solid(v3(x - hx, y - hy, z - hz), v3(x + hx, y + hy, z + hz));
    return g_nprops++;
}
static int add_glow(float x, float y, float z, float hx, float hy, float hz, unsigned col)
{
    int i = add_box(x, y, z, hx, hy, hz, col, false);
    if (i >= 0) g_props[i].type = PR_GLOW;
    return i;
}
static int add_cyl(float x, float y, float z, float rt, float rb, float h, unsigned col, int sides, bool solid)
{
    if (g_nprops >= MAX_PROPS) return -1;
    Prop *p = &g_props[g_nprops];
    memset(p, 0, sizeof *p);
    p->type = PR_CYL; p->pos = v3(x, y, z); p->dim = v3(rt, rb, h); p->col = hex3(col); p->sides = sides; p->top = true;
    float r = maxf_(rt, rb);
    if (solid) add_solid(v3(x - r, y - h * 0.5f, z - r), v3(x + r, y + h * 0.5f, z + r));
    return g_nprops++;
}
static void add_col(float x, float z, float hx, float hz)
{
    if (g_ncols < MAX_COLS) { g_cols[g_ncols].x = x; g_cols[g_ncols].z = z; g_cols[g_ncols].hx = hx; g_cols[g_ncols].hz = hz; g_ncols++; }
}
/* bloco solido com colisao, altura h apoiado no chao (y0 = base) */
static void wall(float x, float z, float hx, float hz, float h, unsigned col)
{
    add_box(x, h * 0.5f, z, hx, h * 0.5f, hz, col, true);
    add_col(x, z, hx, hz);
}
static void add_light(float x, float y, float z, V3 col, float s, float rad)
{
    if (g_npl < MAX_PL - 1) { g_pl[g_npl].pos = v3(x, y, z); g_pl[g_npl].col = col; g_pl[g_npl].s = s; g_pl[g_npl].rad = rad; g_pl[g_npl].k = 1.0f; g_npl++; }
}
static void lamp(float x, float z)
{
    add_cyl(x, 2.5f, z, 0.07f, 0.09f, 5.0f, 0x2d3236, 8, true);
    add_col(x, z, 0.1f, 0.1f);
    add_box(x, 5.18f, z, 0.30f, 0.05f, 0.30f, 0x1c2024, false);
    add_glow(x, 5.0f, z, 0.13f, 0.09f, 0.13f, 0xffc27a);
    add_light(x, 4.8f, z, v3(1.0f, 0.70f, 0.40f), 1.0f, 22.0f);
}
static void barrel(float x, float z)
{
    add_cyl(x, 0.48f, z, 0.35f, 0.35f, 0.95f, 0x2d3236, 12, true);
    add_cyl(x, 0.48f, z, 0.365f, 0.365f, 0.05f, 0x1d2125, 12, false);
    add_col(x, z, 0.35f, 0.35f);
    g_barrel_flame[g_nbarrel++] = add_glow(x, 1.05f, z, 0.2f, 0.12f, 0.2f, 0xff8a2a);
    add_light(x, 1.3f, z, v3(1.0f, 0.48f, 0.13f), 0.75f, 12.0f);
}
static void tree(float x, float z)
{
    float h = 7.0f + frand() * 4.0f;
    add_cyl(x, h * 0.5f, z, 0.2f, 0.5f, h, 0x1a1410, 7, false);
    for (int i = 0; i < 4; i++) {
        float bx = x + (frand() - 0.5f) * 1.5f, bz = z + (frand() - 0.5f) * 1.5f;
        float by = h * (0.55f + frand() * 0.4f);
        int k = add_box(bx, by, bz, 0.06f, 1.7f, 0.06f, 0x1a1410, false);
        if (k >= 0) { g_props[k].rx = (frand() - 0.5f) * 1.8f; g_props[k].rz = (frand() - 0.5f) * 1.8f; }
    }
}

static void world_init(void)
{
    g_rng = 12345u;
    g_nprops = g_nsolids = g_ncols = g_npl = g_nbarrel = 0;

    /* muros do perimetro (3,6 m) com tampa e pilastras */
    static const float PW[4][4] = { { 0, -30.5f, 31, 0.5f }, { 0, 30.5f, 31, 0.5f }, { -30.5f, 0, 0.5f, 31 }, { 30.5f, 0, 0.5f, 31 } };
    for (int i = 0; i < 4; i++) {
        wall(PW[i][0], PW[i][1], PW[i][2], PW[i][3], 3.6f, 0x5f6162);
        add_box(PW[i][0], 3.72f, PW[i][1], PW[i][2] + 0.12f, 0.12f, PW[i][3] + 0.12f, 0x74767a, false);
        for (int k = -2; k <= 2; k++) {
            float o = k * 12.0f;
            if (i < 2) add_box(o, 1.8f, (i == 0 ? -29.9f : 29.9f), 0.5f, 1.8f, 0.1f, 0x55575a, false);
            else       add_box((i == 2 ? -29.9f : 29.9f), 1.8f, o, 0.1f, 1.8f, 0.5f, 0x55575a, false);
        }
    }
    /* caixotes de madeira (x, z, meia-aresta) */
    static const float CR[10][3] = { { -8, -6, .6f }, { -6.9f, -5.8f, .45f }, { 9, 5, .6f }, { 10.2f, 5.4f, .5f }, { -3, 14, .6f },
                                     { 18, -3, .6f }, { 16, 14, .55f }, { -20, 6, .6f }, { 2, -8, .5f }, { -22, -22, .6f } };
    for (int i = 0; i < 10; i++) {
        float x = CR[i][0], z = CR[i][1], a = CR[i][2];
        wall(x, z, a, a, a * 2, 0x5e4025);
        add_box(x, 0.07f, z, a + 0.012f, 0.07f, a + 0.012f, 0x3a2614, false);
        add_box(x, a * 2 - 0.07f, z, a + 0.012f, 0.07f, a + 0.012f, 0x3a2614, false);
        add_box(x, a, z, a + 0.012f, a * 0.5f, a + 0.012f, 0x6a4a2c, false);
    }
    /* barreiras baixas de concreto */
    wall(0, 12, 3, .3f, 1.1f, 0x5f6162); wall(-12, 10, .3f, 3, 1.1f, 0x5f6162);
    wall(14, -10, 3, .3f, 1.1f, 0x5f6162); wall(20, 10, .3f, 2.5f, 1.1f, 0x5f6162);
    /* abrigo (loja de municao) */
    wall(-14, -15, 4, .2f, 2.7f, 0x5f6162); wall(-18, -12, .2f, 3, 2.7f, 0x5f6162); wall(-10, -12, .2f, 3, 2.7f, 0x5f6162);
    wall(-16.5f, -9, 1.5f, .2f, 2.7f, 0x5f6162); wall(-11.5f, -9, 1.5f, .2f, 2.7f, 0x5f6162);
    add_box(-14, 2.8f, -12, 4.4f, 0.1f, 3.3f, 0x4d4f50, true);
    add_box(-14, 2.5f, -9, 1.0f, 0.2f, 0.25f, 0x4d4f50, false);          /* verga da porta */
    /* carro abandonado */
    wall(8, -16, 1, 2.2f, 1.0f, 0x4a2a22);
    add_box(8, 1.25f, -16.3f, .85f, .25f, 1, 0x3a201a, true);
    add_box(8, 1.28f, -15.3f, .8f, .2f, .04f, 0x10151c, false);           /* para-brisa */
    for (int i = 0; i < 4; i++) add_box(8 + ((i & 1) ? 1.02f : -1.02f), 0.28f, -16 + ((i & 2) ? 1.4f : -1.4f), 0.1f, 0.28f, 0.28f, 0x0e0e0f, false);
    /* terminal verde do abrigo */
    add_box(-14, 0.5f, -14.4f, .9f, .5f, .45f, 0x0c2a12, true);
    add_col(-14, -14.4f, .9f, .45f);
    add_glow(-14, 0.75f, -13.93f, .7f, .18f, .01f, 0x44ff77);
    add_light(SHOP_X, 2.0f, SHOP_Z - 1.0f, v3(0.2f, 1.0f, 0.4f), 0.55f, 9.0f);
    /* postes, barris, arvores */
    lamp(-20, 18); lamp(18, -20); lamp(22, 20);
    barrel(5, -3); barrel(-17, 22); barrel(25, -1);
    for (int i = 0; i < 14; i++) {
        float a = (float)i / 14 * TAU_F + frand() * 0.3f, r = 36.0f + frand() * 8.0f;
        tree(cosf(a) * r, sinf(a) * r);
    }
    /* luz do clarao do tiro (sempre a ultima) */
    g_light_flash = g_npl;
    add_light(0, 0, 0, v3(1.0f, 0.63f, 0.25f), 1.8f, 9.0f);
    g_pl[g_light_flash].k = 0.0f;

    /* estrelas (triangulos minusculos) */
    g_nstars = 160;
    for (int i = 0; i < g_nstars; i++) {
        float a = frand() * TAU_F, b = frand() * 1.3f + 0.15f;
        V3 d = v3(cosf(a) * cosf(b), sinf(b), sinf(a) * cosf(b));
        V3 t1 = vnorm(vcross(d, v3(0, 1, 0))), t2 = vcross(d, t1);
        float sz = 0.25f + frand() * 0.25f;
        V3 c = vmul(d, 120.0f);
        V3 p0 = vadd(c, vmul(t1, sz)), p1 = vadd(vadd(c, vmul(t1, -sz * 0.5f)), vmul(t2, sz * 0.87f)), p2 = vadd(vadd(c, vmul(t1, -sz * 0.5f)), vmul(t2, -sz * 0.87f));
        if (vdot(vcross(vsub(p1, p0), vsub(p2, p0)), d) > 0) { V3 t = p1; p1 = p2; p2 = t; }   /* face voltada p/ a origem */
        g_stars[i][0] = p0; g_stars[i][1] = p1; g_stars[i][2] = p2;
    }
}

/* empurra (x,z) para fora das colisoes - raio r */
static void push_out(float *px, float *pz, float r)
{
    for (int i = 0; i < g_ncols; i++) {
        const Col *c = &g_cols[i];
        float dx = *px - c->x, dz = *pz - c->z;
        float ox = c->hx + r - fabsf(dx), oz = c->hz + r - fabsf(dz);
        if (ox > 0 && oz > 0) {
            if (ox < oz) *px += (dx < 0 ? -1.0f : 1.0f) * ox;
            else         *pz += (dz < 0 ? -1.0f : 1.0f) * oz;
        }
    }
}

static void world_lights_update(void)
{
    for (int i = 0; i < g_npl; i++) {
        if (i == g_light_flash) {
            g_pl[i].pos = vadd(g_cam, vmul(g_fwd, 0.8f));
            g_pl[i].k = g_flash > 0 ? 1.0f : 0.0f;
        } else {
            float b = g_pl[i].s;
            float f = 0.88f + 0.12f * sinf(g_tt * 17.0f + b * 3.0f);
            if (frand() > 0.985f) f -= 0.4f;
            g_pl[i].k = f;
        }
    }
}

static void draw_prop(const Prop *p, MATRIX view)
{
    Xf x = xf_world(view, true);
    xf_translate(&x, p->pos);
    if (p->rx != 0.0f) xf_rotx(&x, p->rx);
    if (p->rz != 0.0f) xf_rotz(&x, p->rz);
    if (p->type == PR_CYL) gl_cyl(&x, v3(0, 0, 0), p->dim.x, p->dim.y, p->dim.z, p->col, p->sides, p->top, 0);
    else gl_box(&x, v3(0, 0, 0), p->dim, p->col, p->type == PR_GLOW ? 1 : 0);
}

/* Tiny3D nao faz clipping no plano near: vertice atras da camera (w<0) estica o poligono
   ("tudo esticado pra baixo"). Entao so emitimos quads inteiros na frente da camera,
   subdividindo os que cruzam o plano (corner colors c00,c01,c11,c10 = (x0,z0),(x0,z1),(x1,z1),(x1,z0)). */
/* ATENCAO: tiny3d_End() com lote vazio NAO fecha o poligono e todo SetPolygon seguinte falha
   (tela preta, ate o 2D). Por isso abrimos o lote so quando ha o primeiro vertice. */
static int g_bo;
static void batch_open(type_polygon t) { if (!g_bo) { tiny3d_SetPolygon(t); g_bo = 1; } }
static void batch_close(void) { if (g_bo) { tiny3d_End(); g_bo = 0; } }
static bool pt_front(float x, float y, float z)
{
    return vdot(vsub(v3(x, y, z), g_cam), g_fwd) > 0.15f;
}
static void gquad(float x0, float x1, float z0, float z1, float y,
                  unsigned c00, unsigned c01, unsigned c11, unsigned c10, int depth)
{
    int n = pt_front(x0, y, z0) + pt_front(x1, y, z0) + pt_front(x1, y, z1) + pt_front(x0, y, z1);
    if (n == 0) return;
    if (n < 4) {
        if (depth <= 0) return;
        float xm = 0.5f * (x0 + x1), zm = 0.5f * (z0 + z1);
        gquad(x0, xm, z0, zm, y, c00, c01, c11, c10, depth - 1);
        gquad(xm, x1, z0, zm, y, c00, c01, c11, c10, depth - 1);
        gquad(x0, xm, zm, z1, y, c00, c01, c11, c10, depth - 1);
        gquad(xm, x1, zm, z1, y, c00, c01, c11, c10, depth - 1);
        return;
    }
    batch_open(TINY3D_QUADS);
    vtx(x0, y, z1, c01); vtx(x1, y, z1, c11); vtx(x1, y, z0, c10); vtx(x0, y, z0, c00);
    g_vtx += 4;
}

/* chao com iluminacao por vertice (gouraud): poças de luz dos postes e do fogo */
#define GT 16
static void draw_ground(MATRIX view)
{
    static unsigned gc[GT + 1][GT + 1];
    const float tile = 64.0f / GT;
    V3 base = v3(0.176f, 0.157f, 0.137f);
    for (int i = 0; i <= GT; i++)
        for (int j = 0; j <= GT; j++) {
            float x = -32.0f + i * tile, z = -32.0f + j * tile;
            unsigned h = (unsigned)(i * 73856093u) ^ (unsigned)(j * 19349663u);
            float var = 0.90f + 0.20f * (float)((h >> 8) & 255) / 255.0f;
            gc[i][j] = pack_rgba(shade_world(v3(x, 0, z), v3(0, 1, 0), vmul(base, var)), 1.0f);
        }
    MATRIX m = view;
    tiny3d_SetMatrixModelView(&m);
    g_bo = 0;
    for (int i = 0; i < GT; i++)
        for (int j = 0; j < GT; j++) {
            float x0 = -32.0f + i * tile, z0 = -32.0f + j * tile, x1 = x0 + tile, z1 = z0 + tile;
            V3 mid = v3((x0 + x1) * 0.5f, 0, (z0 + z1) * 0.5f);
            if (!cull_ok(&(Xf){ .vs = false }, mid, tile)) continue;
            gquad(x0, x1, z0, z1, 0.0f, gc[i][j], gc[i][j + 1], gc[i + 1][j + 1], gc[i + 1][j], 3);
        }
    batch_close();
    /* terreno externo, escuro */
    unsigned oc = pack_rgba(vmul(FOG_COL, 0.9f), 1.0f);
    for (int i = -20; i < 20; i++)
        for (int j = -20; j < 20; j++) {
            float x0 = i * 10.0f, z0 = j * 10.0f;
            if (x0 >= -32 && x0 + 10 <= 32 && z0 >= -32 && z0 + 10 <= 32) continue;
            if (!cull_ok(&(Xf){ .vs = false }, v3(x0 + 5, 0, z0 + 5), 8.0f)) continue;
            gquad(x0, x0 + 10, z0, z0 + 10, -0.03f, oc, oc, oc, oc, 3);
        }
    batch_close();
}

static void draw_sky(float yaw, float pitch, float roll, float zoom)
{
    MATRIX m = build_view(v3(0, 0, 0), yaw, pitch, roll, zoom);     /* so rotacao: o ceu acompanha a camera */
    tiny3d_SetMatrixModelView(&m);
    unsigned sc = pack_rgba(v3(0.80f, 0.85f, 1.0f), 1.0f);
    g_bo = 0;
    for (int i = 0; i < g_nstars; i++)
    {
        if (vdot(g_stars[i][0], g_fwd) < 0.2f || vdot(g_stars[i][1], g_fwd) < 0.2f || vdot(g_stars[i][2], g_fwd) < 0.2f) continue; /* sem clipping */
        batch_open(TINY3D_TRIANGLES);
        for (int k = 0; k < 3; k++) vtx(g_stars[i][k].x, g_stars[i][k].y, g_stars[i][k].z, sc);
    }
    batch_close();
    /* lua: disco de 14 lados */
    V3 d = vnorm(v3(-60, 55, 30));
    V3 t1 = vnorm(vcross(d, v3(0, 1, 0))), t2 = vcross(d, t1);
    V3 c = vmul(d, 110.0f);
    unsigned mc = pack_rgba(v3(0.89f, 0.92f, 1.0f), 1.0f);
    g_bo = 0;
    for (int i = 0; i < 14; i++) {
        float a0 = (float)i / 14 * TAU_F, a1 = (float)(i + 1) / 14 * TAU_F;
        V3 p0 = vadd(c, vadd(vmul(t1, cosf(a0) * 4.6f), vmul(t2, sinf(a0) * 4.6f)));
        V3 p1 = vadd(c, vadd(vmul(t1, cosf(a1) * 4.6f), vmul(t2, sinf(a1) * 4.6f)));
        if (vdot(vcross(vsub(p0, c), vsub(p1, c)), d) > 0) { V3 t = p0; p0 = p1; p1 = t; }
        if (vdot(c, g_fwd) < 1.0f || vdot(p0, g_fwd) < 1.0f || vdot(p1, g_fwd) < 1.0f) continue;
        batch_open(TINY3D_TRIANGLES);
        vtx(c.x, c.y, c.z, mc); vtx(p0.x, p0.y, p0.z, mc); vtx(p1.x, p1.y, p1.z, mc);
    }
    batch_close();
}

static void draw_world(MATRIX view)
{
    draw_ground(view);
    for (int i = 0; i < g_nprops; i++) draw_prop(&g_props[i], view);
    /* chamas dos barris tremulando */
    for (int i = 0; i < g_nbarrel; i++) {
        Prop *p = &g_props[g_barrel_flame[i]];
        p->dim.y = 0.10f + 0.07f * (0.5f + 0.5f * sinf(g_tt * 13.0f + i * 2.0f));
        p->dim.x = p->dim.z = 0.17f + 0.04f * sinf(g_tt * 9.0f + i);
    }
}

/* ------------------------------------------------------------------------ */
/*  7. ESTADO DO JOGADOR, PARTICULAS E RAYCAST                              */
/* ------------------------------------------------------------------------ */
typedef struct { float x, z, yaw, pitch, hp, hurtT, bob; int pts; } Player;
static Player P;
static int g_kills, g_wave, g_toSpawn, g_best;
static float g_spawnT, g_brk, g_hurtV, g_shake, g_hitmark;
static char g_msg[48]; static float g_msgT;

static void set_msg(const char *s, float t) { snprintf(g_msg, sizeof g_msg, "%s", s); g_msgT = t; }

typedef struct { V3 p, v; float life, size; V3 col; } Fx;
#define MAX_FX 110
static Fx g_fx[MAX_FX];

static void fx_burst(V3 p, int n, V3 col, float spd, float size)
{
    for (int i = 0; i < n; i++) {
        Fx *f = NULL;
        for (int k = 0; k < MAX_FX; k++) if (g_fx[k].life <= 0) { f = &g_fx[k]; break; }
        if (!f) return;
        f->p = p;
        f->v = v3((frand() - 0.5f) * spd, frand() * spd * 0.8f, (frand() - 0.5f) * spd);
        f->life = 0.5f + frand() * 0.6f; f->col = col; f->size = size;
    }
}
static void fx_update(float dt)
{
    for (int i = 0; i < MAX_FX; i++) {
        Fx *f = &g_fx[i];
        if (f->life <= 0) continue;
        f->life -= dt; f->v.y -= 9.0f * dt;
        f->p = vadd(f->p, vmul(f->v, dt));
        if (f->p.y < 0.03f) { f->p.y = 0.03f; f->v = v3(0, 0, 0); }
    }
}
static void fx_draw(MATRIX view)
{
    for (int i = 0; i < MAX_FX; i++) {
        const Fx *f = &g_fx[i];
        if (f->life <= 0) continue;
        Xf x = xf_world(view, true);
        xf_translate(&x, f->p);
        gl_box(&x, v3(0, 0, 0), v3(f->size, f->size, f->size), f->col, 0);
    }
}

/* ---- zumbis ---- */
enum { PT_TORSO, PT_HEAD, PT_ARML, PT_ARMR, PT_LEGL, PT_LEGR, PT_COUNT };
enum { ZS_RISE, ZS_WALK, ZS_ATK };
#define MAX_Z 40
#define PB_MAX 12
typedef struct { R3 r; V3 p; float s; V3 c, h; int id; } PartBox;
typedef struct {
    float bd_rx, bd_py, bd_pz, hips_y;
    float t_rx, t_ry, t_rz;
    float h_rx, h_ry, h_rz, jaw;
    float sh_rx[2], sh_rz[2], fo_rx[2], hp_rx[2], kn_rx[2];
} ZPose;
typedef struct {
    bool used, dead, crawl, limp, armDrop, hitDone, headGone;
    bool sev[PT_COUNT];
    float ld[PT_COUNT];
    int st, id;
    V3 pos; float yaw, hp, ph, rise, flinch, atkT, dieT, stuck, side, sideT, t0, sp, crawlK, hw, tw, scale;
    V3 skin, shirt, pants;
    ZPose q;
    PartBox pb[PB_MAX]; int npb;
} Zombie;
static Zombie g_z[MAX_Z];
static int g_zid;

static bool ray_aabb(V3 o, V3 d, V3 mn, V3 mx, float *tout)
{
    float t0 = 0.0f, t1 = 1e9f;
    const float oo[3] = { o.x, o.y, o.z }, dd[3] = { d.x, d.y, d.z }, a[3] = { mn.x, mn.y, mn.z }, b[3] = { mx.x, mx.y, mx.z };
    for (int i = 0; i < 3; i++) {
        if (fabsf(dd[i]) < 1e-9f) { if (oo[i] < a[i] || oo[i] > b[i]) return false; continue; }
        float inv = 1.0f / dd[i], ta = (a[i] - oo[i]) * inv, tb = (b[i] - oo[i]) * inv;
        if (ta > tb) { float t = ta; ta = tb; tb = t; }
        if (ta > t0) t0 = ta;
        if (tb < t1) t1 = tb;
        if (t0 > t1) return false;
    }
    *tout = t0;
    return true;
}
static bool ray_obb(const PartBox *b, V3 o, V3 d, float *tout)
{
    float is = 1.0f / b->s;
    V3 lo = vmul(r3_appT(&b->r, vsub(o, b->p)), is), ld = vmul(r3_appT(&b->r, d), is);
    return ray_aabb(lo, ld, vsub(b->c, b->h), vadd(b->c, b->h), tout);
}

typedef struct { float t; int zi, part; V3 pt; } Hit;      /* zi = -1: cenario */
static bool cast_ray(V3 o, V3 d, Hit *hit)
{
    float best = 80.0f; bool found = false;
    hit->zi = -1; hit->part = -1;
    for (int i = 0; i < g_nsolids; i++) {
        float t;
        if (ray_aabb(o, d, g_solids[i].mn, g_solids[i].mx, &t) && t < best) { best = t; found = true; hit->zi = -1; }
    }
    for (int i = 0; i < MAX_Z; i++) {
        const Zombie *z = &g_z[i];
        if (!z->used || z->dead) continue;
        for (int k = 0; k < z->npb; k++) {
            float t;
            if (ray_obb(&z->pb[k], o, d, &t) && t < best) { best = t; found = true; hit->zi = i; hit->part = z->pb[k].id; }
        }
    }
    if (found) { hit->t = best; hit->pt = vadd(o, vmul(d, best)); }
    return found;
}

static const V3 BLOOD = { 0.43f, 0.04f, 0.04f };

static bool g_dead_flag;                       /* jogador morto: ignora novos golpes */
static void player_hurt(float n)
{
    if (g_dead_flag) return;
    P.hp -= n; P.hurtT = 4.0f; g_hurtV = 1.0f; g_shake = 0.5f;
    SFX(SND_HURT, 1.0f);
    /* golpe de zumbi: quanto maior o dano, mais forte e mais longa a vibracao */
    rumble(1, (int)(80.0f + n * 6.0f), 0.16f + n * 0.007f);
}

static void sever_part(Zombie *z, int part, V3 pt)
{
    z->sev[part] = true;
    fx_burst(pt, 14, BLOOD, 4.0f, 0.04f);
    fx_burst(pt, 3, z->skin, 3.0f, 0.09f);               /* pedaco voando */
    if (part == PT_LEGL || part == PT_LEGR) { z->crawl = true; z->limp = false; }
}

static void zombie_hit(Zombie *z, int part, V3 pt, float scale, bool quiet)
{
    if (z->dead) return;
    static const float mult[PT_COUNT] = { 1.0f, HEADSHOT_MULT, 0.55f, 0.55f, 0.55f, 0.55f };
    float d = 36.0f * mult[part] * scale;
    z->hp -= d; z->flinch = 1.0f; g_hitmark = 0.12f;
    if (!quiet) SFX(SND_HIT, 1.0f);
    fx_burst(pt, quiet ? 3 : (part == PT_HEAD ? 14 : 7), BLOOD, 3.2f, 0.04f);
    if (part != PT_HEAD && part != PT_TORSO) {
        z->ld[part] += d;
        if (z->ld[part] > 36.0f && !z->sev[part]) sever_part(z, part, pt);
    }
    if (z->hp <= 0) {
        z->dead = true; z->dieT = 0; g_kills++;
        SFX(SND_KILL, 1.0f);
        bool hs = part == PT_HEAD;
        P.pts += hs ? 100 : 60;
        if (hs) { z->headGone = true; fx_burst(pt, 28, BLOOD, 5.0f, 0.04f); }
    } else if (!quiet) P.pts += 10;
}

static void zombie_spawn(void)
{
    Zombie *z = NULL;
    for (int i = 0; i < MAX_Z; i++) if (!g_z[i].used) { z = &g_z[i]; break; }
    if (!z) return;
    memset(z, 0, sizeof *z);
    z->used = true; z->id = g_zid++;
    z->hp = 100.0f + (float)(g_wave - 1 > 12 ? 12 : (g_wave - 1 < 0 ? 0 : g_wave - 1)) * 30.0f;
    z->t0 = frand() * 10.0f; z->ph = frand() * 6.0f;
    z->limp = frand() < 0.3f; z->armDrop = frand() < 0.2f;
    z->st = ZS_RISE;
    float runp = minf_(0.45f, (float)(g_wave - 2) * 0.09f);
    z->sp = minf_(3.6f, frand() < runp ? 2.8f + frand() * 0.8f : 0.85f + frand() * 0.55f + g_wave * 0.04f);
    bool run = z->sp > 2.2f;
    z->skin = hsl3(0.27f + frand() * 0.06f, run ? 0.5f : 0.35f, (run ? 0.34f : 0.42f) + frand() * 0.1f);
    static const unsigned SH[4] = { 0x6b4228, 0x4a5a6b, 0x6b2f2f, 0x3a3f4a };
    static const unsigned PN[3] = { 0x4a3322, 0x2d2a26, 0x23262d };
    z->shirt = hex3(SH[(int)(frand() * 4) & 3]);
    z->pants = hex3(PN[(int)(frand() * 3) % 3]);
    z->scale = 0.96f + frand() * 0.12f;
    float bd2 = -1; V3 best = v3(0, 0, 0);
    for (int i = 0; i < 6; i++) {
        float a = frand() * TAU_F;
        float x = clampf(cosf(a) * 40.0f, -27, 27), zz = clampf(sinf(a) * 40.0f, -27, 27);
        float d = hypotf(x - P.x, zz - P.z);
        if (d > bd2 && (d > 14.0f || i == 5)) { bd2 = d; best = v3(x, 0, zz); }
    }
    z->pos = v3(best.x, -1.5f, best.z);
    z->yaw = atan2f(P.x - best.x, P.z - best.z);
    z->hw = z->tw = z->yaw;
    fx_burst(v3(best.x, 0.1f, best.z), 14, hex3(0x4a3f30), 3.0f, 0.05f);
}

static void zombie_update(Zombie *z, float dt)
{
    ZPose *q = &z->q;
    if (z->dead) {
        z->dieT += dt;
        float g = minf_(1.0f, dt * 6.0f);
        q->bd_rx += ((z->crawl ? 1.45f : -1.45f) - q->bd_rx) * g;
        q->bd_pz += ((z->crawl ? -0.8f : 0.85f) - q->bd_pz) * g;
        q->bd_py += (0.16f - q->bd_py) * g;
        for (int k = 0; k < 2; k++) {
            q->sh_rx[k] += (0.3f - q->sh_rx[k]) * g;
            q->fo_rx[k] += (-0.2f - q->fo_rx[k]) * g;
            q->hp_rx[k] *= 1 - g; q->kn_rx[k] *= 1 - g;
        }
        q->t_rx *= 1 - g;
        if (z->dieT > 6.0f) z->pos.y -= dt * 0.25f;
        if (z->dieT > 9.0f) z->used = false;
        return;
    }
    float t = g_tt + z->t0;
    float dx = P.x - z->pos.x, dz = P.z - z->pos.z, d = hypotf(dx, dz);
    bool moving = false;
    if (z->st == ZS_RISE) {
        z->rise += dt / 1.7f;
        float r = minf_(z->rise, 1.0f);
        z->pos.y = -1.5f * (1.0f - r * r);
        if (z->rise >= 1.0f) { z->pos.y = 0; z->st = ZS_WALK; }
    } else {
        float df = wrap_pi(atan2f(dx, dz) - z->yaw);
        z->yaw += df * minf_(1.0f, dt * (z->crawl ? 2.0f : 3.0f));
        if (d < 1.15f || (z->st == ZS_ATK && d < 1.4f)) {
            z->st = ZS_ATK;
            z->atkT += dt / (z->crawl ? 1.4f : 1.1f);
            if (z->atkT >= 0.55f && !z->hitDone) { z->hitDone = true; if (d < 1.7f) player_hurt(z->crawl ? 15.0f : 22.0f); }
            if (z->atkT >= 1.0f) { z->atkT = 0; z->hitDone = false; }
        } else {
            z->st = ZS_WALK; z->atkT = 0; z->hitDone = false;
            float v = z->sp * (z->flinch > 0.5f ? 0.3f : 1.0f) * (z->crawl ? 0.45f : 1.0f) * (z->limp ? 0.8f : 1.0f);
            float a = z->yaw + z->side, ox = z->pos.x, oz = z->pos.z;
            z->pos.x += sinf(a) * v * dt; z->pos.z += cosf(a) * v * dt;
            for (int i = 0; i < MAX_Z; i++) {
                const Zombie *o = &g_z[i];
                if (o == z || !o->used || o->dead) continue;
                float ex = z->pos.x - o->pos.x, ez = z->pos.z - o->pos.z, ed = hypotf(ex, ez);
                if (ed < 0.6f && ed > 0.001f) { z->pos.x += ex / ed * (0.6f - ed) * 0.5f; z->pos.z += ez / ed * (0.6f - ed) * 0.5f; }
            }
            push_out(&z->pos.x, &z->pos.z, 0.3f);
            z->pos.x = clampf(z->pos.x, -29.3f, 29.3f); z->pos.z = clampf(z->pos.z, -29.3f, 29.3f);
            z->stuck = hypotf(z->pos.x - ox, z->pos.z - oz) < v * dt * 0.4f ? z->stuck + dt : 0;
            if (z->stuck > 0.7f) { z->side = (frand() < 0.5f ? -1.0f : 1.0f) * 1.3f; z->sideT = 1.3f; z->stuck = 0; }
            if (z->sideT > 0) { z->sideT -= dt; if (z->sideT <= 0) z->side = 0; }
            moving = true;
        }
    }
    float ds = atan2f(dx, dz);
    z->hw += wrap_pi(ds - z->hw) * minf_(1.0f, dt * 14.0f);
    z->tw += wrap_pi(ds - z->tw) * minf_(1.0f, dt * 7.0f);
    z->crawlK += ((z->crawl ? 1.0f : 0.0f) - z->crawlK) * minf_(1.0f, dt * 4.0f);
    if (moving) z->ph += dt * z->sp * (z->crawl ? 2.2f : 2.3f) * (z->limp ? 0.85f : 1.0f);

    float p = z->ph, kc = z->crawlK;
    float e = z->st == ZS_RISE ? minf_(z->rise, 1.0f) : 1.0f;
    float fl = minf_(1.0f, z->flinch);
    z->flinch = maxf_(0.0f, z->flinch - dt * 3.0f);
    float a = z->atkT; bool atk = z->st == ZS_ATK;
    float smash = (atk && a > 0.5f) ? sinf((a - 0.5f) * 2.0f * PI_F) : 0.0f;
    q->bd_rx = 1.45f * kc; q->bd_py = 0.2f * kc; q->bd_pz = -0.8f * kc;
    q->hips_y = 0.704f - (z->limp ? 0.06f : 0.0f) + (moving ? fabsf(sinf(p)) * 0.035f * (1 - kc) : 0.0f);
    float twd = clampf(wrap_pi(z->tw - z->yaw), -0.8f, 0.8f);
    q->t_rx = ((z->sp > 2.2f ? 0.4f : 0.16f) + (moving ? sinf(p * 2) * 0.03f : 0.0f)) * (1 - kc) - 0.55f * fl + 0.7f * (1 - e) + smash * 0.3f;
    q->t_ry = sinf(p) * 0.18f * (moving ? 1.0f : 0.0f) + twd * (1 - kc);
    q->t_rz = (z->limp ? 0.08f : 0.0f) * sinf(p);
    q->h_rx = 0.15f - 1.4f * kc + fl * 0.4f;
    q->h_ry = clampf(wrap_pi(z->hw - z->yaw) - twd * (1 - kc), -1.3f, 1.3f) + sinf(t * 0.5f) * 0.1f;
    q->h_rz = sinf(t * 0.7f + z->id) * 0.22f;
    q->jaw = 0.2f + sinf(t * 5.0f + z->id) * 0.2f + (atk ? 0.4f : 0.0f);
    for (int k = 0; k < 2; k++) {
        float s = k ? 1.0f : -1.0f, ph = k ? PI_F : 0.0f;
        bool lim = z->limp && k == 0;
        q->hp_rx[k] = -sinf(p + ph) * 0.6f * (lim ? 0.4f : 1.0f) * (1 - kc);
        q->kn_rx[k] = maxf_(0.0f, cosf(p + ph)) * (lim ? 0.5f : 1.0f) * (1 - kc) + (lim ? 0.3f : 0.0f);
        float b = -1.4f + sinf(p * 0.5f + ph) * 0.12f;
        if (z->armDrop && k == 1) b = -0.25f + sinf(p + ph) * 0.25f;
        if (atk) b = -1.35f - 1.1f * sinf(minf_(a, 0.5f) / 0.5f * PI_F * 0.5f) + (a > 0.5f ? (a - 0.5f) * 4.6f : 0.0f);
        b = b * (1 - kc) + (-2.7f + sinf(p + ph) * 0.55f) * kc;
        b -= (1 - e) * 0.5f;
        q->sh_rx[k] = b;
        q->sh_rz[k] = s * (0.12f + 0.05f * sinf(p + ph));
        q->fo_rx[k] = -0.45f - (atk ? 0.2f : 0.0f) + sinf(p + ph) * 0.1f;
    }
}

/* percorre o esqueleto: draw=false coleta as caixas de colisao p/ raycast; draw=true desenha */
static void zpart(Zombie *z, const Xf *x, bool draw, int id, V3 c, V3 h, V3 col)
{
    if (draw) { gl_box(x, c, h, col, 0); return; }
    if (id < 0 || z->npb >= PB_MAX) return;
    PartBox *b = &z->pb[z->npb++];
    b->r = x->r; b->p = x->p; b->s = x->s; b->c = c; b->h = h; b->id = id;
}

static void zombie_walk(Zombie *z, Xf root, bool draw)
{
    const ZPose *q = &z->q;
    const V3 skin = z->skin, dark = vmul(z->skin, 0.7f), shirt = z->shirt, pants = z->pants;
    const V3 gore = hex3(0x6a2a22), mouth = hex3(0x120808), shoe = hex3(0x141211), eye = hex3(0xffd23a);
    if (!draw) z->npb = 0;                 /* so a coleta (nao o desenho) refaz as caixas */
    Xf r = root;
    xf_translate(&r, z->pos); xf_roty(&r, z->yaw); xf_scale(&r, z->scale);
    Xf bd = r;
    xf_translate(&bd, v3(0, q->bd_py, q->bd_pz)); xf_rotx(&bd, q->bd_rx);
    Xf hips = bd;
    xf_translate(&hips, v3(0, q->hips_y, 0));
    Xf tor = hips;
    xf_rotx(&tor, q->t_rx); xf_roty(&tor, q->t_ry); xf_rotz(&tor, q->t_rz);

    zpart(z, &tor, draw, PT_TORSO, v3(0, 0.352f, 0), v3(0.317f, 0.352f, 0.176f), shirt);
    if (draw) gl_box(&tor, v3(0.127f, 0.436f, 0.183f), v3(0.085f, 0.10f, 0.007f), gore, 0);
    if (draw) gl_box(&tor, v3(0, 0.02f, 0), v3(0.325f, 0.03f, 0.18f), vmul(pants, 1.1f), 0);   /* cinto */

    if (!z->headGone) {
        Xf hd = tor;
        xf_translate(&hd, v3(0, 0.9f, 0)); xf_rotx(&hd, q->h_rx); xf_roty(&hd, q->h_ry); xf_rotz(&hd, q->h_rz);
        if (draw) gl_cyl(&hd, v3(0, 0, 0), 0.19f, 0.16f, 0.40f, skin, 10, true, 0);
        else zpart(z, &hd, false, PT_HEAD, v3(0, 0, 0), v3(0.19f, 0.20f, 0.19f), skin);
        if (draw) {
            gl_box(&hd, v3(-0.07f, 0.03f, 0.18f), v3(0.025f, 0.03f, 0.012f), eye, 1);
            gl_box(&hd, v3(0.07f, 0.03f, 0.18f), v3(0.025f, 0.03f, 0.012f), eye, 1);
            Xf jw = hd;
            xf_translate(&jw, v3(0, -0.08f, 0.06f)); xf_rotx(&jw, q->jaw * 0.7f);
            gl_box(&jw, v3(0, -0.02f, 0.06f), v3(0.075f, 0.022f, 0.07f), dark, 0);
            gl_box(&hd, v3(0, -0.075f, 0.172f), v3(0.06f, 0.016f, 0.012f), mouth, 0);
        }
    } else if (draw) {
        gl_box(&tor, v3(0, 0.72f, 0), v3(0.07f, 0.03f, 0.07f), hex3(0x5a1010), 0);
    }

    for (int k = 0; k < 2; k++) {
        float s = k ? 1.0f : -1.0f;
        if (!z->sev[PT_ARML + k]) {
            Xf sh = tor;
            xf_translate(&sh, v3(s * 0.436f, 0.634f, 0)); xf_rotx(&sh, q->sh_rx[k]); xf_rotz(&sh, q->sh_rz[k]);
            zpart(z, &sh, draw, PT_ARML + k, v3(0, -0.175f, 0), v3(0.105f, 0.175f, 0.105f), skin);
            Xf fo = sh;
            xf_translate(&fo, v3(0, -0.35f, 0)); xf_rotx(&fo, q->fo_rx[k]);
            zpart(z, &fo, draw, PT_ARML + k, v3(0, -0.175f, 0), v3(0.095f, 0.175f, 0.095f), skin);
            if (draw) gl_box(&fo, v3(0, -0.385f, 0), v3(0.07f, 0.05f, 0.085f), dark, 0);
        }
        if (!z->sev[PT_LEGL + k]) {
            Xf hp = hips;
            xf_translate(&hp, v3(s * 0.155f, 0, 0)); xf_rotx(&hp, q->hp_rx[k]);
            zpart(z, &hp, draw, PT_LEGL + k, v3(0, -0.175f, 0), v3(0.134f, 0.175f, 0.134f), pants);
            Xf kn = hp;
            xf_translate(&kn, v3(0, -0.35f, 0)); xf_rotx(&kn, q->kn_rx[k]);
            zpart(z, &kn, draw, PT_LEGL + k, v3(0, -0.175f, 0), v3(0.12f, 0.175f, 0.12f), pants);
            if (draw) gl_box(&kn, v3(0, -0.385f, 0.07f), v3(0.115f, 0.04f, 0.17f), shoe, 0);
        }
    }
}

static void zombies_collect(void)
{
    Xf root = xf_world(MatrixIdentity(), false);
    for (int i = 0; i < MAX_Z; i++) if (g_z[i].used && !g_z[i].dead) zombie_walk(&g_z[i], root, false);
}
static void zombies_draw(MATRIX view)
{
    Xf root = xf_world(view, true);
    for (int i = 0; i < MAX_Z; i++) if (g_z[i].used) zombie_walk(&g_z[i], root, true);
}

/* ------------------------------------------------------------------------ */
/*  8. ENTRADA (DualShock 3)                                                */
/* ------------------------------------------------------------------------ */
typedef struct {
    float lx, ly, rx, ry;                 /* -1..1 ; ly/ry positivos = cima */
    bool fire, ads, sprint;               /* R2, L2, L3 (mantidos) */
    bool reload, swap, buy, start, torch; /* quadrado, triangulo, circulo, start, L1 (borda) */
} Input;

static float stick_axis(int v)
{
    float f = ((float)v - 128.0f) / 128.0f;
    float a = fabsf(f);
    if (a < 0.18f) return 0.0f;
    a = (a - 0.18f) / 0.82f;
    return f < 0 ? -a : a;
}
static float look_curve(float v) { float a = powf(fabsf(v), 1.5f); return v < 0 ? -a : a; }

static void pad_poll(Input *in)
{
    static padInfo pinfo; static padData pdata; static unsigned prev = 0;
    memset(in, 0, sizeof *in);
    ioPadGetInfo(&pinfo);
    for (int i = 0; i < MAX_PADS; i++) {
        if (!pinfo.status[i]) continue;
        g_pad_port = i;
        ioPadGetData(i, &pdata);
        if (pdata.len <= 0) break;
        unsigned m = 0;
        if (pdata.BTN_SQUARE)   m |= 1u;
        if (pdata.BTN_TRIANGLE) m |= 2u;
        if (pdata.BTN_CIRCLE)   m |= 4u;
        if (pdata.BTN_START)    m |= 8u;
        if (pdata.BTN_L1)       m |= 16u;
        unsigned e = m & ~prev; prev = m;
        in->reload = e & 1u; in->swap = e & 2u; in->buy = e & 4u; in->start = e & 8u; in->torch = e & 16u;
        in->fire = pdata.BTN_R2 != 0;
        in->ads = pdata.BTN_L2 != 0;
        in->sprint = pdata.BTN_L3 != 0;
        in->lx = stick_axis(pdata.ANA_L_H);
        in->ly = -stick_axis(pdata.ANA_L_V);
        if (fabsf(in->lx) < 0.01f)
            in->lx = pdata.BTN_LEFT ? -1.0f : (pdata.BTN_RIGHT ? 1.0f : 0.0f);
        if (fabsf(in->ly) < 0.01f)
            in->ly = pdata.BTN_UP ? 1.0f : (pdata.BTN_DOWN ? -1.0f : 0.0f);
        in->rx = look_curve(stick_axis(pdata.ANA_R_H));
        in->ry = look_curve(-stick_axis(pdata.ANA_R_V));
        break;
    }
}

/* ------------------------------------------------------------------------ */
/*  9. ARMAS: AK-47 e escopeta pump                                         */
/* ------------------------------------------------------------------------ */
typedef struct { int mag, res; } WSt;
static WSt g_w[2];
static const int WRES[2] = { 210, 54 };
static const char *WNAME[2] = { "AK-47", "PUMP 12" };
static int W;                                  /* arma atual */
static float fcd, rec, kick, adsT, sw, mvS, g_fov = FOV_HIP;
static int swT = -1;
static bool g_ads;
/* AK */
static float rl = -1, rlD; static bool tac;
/* escopeta */
static int sS; static float sT, sU, pT = 9.0f, sgR, sgdn; static bool sLd, sFin, pLk;
static int g_pk = 3;                           /* estagio dos sons do bombeamento */
/* pose da arma (espaco da camera) */
static float gp_x, gp_y, gp_z, gp_rx, gp_ry, gp_rz, gp_po, gp_magoff, gp_hdl;
static bool gp_magvis = true;
static float gp_lhk;

static void weapons_reset(void)
{
    g_w[0].mag = 30; g_w[0].res = 120; g_w[1].mag = 6; g_w[1].res = 30;
    W = 0; rl = -1; sS = 0; sT = sU = 0; pT = 9.0f; sgR = sgdn = 0; sLd = sFin = pLk = false;
    swT = -1; sw = 0; fcd = 0; rec = kick = adsT = 0; g_ads = false; g_flash = 0; gp_magvis = true; gp_magoff = 0;
}

static void do_reload(void)
{
    if (!(sw < 0.05f) || swT >= 0) return;
    if (W == 0) {
        if (rl < 0 && g_w[0].mag < 30 && g_w[0].res > 0) { tac = g_w[0].mag > 0; rlD = tac ? 2.6f : 3.4f; rl = 0; snd_stop_tag(TAG_CLIP); snd_play(tac ? SND_AK_T : SND_AK_E, 0.9f, 0, TAG_CLIP); }
    } else if (sS == 0 && rl < 0 && g_w[1].mag < 6 && g_w[1].res > 0) {
        sS = 1; sT = sU = 0; sLd = sFin = false; rl = 0;
        snd_stop_tag(TAG_CLIP); snd_play(SND_SG_ST, 0.8f, 0, TAG_CLIP);
    }
}
static void do_swap(void)
{
    if (swT >= 0) return;
    swT = 1 - W; rl = -1; sS = 0; sLd = sFin = false; snd_stop_tag(TAG_CLIP);
}
static void do_buy(void)
{
    bool near = hypotf(P.x - SHOP_X, P.z - SHOP_Z) < 2.4f;
    bool full = g_w[0].res >= WRES[0] && g_w[1].res >= WRES[1];
    if (near && P.pts >= 500 && !full) {
        P.pts -= 500; g_w[0].res = WRES[0]; g_w[1].res = WRES[1];
        set_msg("MUNI\307\303O COMPRADA", 1.5f); SFX(SND_BUY, 1.0f);
        rumble(0, 60, 0.06f);
    }
}

static void shoot_ak(void)
{
    SFX(SND_SHOT, 1.0f);
    g_w[0].mag--; rec = 1.0f; kick += g_ads ? 0.010f : 0.028f; g_flash = 0.05f;
    g_shake = maxf_(g_shake, 0.12f);
    float sp = (g_ads ? 0.004f : 0.02f) + (mvS > 0.5f ? 0.015f : 0.0f);
    V3 d = vnorm(v3(g_fwd.x + (frand() - 0.5f) * sp * 2, g_fwd.y + (frand() - 0.5f) * sp * 2, g_fwd.z + (frand() - 0.5f) * sp * 2));
    Hit h;
    if (cast_ray(g_cam, d, &h)) {
        if (h.zi >= 0) zombie_hit(&g_z[h.zi], h.part, h.pt, 1.0f, false);
        else fx_burst(h.pt, 6, hex3(0x8a8068), 2.0f, 0.03f);
    }
    rumble(1, 70, 0.06f);                              /* AK: tranco curto e leve */
}

static void shoot_sg(void)
{
    SFX(SND_SG_SHOT, 1.0f); g_pk = 0;
    g_w[1].mag--; pT = 0; if (g_w[1].mag <= 0) pLk = true;
    sgR = 1.0f; kick += g_ads ? 0.03f : 0.075f; g_flash = 0.09f; g_shake = maxf_(g_shake, 0.4f);
    float sp = (g_ads ? 0.026f : 0.052f) + (mvS > 0.5f ? 0.012f : 0.0f);
    V3 rt = vnorm(vcross(g_fwd, v3(0, 1, 0))), up = vcross(rt, g_fwd);
    bool hz[MAX_Z]; memset(hz, 0, sizeof hz);
    for (int i = 0; i < 9; i++) {
        float a = frand() * TAU_F, r = (i ? sqrtf(frand()) : 0.15f) * sp;
        V3 d = vnorm(vadd(g_fwd, vadd(vmul(rt, cosf(a) * r), vmul(up, sinf(a) * r))));
        Hit h;
        if (!cast_ray(g_cam, d, &h)) continue;
        if (h.zi >= 0) { zombie_hit(&g_z[h.zi], h.part, h.pt, 0.667f * clampf(1.25f - h.t / 16.0f, 0.25f, 1.0f), true); hz[h.zi] = true; }
        else fx_burst(h.pt, 3, hex3(0x8a8068), 2.0f, 0.03f);
    }
    for (int i = 0; i < MAX_Z; i++) if (hz[i] && !g_z[i].dead) P.pts += 10;
    rumble(1, 235, 0.22f);                             /* escopeta: coice forte e longo */
}

static void shotgun_update(float dt)
{
    pT += dt; sgR *= maxf_(0.0f, 1.0f - dt * 5.5f);
    if (g_pk == 0 && pT >= 0.12f) { g_pk = 1; SFX(SND_SG_PB, 0.9f); SFX(SND_SG_SHELL, 0.8f); }
    if (g_pk == 1 && pT >= 0.32f) { g_pk = 2; if (!pLk) SFX(SND_SG_PF, 0.95f); }
    if (sS == 1) { sT += dt; if (sT >= 0.45f) { sT = 0; sU = 0; sLd = false; sS = 2; } }
    else if (sS == 2) {
        sU += dt / 0.42f;
        if (sU >= 0.5f && !sLd) {
            sLd = true; g_w[1].mag++; g_w[1].res--;
            snd_play(SND_SG_INS, 0.95f, 0, TAG_CLIP);
            rumble(1, 95, 0.07f);                      /* cartucho entrando no tubo */
            if (pLk) { pLk = false; pT = 0.3f; SFX(SND_SG_PF, 0.95f); }
            if (g_w[1].mag >= 6 || g_w[1].res <= 0) sFin = true;
        }
        if (sU >= 1.0f) { sU = 0; sLd = false; if (sFin) { sFin = false; sS = 3; sT = 0; } }
    } else if (sS == 3) { sT += dt; if (sT >= 0.4f) { sS = 0; rl = -1; } }
    float dT = (sS == 0 || sS == 3) ? 0.0f : 1.0f;
    sgdn += (dT - sgdn) * minf_(1.0f, dt * (dT > 0 ? 8.0f : 9.0f));
    if (pLk) gp_po = smooth01((pT - 0.12f) / 0.15f);
    else if (pT < 0.6f) gp_po = smooth01((pT - 0.12f) / 0.15f) * (1.0f - smooth01((pT - 0.32f) / 0.2f));
    else gp_po = 0.0f;
}

/* pose da arma: balanco, respiracao, coice, mira, recarga, troca */
static void gun_pose(float dt)
{
    (void)dt;
    float mvN = minf_(mvS / 4.0f, 1.0f), brth = sinf(g_tt * 1.4f);
    float bob = P.bob, a = adsT;
    if (W == 0) {
        float dd = 0, ku = rec;
        gp_magoff = 0; gp_magvis = true; gp_hdl = 0; gp_lhk = 0;
        if (rl >= 0) {
            dd = smooth01(rl / 0.15f) * (1.0f - smooth01((rl - 0.85f) / 0.15f));
            if (rl < 0.15f) gp_magoff = 0;
            else if (rl < 0.30f) gp_magoff = -0.25f * smooth01((rl - 0.15f) / 0.15f);
            else if (rl < 0.50f) { gp_magoff = -0.25f; gp_magvis = false; }
            else if (rl < 0.70f) gp_magoff = -0.25f * (1.0f - smooth01((rl - 0.5f) / 0.2f));
            gp_lhk = smooth01(rl / 0.12f) * (1.0f - smooth01((rl - 0.75f) / 0.15f));
            if (!tac && rl > 0.8f && rl < 0.95f) gp_hdl = 0.05f * sinf((rl - 0.8f) / 0.15f * PI_F);
        }
        gp_x = lerpf(0.15f, 0.0f, a) + cosf(bob * 0.5f) * 0.01f * mvN * (1 - a) - 0.05f * dd;
        gp_y = lerpf(-0.215f, -0.058f, a) - fabsf(sinf(bob)) * 0.012f * mvN * (1 - a) + ku * 0.012f + brth * 0.003f + 0.06f * dd;
        gp_z = lerpf(-0.46f, -0.36f, a) + ku * 0.055f + 0.03f * dd;
        gp_rx = ku * 0.16f + 0.3f * dd + brth * 0.004f; gp_ry = -0.12f * dd; gp_rz = 0.25f * dd;
    } else {
        float dn = sgdn;
        gp_x = lerpf(0.14f, 0.0f, a) + cosf(bob * 0.5f) * 0.01f * mvN * (1 - a) - 0.06f * dn;
        gp_y = lerpf(-0.20f, -0.050f, a) - fabsf(sinf(bob)) * 0.012f * mvN * (1 - a) + brth * 0.003f + sgR * 0.02f + 0.05f * dn;
        gp_z = lerpf(-0.40f, -0.33f, a) + sgR * 0.085f - 0.08f * dn;
        gp_rx = brth * 0.004f + sgR * 0.22f + 0.45f * dn; gp_ry = 0.03f * (1 - a) + 0.2f * dn; gp_rz = -0.9f * dn;
    }
    gp_y -= sw * 0.38f; gp_rx -= sw * 0.7f;
}

/* ------------------------------------------------------------------------ */
/*  10. ATUALIZACAO DO JOGO                                                 */
/* ------------------------------------------------------------------------ */
enum { ST_TITLE, ST_PLAY, ST_PAUSE, ST_DEAD };
static int g_state = ST_TITLE;
static float g_cyaw, g_cpitch, g_croll, g_zoom = 1.0f;

static void game_reset(void)
{
    memset(g_z, 0, sizeof g_z); memset(g_fx, 0, sizeof g_fx);
    P.x = 0; P.z = 6; P.yaw = 0; P.pitch = 0; P.hp = 100; P.hurtT = 0; P.pts = 500; P.bob = 0;
    g_wave = 0; g_toSpawn = 0; g_brk = 3.0f; g_kills = 0; g_spawnT = 0; g_shake = 0; g_hurtV = 0; g_hitmark = 0; g_msgT = 0;
    g_torch = true; mvS = 0; g_dead_flag = false;
    weapons_reset();
    rumble_stop();
}

static void camera_update(void)
{
    float mvN = minf_(mvS / 4.0f, 1.0f);
    g_cam = v3(P.x + (frand() - 0.5f) * g_shake * 0.02f,
               1.5f + fabsf(sinf(P.bob)) * 0.04f * mvN + (frand() - 0.5f) * g_shake * 0.02f, P.z);
    g_cyaw = P.yaw; g_cpitch = P.pitch + kick;
    g_croll = sinf(P.bob) * 0.006f * mvN + (frand() - 0.5f) * g_shake * 0.01f;
    float cp = cosf(g_cpitch);
    g_fwd = v3(-sinf(g_cyaw) * cp, sinf(g_cpitch), -cosf(g_cyaw) * cp);
    g_zoom = tanf(0.5f * T3D_BASE_FOV_DEG * PI_F / 180.0f) / tanf(0.5f * g_fov * PI_F / 180.0f);
}

static void update_play(float dt, const Input *in)
{
    g_tt += dt;
    {   /* gemidos dos zumbis (mesma logica do HTML: a cada 3-8 s, volume por distancia) */
        static float gt = 3.0f; gt -= dt;
        if (gt <= 0) {
            gt = 3.0f + frand() * 5.0f;
            float best = 1e9f;
            for (int i = 0; i < MAX_Z; i++) if (g_z[i].used && !g_z[i].dead) {
                float dd = hypotf(g_z[i].pos.x - P.x, g_z[i].pos.z - P.z); if (dd < best) best = dd;
            }
            if (best < 1e8f) SFX(SND_GROAN0 + (int)(frand() * 3.99f), minf_(0.3f, 0.6f / (1.0f + best * 0.4f)) / 0.3f);
        }
    }
    float sens = g_ads ? 0.55f : 1.0f;
    P.yaw -= in->rx * 2.6f * sens * dt;
    P.pitch = clampf(P.pitch + (LOOK_INVERT_Y ? -1.0f : 1.0f) * in->ry * 1.8f * sens * dt, -1.45f, 1.45f);
    g_ads = in->ads && rl < 0 && sS == 0 && swT < 0;

    float fw = in->ly, sd = in->lx, l = hypotf(fw, sd);
    if (l > 1.0f) { fw /= l; sd /= l; }
    bool run = in->sprint || hypotf(in->lx, in->ly) > 0.95f;
    float spd = (run ? 5.2f : 3.5f) * (g_ads ? 0.55f : 1.0f) * (rl >= 0 || sS ? 0.88f : 1.0f);
    float s = sinf(P.yaw), c = cosf(P.yaw);
    P.x += (-s * fw + c * sd) * spd * dt; P.z += (-c * fw - s * sd) * spd * dt;
    push_out(&P.x, &P.z, 0.4f);
    P.x = clampf(P.x, -29.4f, 29.4f); P.z = clampf(P.z, -29.4f, 29.4f);
    mvS = minf_(1.0f, hypotf(fw, sd)) * spd;
    P.bob += dt * mvS * 2.4f;
    g_shake = maxf_(0.0f, g_shake - dt * 2.5f); kick *= maxf_(0.0f, 1.0f - dt * 9.0f);
    camera_update();

    if (in->torch) g_torch = !g_torch;                 /* L1: lanterna */
    if (in->reload) do_reload();
    if (in->swap) do_swap();
    if (in->buy) do_buy();

    float tf = g_ads ? FOV_ADS : FOV_HIP;
    g_fov += (tf - g_fov) * minf_(1.0f, dt * 10.0f);

    fcd -= dt;
    bool sgInterrupt = W == 1 && (sS == 2 || sS == 3) && g_w[1].mag > 0 && !pLk;
    if (in->fire && sw < 0.05f && swT < 0 && (rl < 0 || sgInterrupt) && fcd <= 0) {
        if (g_w[W].mag > 0) {
            snd_stop_tag(TAG_CLIP);
            if (W == 1) { sS = 0; sFin = false; rl = -1; shoot_sg(); fcd = 0.74f; }
            else { shoot_ak(); fcd = 0.095f; }
        } else { fcd = 0.3f; SFX(SND_CLICK, 1.0f); do_reload(); }
    }
    if (rl >= 0 && W == 0) {
        float old = rl; rl += dt / rlD;
        if (old < 0.7f && rl >= 0.7f) rumble(0, 55, 0.05f);          /* pente encaixando */
        if (rl >= 1.0f) { int n = (int)minf_((float)(30 - g_w[0].mag), (float)g_w[0].res); g_w[0].mag += n; g_w[0].res -= n; rl = -1; }
    }
    adsT += ((g_ads ? 1.0f : 0.0f) - adsT) * minf_(1.0f, dt * 10.0f);
    rec = maxf_(0.0f, rec - dt * 9.0f);
    g_flash -= dt;
    shotgun_update(dt);
    if (swT >= 0) {
        sw = minf_(1.0f, sw + dt * 5.5f);
        if (sw >= 1.0f) { W = swT; swT = -1; rl = -1; sS = 0; pT = 9.0f; }
    } else sw = maxf_(0.0f, sw - dt * 5.5f);
    gun_pose(dt);
    world_lights_update();
    fx_update(dt);

    P.hurtT -= dt; g_hurtV = maxf_(0.0f, g_hurtV - dt * 1.2f);
    if (P.hurtT <= 0 && P.hp < 100) P.hp = minf_(100.0f, P.hp + 25.0f * dt);
    if (P.hp <= 0) {
        if (g_wave > g_best) g_best = g_wave;
        g_state = ST_DEAD; g_dead_flag = true; rumble(1, 255, 0.5f);
        return;
    }
    /* ondas */
    int alive = 0;
    for (int i = 0; i < MAX_Z; i++) if (g_z[i].used && !g_z[i].dead) alive++;
    if (g_toSpawn > 0) {
        g_spawnT -= dt;
        int cap = 7 + g_wave > 14 ? 14 : 7 + g_wave;
        if (g_spawnT <= 0 && alive < cap) { zombie_spawn(); g_toSpawn--; g_spawnT = maxf_(0.5f, 2.2f - g_wave * 0.12f); }
    } else if (alive == 0 && g_brk <= 0) { g_brk = 6.0f; set_msg("ONDA SUPERADA", 3.0f); }
    if (g_brk > 0) {
        g_brk -= dt;
        if (g_brk <= 0 && g_toSpawn == 0 && alive == 0) {
            g_wave++; g_toSpawn = 5 + g_wave * 3 > 40 ? 40 : 5 + g_wave * 3;
            char b[24]; snprintf(b, sizeof b, "ONDA %d", g_wave); set_msg(b, 3.0f);
        }
    }
    for (int i = 0; i < MAX_Z; i++) if (g_z[i].used) zombie_update(&g_z[i], dt);
    zombies_collect();
    if (g_msgT > 0) g_msgT -= dt;
    if (g_hitmark > 0) g_hitmark -= dt;
}

/* ------------------------------------------------------------------------ */
/*  11. ARMA EM PRIMEIRA PESSOA (caixas/cilindros no espaco da camera)      */
/* ------------------------------------------------------------------------ */
static void muzzle_flash(const Xf *g, V3 at, float size)
{
    if (g_flash <= 0.0f) return;
    Xf f = *g;
    xf_translate(&f, at);
    xf_rotz(&f, frand() * TAU_F);
    V3 y = hex3(0xffd070), w = hex3(0xfff4cc);
    gl_box(&f, v3(0, 0, 0), v3(size, size * 0.22f, 0.004f), y, 1);
    gl_box(&f, v3(0, 0, 0.002f), v3(size * 0.22f, size, 0.004f), y, 1);
    gl_box(&f, v3(0, 0, 0.004f), v3(size * 0.35f, size * 0.35f, 0.004f), w, 1);
}

static void draw_ak(const Xf *g)
{
    const V3 M1 = hex3(0x555c66), M2 = hex3(0x79818c), MD = hex3(0x2c3036), WD = hex3(0x7a4a26), GL = hex3(0x16171a), SL = hex3(0x2b2d31), BK = hex3(0x050505);
    gl_box(g, v3(0, 0, -0.01f), v3(0.018f, 0.026f, 0.16f), M1, 0);                 /* receptor */
    gl_box(g, v3(0, 0.03f, -0.02f), v3(0.016f, 0.006f, 0.15f), M2, 0);             /* tampa */
    gl_box(g, v3(0, -0.002f, 0.15f), v3(0.017f, 0.022f, 0.03f), M1, 0);
    gl_cylz(g, v3(0, 0.016f, -0.43f), 0.0085f, 0.42f, MD, 8, 0);                   /* cano */
    gl_cylz(g, v3(0, 0.016f, -0.65f), 0.011f, 0.035f, M1, 8, 0);                   /* freio de boca */
    gl_box(g, v3(0, 0.035f, -0.60f), v3(0.008f, 0.016f, 0.012f), M1, 0);           /* base da massa de mira */
    gl_box(g, v3(0, 0.054f, -0.60f), v3(0.0025f, 0.012f, 0.0025f), M2, 0);
    gl_cylz(g, v3(0, 0.043f, -0.34f), 0.0075f, 0.30f, M2, 8, 0);                   /* tubo de gas */
    gl_box(g, v3(0, 0.008f, -0.28f), v3(0.022f, 0.02f, 0.115f), WD, 0);            /* guarda-mao */
    gl_box(g, v3(0, 0.034f, -0.28f), v3(0.017f, 0.007f, 0.105f), WD, 0);
    gl_box(g, v3(0, 0.036f, -0.115f), v3(0.009f, 0.007f, 0.025f), M1, 0);          /* alca de mira */
    gl_box(g, v3(0, -0.036f, -0.02f), v3(0.004f, 0.003f, 0.05f), MD, 0);           /* guarda-mato */
    gl_limb(g, v3(0, -0.04f, 0.045f), v3(0, -0.13f, 0.085f), 0.034f, 0.036f, WD);  /* empunhadura */
    gl_limb(g, v3(0, 0.004f, 0.18f), v3(0, -0.018f, 0.40f), 0.036f, 0.075f, WD);   /* coronha */
    gl_box(g, v3(0, -0.021f, 0.405f), v3(0.019f, 0.048f, 0.006f), MD, 0);
    gl_box(g, v3(0.0185f, 0.012f, -0.04f), v3(0.001f, 0.01f, 0.04f), BK, 0);       /* janela de ejecao */
    gl_box(g, v3(0.022f, 0.012f, -0.01f + rec * 0.03f + gp_hdl), v3(0.006f, 0.006f, 0.014f), M2, 0);
    if (gp_magvis) {                                                              /* carregador curvo */
        float o = gp_magoff;
        gl_limb(g, v3(0, -0.04f + o, -0.07f), v3(0, -0.12f + o, -0.085f), 0.03f, 0.058f, MD);
        gl_limb(g, v3(0, -0.12f + o, -0.085f), v3(0, -0.205f + o, -0.135f), 0.03f, 0.058f, M1);
    }
    /* maos */
    gl_box(g, v3(0, -0.095f, 0.06f), v3(0.034f, 0.04f, 0.035f), GL, 0);
    gl_limb(g, v3(0.01f, -0.10f, 0.085f), v3(0.20f, -0.32f, 0.55f), 0.075f, 0.075f, SL);
    V3 lh = vlerp(v3(0, -0.026f, -0.28f), v3(0, -0.12f + gp_magoff * 0.8f, -0.11f), gp_lhk);
    gl_box(g, lh, v3(0.034f, 0.03f, 0.05f), GL, 0);
    gl_limb(g, vadd(lh, v3(0, 0, 0.04f)), v3(-0.22f, -0.30f, 0.35f), 0.075f, 0.075f, SL);
    muzzle_flash(g, v3(0, 0.016f, -0.70f), 0.07f);
}

static void draw_sg(const Xf *g)
{
    const V3 B = hex3(0x131416), B2 = hex3(0x232529), PS = hex3(0x111214), L = hex3(0x8d9197), PF = hex3(0x0c0c0e), BK = hex3(0x040405);
    const V3 GL = hex3(0x16171a), SL = hex3(0x2b2d31), SHL = hex3(0xb3201b), BRS = hex3(0xc9a24a);
    float pz = -0.22f + 0.05f * gp_po;
    gl_cylz(g, v3(0, 0.012f, -0.36f), 0.0128f, 0.66f, B, 10, 0);                   /* cano */
    gl_cylz(g, v3(0, -0.028f, -0.30f), 0.0108f, 0.46f, B2, 8, 0);                  /* tubo do carregador */
    gl_cylz(g, v3(0, 0.012f, -0.685f), 0.0140f, 0.03f, B2, 10, 0);
    gl_box(g, v3(0, 0.027f, -0.66f), v3(0.002f, 0.005f, 0.002f), hex3(0xf0f0f0), 1);
    gl_box(g, v3(0, -0.012f, 0.03f), v3(0.027f, 0.034f, 0.11f), B, 0);             /* receptor */
    gl_box(g, v3(0, 0.026f, 0.03f), v3(0.011f, 0.003f, 0.105f), L, 0);             /* trilho */
    gl_box(g, v3(0.0275f, -0.006f, 0.03f), v3(0.001f, 0.012f, 0.04f), BK, 0);
    gl_box(g, v3(0, -0.04f, pz), v3(0.0275f, 0.026f, 0.105f), PF, 0);              /* bomba */
    gl_box(g, v3(0, -0.04f, pz), v3(0.0285f, 0.006f, 0.09f), B2, 0);
    gl_box(g, v3(0, -0.075f, 0.01f), v3(0.004f, 0.003f, 0.05f), B, 0);             /* guarda-mato */
    gl_limb(g, v3(0, 0.015f, 0.14f), v3(0, -0.04f, 0.41f), 0.04f, 0.095f, PS);     /* coronha */
    gl_box(g, v3(0, -0.045f, 0.415f), v3(0.02f, 0.052f, 0.007f), BK, 0);
    gl_limb(g, v3(0, -0.04f, 0.07f), v3(0, -0.14f, 0.12f), 0.034f, 0.04f, PS);     /* empunhadura */
    /* maos */
    gl_box(g, v3(0, -0.12f, 0.10f), v3(0.034f, 0.04f, 0.035f), GL, 0);
    gl_limb(g, v3(0.01f, -0.12f, 0.12f), v3(0.20f, -0.32f, 0.55f), 0.075f, 0.075f, SL);
    const V3 HFg = v3(0, -0.04f, pz), HP = v3(-0.06f, -0.26f, 0.0f), HT = v3(0, -0.09f, 0.03f);
    V3 lh = HFg;
    if (sS == 1) lh = vlerp(HFg, HP, smooth01(sT / 0.45f));
    else if (sS == 2) lh = sU < 0.5f ? vlerp(HP, HT, smooth01(sU / 0.5f)) : vlerp(HT, HP, smooth01((sU - 0.5f) / 0.5f));
    else if (sS == 3) lh = vlerp(HP, HFg, smooth01(sT / 0.4f));
    gl_box(g, lh, v3(0.036f, 0.03f, 0.06f), GL, 0);
    gl_limb(g, vadd(lh, v3(0, 0, 0.05f)), v3(-0.22f, -0.28f, 0.35f), 0.075f, 0.075f, SL);
    if (sS == 2 && sU < 0.5f) {                                                   /* cartucho na mao */
        gl_box(g, vadd(lh, v3(0.0f, 0.03f, 0)), v3(0.01f, 0.01f, 0.025f), SHL, 0);
        gl_box(g, vadd(lh, v3(0.0f, 0.03f, 0.03f)), v3(0.0105f, 0.0105f, 0.01f), BRS, 0);
    }
    muzzle_flash(g, v3(0, 0.012f, -0.72f), 0.11f);
}

static void draw_gun(void)
{
    Xf g = xf_viewspace(g_zoom);
    xf_translate(&g, v3(gp_x, gp_y, gp_z));
    xf_roty(&g, gp_ry); xf_rotx(&g, gp_rx); xf_rotz(&g, gp_rz);
    if (W == 0) draw_ak(&g); else draw_sg(&g);
}

/* ------------------------------------------------------------------------ */
/*  12. HUD 2D (retangulos + libfont)                                       */
/* ------------------------------------------------------------------------ */
/* Fonte bitmap 8x8 (1bpp, bit7 = pixel esquerdo), chars 32..255, so maiusculas + acentos Latin-1 */
static const unsigned char FONT8[224*8] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x10,0x10,0x10,0x10,0x00,0x10,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x64,0x68,0x08,0x10,0x2C,0x4C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x10,0x10,0x00,0x00,0x00,0x00,
    0x00,0x00,0x10,0x20,0x20,0x20,0x20,0x10,
    0x00,0x00,0x10,0x08,0x08,0x08,0x08,0x10,
    0x00,0x00,0x10,0x54,0x38,0x54,0x10,0x00,
    0x00,0x00,0x00,0x10,0x7C,0x10,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x10,0x20,
    0x00,0x00,0x00,0x00,0x38,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x10,
    0x00,0x00,0x04,0x04,0x08,0x10,0x20,0x40,
    0x00,0x00,0x38,0x4C,0x54,0x64,0x44,0x38,
    0x00,0x00,0x10,0x30,0x10,0x10,0x10,0x38,
    0x00,0x00,0x38,0x44,0x08,0x10,0x20,0x7C,
    0x00,0x00,0x78,0x04,0x38,0x04,0x04,0x78,
    0x00,0x00,0x08,0x18,0x28,0x7C,0x08,0x08,
    0x00,0x00,0x7C,0x40,0x78,0x04,0x44,0x38,
    0x00,0x00,0x38,0x40,0x78,0x44,0x44,0x38,
    0x00,0x00,0x7C,0x04,0x08,0x10,0x20,0x20,
    0x00,0x00,0x38,0x44,0x38,0x44,0x44,0x38,
    0x00,0x00,0x38,0x44,0x3C,0x04,0x04,0x38,
    0x00,0x00,0x00,0x10,0x00,0x00,0x10,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x08,0x10,0x20,0x10,0x08,0x00,
    0x00,0x00,0x00,0x7C,0x00,0x7C,0x00,0x00,
    0x00,0x00,0x20,0x10,0x08,0x10,0x20,0x00,
    0x00,0x00,0x38,0x44,0x08,0x10,0x00,0x10,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x78,0x44,0x78,0x44,0x44,0x78,
    0x00,0x00,0x3C,0x40,0x40,0x40,0x40,0x3C,
    0x00,0x00,0x78,0x44,0x44,0x44,0x44,0x78,
    0x00,0x00,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x00,0x00,0x7C,0x40,0x78,0x40,0x40,0x40,
    0x00,0x00,0x3C,0x40,0x5C,0x44,0x44,0x38,
    0x00,0x00,0x44,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x7C,0x10,0x10,0x10,0x10,0x7C,
    0x00,0x00,0x1C,0x08,0x08,0x08,0x48,0x30,
    0x00,0x00,0x44,0x48,0x70,0x48,0x44,0x44,
    0x00,0x00,0x40,0x40,0x40,0x40,0x40,0x7C,
    0x00,0x00,0x44,0x6C,0x54,0x44,0x44,0x44,
    0x00,0x00,0x44,0x64,0x54,0x4C,0x44,0x44,
    0x00,0x00,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x78,0x44,0x78,0x40,0x40,0x40,
    0x00,0x00,0x38,0x44,0x44,0x54,0x48,0x34,
    0x00,0x00,0x78,0x44,0x78,0x50,0x48,0x44,
    0x00,0x00,0x3C,0x40,0x38,0x04,0x04,0x78,
    0x00,0x00,0x7C,0x10,0x10,0x10,0x10,0x10,
    0x00,0x00,0x44,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x44,0x44,0x44,0x44,0x28,0x10,
    0x00,0x00,0x44,0x44,0x44,0x54,0x6C,0x44,
    0x00,0x00,0x44,0x28,0x10,0x10,0x28,0x44,
    0x00,0x00,0x44,0x28,0x10,0x10,0x10,0x10,
    0x00,0x00,0x7C,0x08,0x10,0x20,0x40,0x7C,
    0x00,0x00,0x38,0x20,0x20,0x20,0x20,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x38,0x08,0x08,0x08,0x08,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x78,0x44,0x78,0x44,0x44,0x78,
    0x00,0x00,0x3C,0x40,0x40,0x40,0x40,0x3C,
    0x00,0x00,0x78,0x44,0x44,0x44,0x44,0x78,
    0x00,0x00,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x00,0x00,0x7C,0x40,0x78,0x40,0x40,0x40,
    0x00,0x00,0x3C,0x40,0x5C,0x44,0x44,0x38,
    0x00,0x00,0x44,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x7C,0x10,0x10,0x10,0x10,0x7C,
    0x00,0x00,0x1C,0x08,0x08,0x08,0x48,0x30,
    0x00,0x00,0x44,0x48,0x70,0x48,0x44,0x44,
    0x00,0x00,0x40,0x40,0x40,0x40,0x40,0x7C,
    0x00,0x00,0x44,0x6C,0x54,0x44,0x44,0x44,
    0x00,0x00,0x44,0x64,0x54,0x4C,0x44,0x44,
    0x00,0x00,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x78,0x44,0x78,0x40,0x40,0x40,
    0x00,0x00,0x38,0x44,0x44,0x54,0x48,0x34,
    0x00,0x00,0x78,0x44,0x78,0x50,0x48,0x44,
    0x00,0x00,0x3C,0x40,0x38,0x04,0x04,0x78,
    0x00,0x00,0x7C,0x10,0x10,0x10,0x10,0x10,
    0x00,0x00,0x44,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x44,0x44,0x44,0x44,0x28,0x10,
    0x00,0x00,0x44,0x44,0x44,0x54,0x6C,0x44,
    0x00,0x00,0x44,0x28,0x10,0x10,0x28,0x44,
    0x00,0x00,0x44,0x28,0x10,0x10,0x10,0x10,
    0x00,0x00,0x7C,0x08,0x10,0x20,0x40,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x20,0x10,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x08,0x10,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x10,0x28,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x34,0x58,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x3C,0x40,0x40,0x40,0x40,0x3C,0x10,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x10,0x28,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x7C,0x10,0x10,0x10,0x10,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x34,0x58,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x44,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x20,0x10,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x08,0x10,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x10,0x28,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x34,0x58,0x38,0x44,0x7C,0x44,0x44,0x44,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x3C,0x40,0x40,0x40,0x40,0x3C,0x10,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x10,0x28,0x7C,0x40,0x78,0x40,0x40,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x7C,0x10,0x10,0x10,0x10,0x7C,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x34,0x58,0x38,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x08,0x10,0x44,0x44,0x44,0x44,0x44,0x38,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
};


static void rect_g(float x, float y, float w, float h, unsigned ctl, unsigned ctr, unsigned cbr, unsigned cbl)
{
    tiny3d_SetPolygon(TINY3D_QUADS);
    vtx(x, y, 0, ctl); vtx(x + w, y, 0, ctr); vtx(x + w, y + h, 0, cbr); vtx(x, y + h, 0, cbl);
    tiny3d_End();
}
static void rect2d(float x, float y, float w, float h, unsigned c) { rect_g(x, y, w, h, c, c, c, c); }

typedef struct { float x, y, sx, sy; unsigned col; char s[72]; } TextItem;
static TextItem g_txt[40]; static int g_ntxt;
static void text(float x, float y, float sx, float sy, unsigned col, const char *s)
{
    if (g_ntxt >= 40) return;
    TextItem *t = &g_txt[g_ntxt++];
    t->x = x; t->y = y; t->sx = sx; t->sy = sy; t->col = col;
    snprintf(t->s, sizeof t->s, "%s", s);
}
static float text_w(const char *s, float sx) { return (float)strlen(s) * sx; }
static void text_c(float cx, float y, float sx, float sy, unsigned col, const char *s) { text(cx - text_w(s, sx) * 0.5f, y, sx, sy, col, s); }
static void text_r(float rx, float y, float sx, float sy, unsigned col, const char *s) { text(rx - text_w(s, sx), y, sx, sy, col, s); }
static void text_flush(void)
{
    for (int i = 0; i < g_ntxt; i++) {
        TextItem *t = &g_txt[i];
        SetFontSize((int)t->sx, (int)t->sy);
        SetFontColor(0x000000b0, 0x00000000);
        DrawString(t->x + 2, t->y + 2, t->s);
        SetFontColor(t->col, 0x00000000);
        DrawString(t->x, t->y, t->s);
    }
    g_ntxt = 0;
}

static void font_init(void)
{
    void *tex = tiny3d_AllocTexture(1 * 1024 * 1024);
    ResetFont();
    (void)AddFontFromBitmapArray((unsigned char *)FONT8, (unsigned char *)tex, 32, 255, 8, 8, 1, BIT7_FIRST_PIXEL);
}

#define COL_TXT   0xe9e3d0ffu
#define COL_RED   0xb3201bffu

static void edge_vignette(unsigned rgb, float a, float size)
{
    unsigned c1 = rgb | (unsigned)(clampf(a, 0, 1) * 255.0f), c0 = rgb;
    rect_g(0, 0, size, SCR_H, c1, c0, c0, c1);
    rect_g(SCR_W - size, 0, size, SCR_H, c0, c1, c1, c0);
    rect_g(0, 0, SCR_W, size * 0.7f, c1, c1, c0, c0);
    rect_g(0, SCR_H - size * 0.7f, SCR_W, size * 0.7f, c0, c0, c1, c1);
}

static void hud_begin(void)
{
    MATRIX id = MatrixIdentity();
    tiny3d_Project2D();
    tiny3d_SetMatrixModelView(&id);
}

static void hud_play(void)
{
    hud_begin();
    float hurt = clampf((1.0f - P.hp / 100.0f) * 0.9f + g_hurtV * 0.5f, 0.0f, 1.0f);
    edge_vignette(0x00000000u, 0.50f, 170);
    if (hurt > 0.01f) edge_vignette(0x96000000u, hurt * 0.95f, 230);
    /* mira */
    {
        float cx = SCR_W * 0.5f, cy = SCR_H * 0.5f, a = g_ads ? 0.35f : 0.9f;
        float gap = W ? (g_ads ? 8.0f : 16.0f) : (g_ads ? 3.0f : 6.0f) + (mvS > 0.5f ? 4.0f : 0.0f);
        unsigned c = 0xffffff00u | (unsigned)(a * 255.0f);
        rect2d(cx - gap - 9, cy - 1, 9, 2, c); rect2d(cx + gap, cy - 1, 9, 2, c);
        rect2d(cx - 1, cy - gap - 9, 2, 9, c); rect2d(cx - 1, cy + gap, 2, 9, c);
        rect2d(cx - 1, cy - 1, 2, 2, c);
        if (g_hitmark > 0) {
            unsigned hc = 0xffffffd0u;
            for (int i = 0; i < 5; i++) {
                float o = 5 + i * 2.2f;
                rect2d(cx - o - 1, cy - o - 1, 2.4f, 2.4f, hc); rect2d(cx + o - 1, cy - o - 1, 2.4f, 2.4f, hc);
                rect2d(cx - o - 1, cy + o - 1, 2.4f, 2.4f, hc); rect2d(cx + o - 1, cy + o - 1, 2.4f, 2.4f, hc);
            }
        }
    }
    /* barra de vida */
    rect2d(23, 479, 222, 14, 0x000000a0u);
    rect2d(24, 480, 220.0f * clampf(P.hp / 100.0f, 0, 1), 12, 0xb3201bffu);
    /* textos */
    char b[64];
    snprintf(b, sizeof b, "ONDA %d", g_wave > 1 ? g_wave : 1);
    text(22, 14, 30, 36, COL_RED, b);
    snprintf(b, sizeof b, "%d", P.pts);
    text(24, 58, 20, 24, COL_TXT, b);
    snprintf(b, sizeof b, "%d / %d", g_w[W].mag, g_w[W].res);
    text_r(826, 14, 26, 32, g_w[W].mag == 0 ? COL_RED : COL_TXT, b);
    text_r(826, 52, 16, 20, 0xc9c2a8ffu, WNAME[W]);
    if (!g_torch) text_r(826, 78, 12, 16, 0x9a9684ffu, "LANTERNA OFF");
    if (g_msgT > 0) {
        unsigned a = (unsigned)(clampf(g_msgT / 0.4f, 0, 1) * 255.0f);
        text_c(SCR_W * 0.5f, 112, 34, 42, 0xc4261f00u | a, g_msg);
    }
    if (hypotf(P.x - SHOP_X, P.z - SHOP_Z) < 2.4f) {
        bool full = g_w[0].res >= WRES[0] && g_w[1].res >= WRES[1];
        text_c(SCR_W * 0.5f, 372, 14, 18, COL_TXT, full ? "MUNI\307\303O CHEIA"
               : (P.pts < 500 ? "[O] MUNI\307\303O (500) - PONTOS INSUFICIENTES" : "PRESSIONE [O] - MUNI\307\303O (500)"));
    }
    text_flush();
}

static void dim_screen(float a) { rect2d(0, 0, SCR_W, SCR_H, 0x00000000u | (unsigned)(a * 255.0f)); }

static void hud_title(void)
{
    hud_begin();
    dim_screen(0.62f);
    edge_vignette(0x00000000u, 0.8f, 260);
    text_c(SCR_W * 0.5f, 74, 62, 78, COL_RED, "NOITE MORTA");
    text_c(SCR_W * 0.5f, 170, 12, 16, 0xb4b4b4ffu, "SOBREVIVA \300S ONDAS DE MORTOS-VIVOS NO P\301TIO MURADO.");
    text_c(SCR_W * 0.5f, 194, 12, 16, 0xb4b4b4ffu, "MIRE NA CABE\307A, ARRANQUE MEMBROS E COMPRE MUNI\307\303O NO ABRIGO.");
    static const char *L[] = {
        "ANAL\323GICO ESQ  MOVER (L3 CORRER)     ANAL\323GICO DIR  OLHAR",
        "R2  ATIRAR      L2  MIRAR      L1  LANTERNA",
        "QUADRADO  RECARREGAR      TRI\302NGULO  TROCAR ARMA",
        "C\315RCULO  COMPRAR MUNI\307\303O (NO ABRIGO VERDE)      START  PAUSAR",
    };
    for (int i = 0; i < 4; i++) text_c(SCR_W * 0.5f, 262.0f + i * 26.0f, 12, 16, COL_TXT, L[i]);
    if (((int)(g_tt * 2.0f)) & 1) text_c(SCR_W * 0.5f, 408, 22, 28, COL_TXT, "PRESSIONE START");
    text_flush();
}

static void hud_pause(void)
{
    hud_begin();
    dim_screen(0.6f);
    char b[64];
    text_c(SCR_W * 0.5f, 170, 50, 62, COL_RED, "PAUSADO");
    snprintf(b, sizeof b, "ONDA %d - %d ABATES", g_wave, g_kills);
    text_c(SCR_W * 0.5f, 252, 18, 22, 0xb4b4b4ffu, b);
    text_c(SCR_W * 0.5f, 320, 18, 22, COL_TXT, "START: CONTINUAR");
    text_flush();
}

static void hud_dead(void)
{
    hud_begin();
    dim_screen(0.55f);
    edge_vignette(0x96000000u, 0.9f, 300);
    char b[80];
    text_c(SCR_W * 0.5f, 140, 56, 68, COL_RED, "VOC\312 MORREU");
    snprintf(b, sizeof b, "VOC\312 SOBREVIVEU AT\311 A ONDA %d COM %d ABATES.", g_wave, g_kills);
    text_c(SCR_W * 0.5f, 240, 14, 18, 0xb4b4b4ffu, b);
    snprintf(b, sizeof b, "RECORDE: ONDA %d", g_best);
    text_c(SCR_W * 0.5f, 268, 14, 18, 0xb4b4b4ffu, b);
    if (((int)(g_tt * 2.0f)) & 1) text_c(SCR_W * 0.5f, 340, 22, 28, COL_TXT, "START: JOGAR DE NOVO");
    text_flush();
}

/* ------------------------------------------------------------------------ */
/*  13. QUADRO, TEMPO E MAIN                                                */
/* ------------------------------------------------------------------------ */
static float g_dt = 1.0f / 60.0f;
static void timing_tick(void)               /* estima o fps por time() (so C padrao) */
{
    static time_t last = 0; static int frames = 0;
    time_t now = time(NULL);
    frames++;
    if (last == 0) { last = now; frames = 0; return; }
    if (now != last) {
        float fps = (float)frames / (float)(now - last);
        if (fps > 1.0f) g_dt = lerpf(g_dt, clampf(1.0f / fps, 1.0f / 60.0f, 1.0f / 15.0f), 0.5f);
        frames = 0; last = now;
    }
}

static void title_camera(void)
{
    g_cam = v3(0, 1.8f, 8);
    g_cyaw = g_tt * 0.12f; g_cpitch = -0.04f; g_croll = 0;
    g_fwd = v3(-sinf(g_cyaw) * cosf(g_cpitch), sinf(g_cpitch), -cosf(g_cyaw) * cosf(g_cpitch));
    g_zoom = tanf(0.5f * T3D_BASE_FOV_DEG * PI_F / 180.0f) / tanf(0.5f * FOV_HIP * PI_F / 180.0f);
    g_flash = 0;
}

static void render_frame(void)
{
    tiny3d_Clear(0xff04060c, TINY3D_CLEAR_ALL);
    tiny3d_AlphaTest(1, 0x10, TINY3D_ALPHA_FUNC_GEQUAL);
    tiny3d_BlendFunc(1, TINY3D_BLEND_FUNC_SRC_RGB_SRC_ALPHA | TINY3D_BLEND_FUNC_SRC_ALPHA_SRC_ALPHA,
                     TINY3D_BLEND_FUNC_DST_RGB_ONE_MINUS_SRC_ALPHA | TINY3D_BLEND_FUNC_DST_ALPHA_ZERO,
                     TINY3D_BLEND_RGB_FUNC_ADD | TINY3D_BLEND_ALPHA_FUNC_ADD);
    g_vtx = 0;
    tiny3d_Project3D();
    /* Tiny3D: w = z*k (k = near*far/(far-near)) e o viewport 3D assume 1920x1080,
       entao a matriz precisa ser escalada por k. Montamos FOV horizontal = BASE_FOV. */
    MATRIX proj = MatrixProjPerspective(T3D_BASE_FOV_DEG, 1.0f, 0.00125f, 300.0f);
    {
        const float k = 0.00125f * 300.0f / (300.0f - 0.00125f);
        const float cot_h = 1.0f / tanf(0.5f * T3D_BASE_FOV_DEG * PI_F / 180.0f);
        proj.data[0][0] =  960.0f * k * cot_h;
        proj.data[1][1] = -960.0f * k * cot_h;
    }
    tiny3d_SetProjectionMatrix(&proj);
    MATRIX view = build_view(g_cam, g_cyaw, g_cpitch, g_croll, g_zoom);
    draw_sky(g_cyaw, g_cpitch, g_croll, g_zoom);
    draw_world(view);
    zombies_draw(view);
    fx_draw(view);
    if (g_state != ST_TITLE) draw_gun();
    switch (g_state) {
    case ST_TITLE: hud_title(); break;
    case ST_PLAY:  hud_play();  break;
    case ST_PAUSE: hud_play(); hud_pause(); break;
    default:       hud_play(); hud_dead();  break;
    }
}

int main(int argc, char *argv[])
{
    (void)argc;
    tiny3d_Init(1024 * 1024);
    ioPadInit(7);
    audio_start(argv && argv[0] ? argv[0] : NULL);
    font_init();
    world_init();
    game_reset();
    g_state = ST_TITLE;

    for (;;) {
        Input in;
        timing_tick();
        pad_poll(&in);
        float dt = g_dt;
        switch (g_state) {
        case ST_TITLE:
            g_tt += dt; title_camera(); world_lights_update();
            if (in.start) { game_reset(); g_state = ST_PLAY; }
            break;
        case ST_PLAY:
            update_play(dt, &in);
            if (g_state == ST_PLAY && in.start) { g_state = ST_PAUSE; rumble_stop(); }
            break;
        case ST_PAUSE:
            g_tt += dt;
            if (in.start) g_state = ST_PLAY;
            break;
        default:   /* ST_DEAD: mundo continua vivo ao fundo */
            g_tt += dt; fx_update(dt); g_hurtV = maxf_(g_hurtV, 0.6f);
            for (int i = 0; i < MAX_Z; i++) if (g_z[i].used) zombie_update(&g_z[i], dt);
            if (in.start) { game_reset(); g_state = ST_PLAY; }
            break;
        }
        { static bool dr; if (!dr && g_audio_ok) { dr = true; snd_play(SND_DRONE, 1.0f, 1, 0); } }
        rumble_update(dt);
        render_frame();
        tiny3d_Flip();
#ifdef NM_USE_SYSUTIL
        sysUtilCheckCallback();
#endif
    }
    return 0;
}

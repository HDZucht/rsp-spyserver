// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-SDRplay-API-exception
//
// rsp_spyserver — the SpyServer protocol for an SDRplay RSP (RSP1A, RSP1B).
// Copyright (C) 2026 Hans-Dieter Zucht
//
// This program is free software: you can redistribute it and/or modify it under the terms of
// the GNU General Public License as published by the Free Software Foundation, either version 3
// of the License, or (at your option) any later version. It is distributed WITHOUT ANY WARRANTY;
// see the GNU General Public License for more details (file LICENSE).
//
// Additional permission under GNU GPL version 3 section 7: linking this program with the
// SDRplay API (libsdrplay_api) and distributing the combination is permitted, without the
// SDRplay API itself having to be covered by the GPL (file LICENSE-EXCEPTION).
//
// What it does: reads the RSP at 2 MS/s through the SDRplay API 3.15 and gives one client at
// the same time (a) a panorama as FFT lines across the whole usable bandwidth and (b) an I/Q
// slice it can place anywhere, decimated in powers of two (2 MS/s / 2^5 = 62.5 kS/s). That is
// the KiwiSDR's design with I/Q instead of audio: ~2 Mbit/s over WiFi instead of 64 Mbit/s raw.
//
// Why the SpyServer protocol: SDR Oxide (interface SpyServer VFO), SDR++ and GQRX already speak
// it. Airspy's own server is closed and does not drive an RSP, hence this reimplementation.
// Protocol after crates/sdroxide-spyserver/src/proto.rs (SDR Oxide) and spyserver_protocol.h.
// "SpyServer" is Airspy's protocol; this program is compatible with it and not made by Airspy.
//
// Build: gcc -O3 -Wall -o rsp_spyserver rsp_spyserver.c -lsdrplay_api -lfftw3f -lm -lpthread
//        (add -mcpu=cortex-a72 on a Raspberry Pi 4, -march=native on a PC)
// Run:   ./rsp_spyserver [-p 5555] [-a off|5|50|100] [-r 20..59] [-i lowif|zero] [-v]
//        (default: AGC off, 40 dB, low-IF)
//
// Limits: one client at a time (a second one gets the device info and is closed, see "Onlooker");
// FFT 8 bit only (as every open client); I/Q formats uint8, int16, float. Gain: index 0..9 = LNA
// state (higher = more gain); the IF gain is the RSP's AGC (-a: loop bandwidth 5, 50 or 100 Hz,
// or off; off = fixed IF attenuation -r in dB).
// Why -a: HDZ 2026-12-02, hum on battery too and with every antenna: „ich habe den
//   Pi-Treiber im Verdacht, dass der 50-Hz-AGC Murks macht“. The 50 Hz AGC re-sets the IF
//   attenuation up to 50 times a second in dB steps; that modulates the carrier.
//
// Hans-Dieter Zucht and Argus (33feb1a0) (Claude Opus 5.5), 2026-11-26.

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <fftw3.h>
#include <sdrplay_api.h>

// ---------------------------------------------------------------- Protocol
#define PROTO_ID ((2u << 24) | (0u << 16) | 1700u)
enum { CMD_HELLO = 0, CMD_SET_SETTING = 2, CMD_PING = 3 };
enum { S_STREAMING_MODE = 0, S_STREAMING_ENABLED = 1, S_GAIN = 2,
       S_IQ_FORMAT = 100, S_IQ_FREQUENCY = 101, S_IQ_DECIMATION = 102, S_IQ_DIGITAL_GAIN = 103,
       S_FFT_FORMAT = 200, S_FFT_FREQUENCY = 201, S_FFT_DECIMATION = 202, S_FFT_DB_OFFSET = 203,
       S_FFT_DB_RANGE = 204, S_FFT_DISPLAY_PIXELS = 205 };
enum { MODE_IQ_ONLY = 1, MODE_AF_ONLY = 2, MODE_FFT_ONLY = 4, MODE_FFT_IQ = 5, MODE_FFT_AF = 6 };
enum { FMT_UINT8 = 1, FMT_INT16 = 2, FMT_INT24 = 3, FMT_FLOAT = 4 };
enum { MSG_DEVICE_INFO = 0, MSG_CLIENT_SYNC = 1, MSG_PONG = 2,
       MSG_UINT8_IQ = 100, MSG_INT16_IQ = 101, MSG_FLOAT_IQ = 103, MSG_UINT8_FFT = 301 };
enum { STREAM_STATUS = 0, STREAM_IQ = 1, STREAM_FFT = 4 };
#define DEVICE_TYPE_RTLSDR 3   // reported as an RTL-SDR: the only device type without a gain formula of its own in the clients

// ---------------------------------------------------------------- Device
// Output rate to the clients. Zero-IF: 2 MS/s directly. Low-IF (default): the
// RSP1A samples 8.192 MS/s at a 2.048 MHz IF, the API mixes down digitally and
// decimates by 4 → 2.048 MS/s. Why: in zero-IF the mixer's DC spike sits right
// under the middle of the window (= the VFO, place_iq tunes there) and eats
// signals there — at 868.90 MHz the lower tone of the wM-Bus telegrams. In
// low-IF it sits at the IF, outside the band.
// HDZ 2026-12-03 „der gleichspannungs anteil nervt immer“.
static double FS_HZ = 2000000.0;
static int low_if = 1;
#define BW_HZ        1536000u        // the RSP1A's IF filter at 2 MS/s
#define DECIM_STAGES 8               // 2 MS/s … 7.8 kS/s
#define MAX_GAIN_IDX 9
#define MIN_FREQ     10000u
#define MAX_FREQ     2000000000u

// ---------------------------------------------------------------- Settings
#define FFT_N        16384           // 122 Hz per bin at 2 MS/s
#define FFT_FPS      20
#define RING_N       (1u << 21)      // ~1 s of buffer
#define BLOCK        4096            // processing block, divisible by 2^DECIM_STAGES

static int verbose = 0;
#define LOG(...) do { struct timespec _t; clock_gettime(CLOCK_REALTIME, &_t); struct tm _tm; localtime_r(&_t.tv_sec, &_tm); \
    char _b[16]; strftime(_b, sizeof _b, "%H:%M:%S", &_tm); fprintf(stderr, "%s ", _b); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } while (0)

// ---------------------------------------------------------------- Ring buffer (one producer: the API callback, one consumer: the main loop)
static int16_t ring_i[RING_N], ring_q[RING_N];
static atomic_uint_fast64_t ring_w = 0, ring_r = 0, ring_drops = 0;

static void rx_cb(short *xi, short *xq, sdrplay_api_StreamCbParamsT *p, unsigned int n, unsigned int reset, void *ctx) {
    (void)p; (void)reset; (void)ctx;
    uint64_t w = atomic_load_explicit(&ring_w, memory_order_relaxed);
    uint64_t r = atomic_load_explicit(&ring_r, memory_order_acquire);
    if (w + n - r > RING_N) { atomic_fetch_add(&ring_drops, n); return; }   // consumer stuck: drop the block
    for (unsigned i = 0; i < n; i++) { ring_i[(w + i) & (RING_N - 1)] = xi[i]; ring_q[(w + i) & (RING_N - 1)] = xq[i]; }
    atomic_store_explicit(&ring_w, w + n, memory_order_release);
}
static void ev_cb(sdrplay_api_EventT id, sdrplay_api_TunerSelectT t, sdrplay_api_EventParamsT *p, void *ctx);

// ---------------------------------------------------------------- Half-band decimator (Kaiser, 80 dB)
typedef struct { int L; float *h; float complex *hist; } hb_t;   // hist: the L-1 previous values

static double bessel_i0(double x) { double s = 1, t = 1; for (int k = 1; k < 50; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; } return s; }

// Length from the transition width (normalised to the input rate), of the form 4k+3, so every other tap is zero.
static void hb_init(hb_t *f, double delta) {
    const double A = 80.0, beta = 0.1102 * (A - 8.7);
    int L = (int)ceil((A - 7.95) / (14.36 * delta)) + 1;
    if (L < 7) L = 7;
    while ((L - 3) % 4) L++;
    f->L = L;
    f->h = calloc(L, sizeof(float));
    f->hist = calloc(L, sizeof(float complex));
    int c = (L - 1) / 2; double sum = 0;
    for (int n = 0; n < L; n++) {
        int m = n - c;
        double s = (m == 0) ? 0.5 : sin(M_PI * m / 2.0) / (M_PI * m);
        double r = 2.0 * n / (L - 1) - 1.0;
        double w = bessel_i0(beta * sqrt(1 - r * r)) / bessel_i0(beta);
        f->h[n] = (float)(s * w); sum += s * w;
    }
    for (int n = 0; n < L; n++) f->h[n] /= (float)sum;
}
static void hb_free(hb_t *f) { free(f->h); free(f->hist); f->h = NULL; f->hist = NULL; }

// in: n values (even), out: n/2 values
static void hb_run(hb_t *f, const float complex *in, int n, float complex *out, float complex *scratch) {
    int L = f->L, c = (L - 1) / 2;
    memcpy(scratch, f->hist, (L - 1) * sizeof(float complex));
    memcpy(scratch + L - 1, in, n * sizeof(float complex));
    for (int m = 0; m < n / 2; m++) {
        const float complex *x = scratch + 2 * m + 1;    // window ends on input 2m+1
        float complex acc = f->h[c] * x[c];
        for (int k = 1; k <= c; k += 2) acc += f->h[c + k] * (x[c + k] + x[c - k]);
        out[m] = acc;
    }
    memcpy(f->hist, scratch + n, (L - 1) * sizeof(float complex));
}

// ---------------------------------------------------------------- State
static HANDLE dev_handle;
static sdrplay_api_DeviceT dev;
static sdrplay_api_DeviceParamsT *dparams;
static volatile sig_atomic_t stop_flag = 0;
static char serial_str[64] = "";

typedef struct {
    int fd;
    uint32_t seq;
    // client settings
    uint32_t mode, enabled, gain_idx, iq_fmt, iq_stage, dig_gain_db;
    uint32_t fft_fmt, fft_stage, fft_pixels, fft_range;
    int32_t  fft_offset;
    double   iq_center, fft_center;
    // DDC
    hb_t hb[DECIM_STAGES];
    int nstages;
    double complex rot, rot_step;
    long rot_n;
    float complex *iq_out; int iq_out_n, iq_out_cap;
    // FFT
    float *fft_acc; int fft_frames; int fft_frames_target;
    float complex *fft_in; int fft_fill;
} client_t;

static double device_center = 7100000.0;
static uint32_t device_gain_idx = 6;
// AGC loop bandwidth (0 = off) and the fixed IF attenuation with the AGC off. Default off:
// HDZ 2026-12-02 „mach aus, das kann ich selber regeln“ (the client sets the gain).
static int agc_hz = 0; static int fixed_grdb = 40;
static fftwf_complex *fftbuf; static fftwf_plan fftplan; static float *fftwin; static double fftwin_sum;

static void ev_cb(sdrplay_api_EventT id, sdrplay_api_TunerSelectT t, sdrplay_api_EventParamsT *p, void *ctx) {
    (void)t; (void)ctx;
    if (id == sdrplay_api_PowerOverloadChange) {
        // Required by the API: acknowledge the overload, or the AGC stops regulating.
        sdrplay_api_Update(dev_handle, sdrplay_api_Tuner_A, sdrplay_api_Update_Ctrl_OverloadMsgAck, sdrplay_api_Update_Ext1_None);
        if (verbose) LOG("Overload %s", p->powerOverloadParams.powerOverloadChangeType == sdrplay_api_Overload_Detected ? "detected" : "cleared");
    } else if (id == sdrplay_api_DeviceRemoved) {
        LOG("RSP unplugged — exiting"); stop_flag = 1;
    }
}

// ---------------------------------------------------------------- Device control
static int lna_states(double f) { return f < 60e6 ? 7 : f < 420e6 ? 10 : f < 1000e6 ? 10 : 9; }

static void apply_gain(uint32_t idx) {
    if (idx > MAX_GAIN_IDX) idx = MAX_GAIN_IDX;
    int n = lna_states(device_center);
    int lna = (n - 1) - (int)idx; if (lna < 0) lna = 0;
    dparams->rxChannelA->tunerParams.gain.LNAstate = (unsigned char)lna;
    sdrplay_api_Update(dev_handle, sdrplay_api_Tuner_A, sdrplay_api_Update_Tuner_Gr, sdrplay_api_Update_Ext1_None);
    device_gain_idx = idx;
    if (verbose) LOG("Gain index %u → LNA state %d", idx, lna);
}

static void retune(double f) {
    if (f < MIN_FREQ) f = MIN_FREQ;
    if (f > MAX_FREQ) f = MAX_FREQ;
    if (fabs(f - device_center) < 0.5) return;
    int old_n = lna_states(device_center);
    dparams->rxChannelA->tunerParams.rfFreq.rfHz = f;
    sdrplay_api_ErrT e = sdrplay_api_Update(dev_handle, sdrplay_api_Tuner_A, sdrplay_api_Update_Tuner_Frf, sdrplay_api_Update_Ext1_None);
    if (e != sdrplay_api_Success) { LOG("Tuning to %.0f Hz: %s", f, sdrplay_api_GetErrorString(e)); return; }
    device_center = f;
    if (lna_states(f) != old_n) apply_gain(device_gain_idx);   // the LNA table depends on the band
    if (verbose) LOG("Device on %.6f MHz", f / 1e6);
}

// ---------------------------------------------------------------- Sending
static int send_all(int fd, const void *buf, size_t n) {
    const uint8_t *p = buf;
    while (n) {
        ssize_t k = send(fd, p, n, MSG_NOSIGNAL);
        if (k < 0) { if (errno == EINTR) continue; return -1; }
        p += k; n -= (size_t)k;
    }
    return 0;
}
static int send_msg(client_t *c, uint32_t kind, uint32_t flags, uint32_t stream, const void *body, uint32_t len) {
    uint32_t h[5] = { PROTO_ID, (kind & 0xFFFF) | (flags << 16), stream, c->seq++, len };
    if (send_all(c->fd, h, sizeof h)) return -1;
    return len ? send_all(c->fd, body, len) : 0;
}

static double iq_rate(client_t *c) { return FS_HZ / (double)(1u << c->iq_stage); }
static double iq_slack(client_t *c) { double s = (BW_HZ - iq_rate(c)) / 2; return s > 0 ? s : 0; }
static double fft_span(client_t *c) { return (double)BW_HZ / (double)(1u << c->fft_stage); }

static int send_device_info(client_t *c) {
    uint32_t serial = (uint32_t)strtoul(serial_str + (strlen(serial_str) > 8 ? strlen(serial_str) - 8 : 0), NULL, 16);
    uint32_t b[12] = { DEVICE_TYPE_RTLSDR, serial, (uint32_t)FS_HZ, BW_HZ, DECIM_STAGES, 1, MAX_GAIN_IDX,
                       MIN_FREQ, MAX_FREQ, 14, 0, 0 };
    return send_msg(c, MSG_DEVICE_INFO, 0, STREAM_STATUS, b, sizeof b);
}
static uint32_t hz(double f) { return f <= 0 ? 0 : f >= 4294967295.0 ? 4294967295u : (uint32_t)llround(f); }
static int send_client_sync_ctl(client_t *c, uint32_t can_control) {
    double s = iq_slack(c), fs = ((double)BW_HZ - fft_span(c)) / 2; if (fs < 0) fs = 0;
    uint32_t b[9] = { can_control, device_gain_idx, hz(device_center), hz(c->iq_center), hz(c->fft_center),
                      hz(device_center - s), hz(device_center + s), hz(device_center - fs), hz(device_center + fs) };
    return send_msg(c, MSG_CLIENT_SYNC, 0, STREAM_STATUS, b, sizeof b);
}
static int send_client_sync(client_t *c) { return send_client_sync_ctl(c, 1); }

// ---------------------------------------------------------------- DDC
static void ddc_setup(client_t *c) {
    for (int i = 0; i < c->nstages; i++) hb_free(&c->hb[i]);
    c->nstages = (int)c->iq_stage;
    double fo = FS_HZ / (double)(1u << c->iq_stage), fp = 0.4 * fo;   // 80 % of the output rate usable
    for (int i = 0; i < c->nstages; i++) {
        double fin = FS_HZ / (double)(1u << i);
        hb_init(&c->hb[i], (fin / 2 - 2 * fp) / fin);
    }
    c->iq_out_n = 0;
    if (verbose) { char b[256] = ""; for (int i = 0; i < c->nstages; i++) sprintf(b + strlen(b), "%d ", c->hb[i].L);
        LOG("DDC: stage %u = %.1f kS/s, half-band lengths %s", c->iq_stage, fo / 1e3, b); }
}
static void set_rotator(client_t *c) {
    double off = c->iq_center - device_center;
    c->rot_step = cexp(-I * 2 * M_PI * off / FS_HZ);
}

static int flush_iq(client_t *c) {
    if (!c->iq_out_n) return 0;
    float g = powf(10.f, (float)c->dig_gain_db / 20.f);
    int n = c->iq_out_n; int r = 0;
    if (c->iq_fmt == FMT_UINT8) {
        uint8_t *b = malloc(2 * n);
        for (int i = 0; i < n; i++) {
            float vi = 128.f + crealf(c->iq_out[i]) * g * 128.f, vq = 128.f + cimagf(c->iq_out[i]) * g * 128.f;
            b[2 * i] = (uint8_t)fminf(fmaxf(lrintf(vi), 0), 255); b[2 * i + 1] = (uint8_t)fminf(fmaxf(lrintf(vq), 0), 255);
        }
        r = send_msg(c, MSG_UINT8_IQ, c->dig_gain_db, STREAM_IQ, b, 2 * n); free(b);
    } else if (c->iq_fmt == FMT_FLOAT) {
        float *b = malloc(8 * n);
        for (int i = 0; i < n; i++) { b[2 * i] = crealf(c->iq_out[i]) * g; b[2 * i + 1] = cimagf(c->iq_out[i]) * g; }
        r = send_msg(c, MSG_FLOAT_IQ, c->dig_gain_db, STREAM_IQ, b, 8 * n); free(b);
    } else {
        int16_t *b = malloc(4 * n);
        for (int i = 0; i < n; i++) {
            float vi = crealf(c->iq_out[i]) * g * 32768.f, vq = cimagf(c->iq_out[i]) * g * 32768.f;
            b[2 * i] = (int16_t)fminf(fmaxf(lrintf(vi), -32768), 32767); b[2 * i + 1] = (int16_t)fminf(fmaxf(lrintf(vq), -32768), 32767);
        }
        r = send_msg(c, MSG_INT16_IQ, c->dig_gain_db, STREAM_IQ, b, 4 * n); free(b);
    }
    c->iq_out_n = 0;
    return r;
}

static int process_iq(client_t *c, const float complex *x, int n) {
    static float complex a[BLOCK], b[BLOCK], scratch[BLOCK + 1024];
    for (int i = 0; i < n; i++) {
        a[i] = x[i] * (float complex)c->rot;
        c->rot *= c->rot_step;
        if (++c->rot_n == 4096) { c->rot /= cabs(c->rot); c->rot_n = 0; }   // renormalise the magnitude
    }
    float complex *in = a, *out = b; int m = n;
    for (int s = 0; s < c->nstages; s++) {
        hb_run(&c->hb[s], in, m, out, scratch);
        m /= 2; float complex *t = in; in = out; out = t;
    }
    if (c->iq_out_n + m > c->iq_out_cap) {
        c->iq_out_cap = (c->iq_out_n + m) * 2;
        c->iq_out = realloc(c->iq_out, c->iq_out_cap * sizeof(float complex));
    }
    memcpy(c->iq_out + c->iq_out_n, in, m * sizeof(float complex));
    c->iq_out_n += m;
    // messages of ~20 ms, at most 64 k values
    int want = (int)(iq_rate(c) / 50); if (want < 256) want = 256; if (want > 65536) want = 65536;
    if (c->iq_out_n >= want) return flush_iq(c);
    return 0;
}

// ---------------------------------------------------------------- FFT / panorama
static int emit_fft(client_t *c) {
    uint32_t P = c->fft_pixels;
    uint8_t *line = malloc(P);
    double span = fft_span(c), binw = FS_HZ / FFT_N;
    float off = (float)c->fft_offset, range = (float)c->fft_range;
    double norm = 1.0 / ((double)c->fft_frames * fftwin_sum * fftwin_sum);
    for (uint32_t p = 0; p < P; p++) {
        double flo = c->fft_center - span / 2 + span * p / P, fhi = flo + span / P;
        long jlo = (long)floor((flo - device_center) / binw + FFT_N / 2);
        long jhi = (long)ceil((fhi - device_center) / binw + FFT_N / 2) - 1;
        if (jhi < jlo) jhi = jlo;
        float best = 0; int any = 0;
        for (long j = jlo; j <= jhi; j++) {
            if (j < 0 || j >= FFT_N) continue;
            float v = c->fft_acc[j]; if (!any || v > best) best = v; any = 1;
        }
        float db = any ? 10.f * log10f((float)(best * norm) + 1e-30f) : -200.f;
        float v = 255.f * (1.f - (off - db) / range);
        line[p] = (uint8_t)fminf(fmaxf(lrintf(v), 0), 255);
    }
    int r = send_msg(c, MSG_UINT8_FFT, 0, STREAM_FFT, line, P);
    free(line);
    memset(c->fft_acc, 0, FFT_N * sizeof(float)); c->fft_frames = 0;
    return r;
}

static int process_fft(client_t *c, const float complex *x, int n) {
    for (int i = 0; i < n; i++) {
        c->fft_in[c->fft_fill++] = x[i];
        if (c->fft_fill == FFT_N) {
            for (int k = 0; k < FFT_N; k++) { fftbuf[k] = c->fft_in[k] * fftwin[k]; }   // fftwf_complex = float complex, as complex.h comes first
            fftwf_execute(fftplan);
            for (int k = 0; k < FFT_N; k++) {
                int j = (k + FFT_N / 2) & (FFT_N - 1);           // fftshift
                c->fft_acc[j] += crealf(fftbuf[k]) * crealf(fftbuf[k]) + cimagf(fftbuf[k]) * cimagf(fftbuf[k]);
            }
            c->fft_fill = 0;
            if (++c->fft_frames >= c->fft_frames_target && emit_fft(c)) return -1;
        }
    }
    return 0;
}

// ---------------------------------------------------------------- Commands
static void client_defaults(client_t *c) {
    c->mode = MODE_IQ_ONLY; c->enabled = 0; c->gain_idx = device_gain_idx;
    c->iq_fmt = FMT_INT16; c->iq_stage = 5; c->dig_gain_db = 0;
    c->fft_fmt = FMT_UINT8; c->fft_stage = 0; c->fft_pixels = 2048; c->fft_range = 150; c->fft_offset = 0;
    c->iq_center = device_center; c->fft_center = device_center;
    c->rot = 1; c->rot_n = 0;
    c->fft_frames_target = (int)(FS_HZ / FFT_N / FFT_FPS); if (c->fft_frames_target < 1) c->fft_frames_target = 1;
    ddc_setup(c); set_rotator(c);
}

// Keep the I/Q window inside the received band, or move the device after it.
static void place_iq(client_t *c, double f) {
    c->iq_center = f;
    if (fabs(f - device_center) > iq_slack(c)) {
        retune(f);
        if (c->mode & MODE_FFT_ONLY) c->fft_center = device_center;
    }
    set_rotator(c);
}

static int handle_setting(client_t *c, uint32_t s, uint32_t v) {
    if (verbose) LOG("Setting %u = %u", s, v);
    switch (s) {
    case S_STREAMING_MODE: c->mode = v; break;
    case S_STREAMING_ENABLED:
        c->enabled = v; c->iq_out_n = 0; c->fft_fill = 0; c->fft_frames = 0; memset(c->fft_acc, 0, FFT_N * sizeof(float));
        atomic_store(&ring_r, atomic_load(&ring_w));      // start fresh
        LOG("Streaming %s (mode %u, I/Q %.1f kS/s format %u, centre %.6f MHz, device %.6f MHz)", v ? "on" : "off",
            c->mode, iq_rate(c) / 1e3, c->iq_fmt, c->iq_center / 1e6, device_center / 1e6);
        break;
    case S_GAIN: apply_gain(v); c->gain_idx = device_gain_idx; return send_client_sync(c);
    case S_IQ_FORMAT: if (v == FMT_UINT8 || v == FMT_INT16 || v == FMT_FLOAT) c->iq_fmt = v; break;
    case S_IQ_DECIMATION:
        if (v > DECIM_STAGES) v = DECIM_STAGES;
        c->iq_stage = v; ddc_setup(c); place_iq(c, c->iq_center); return send_client_sync(c);
    case S_IQ_DIGITAL_GAIN: c->dig_gain_db = v > 60 ? 60 : v; break;
    case S_IQ_FREQUENCY: place_iq(c, (double)v); return send_client_sync(c);
    case S_FFT_FORMAT: c->fft_fmt = v; break;
    case S_FFT_FREQUENCY:
        // With the FFT running the receiver follows the panorama window (as Airspy's SpyServer does).
        c->fft_center = (double)v; retune((double)v); c->fft_center = device_center;
        set_rotator(c); return send_client_sync(c);
    case S_FFT_DECIMATION: c->fft_stage = v > DECIM_STAGES ? DECIM_STAGES : v; return send_client_sync(c);
    case S_FFT_DB_OFFSET: c->fft_offset = (int32_t)v; break;
    case S_FFT_DB_RANGE: c->fft_range = v < 10 ? 10 : v; break;
    case S_FFT_DISPLAY_PIXELS: c->fft_pixels = v < 100 ? 100 : v > 32768 ? 32768 : v; break;
    default: if (verbose) LOG("unknown setting %u", s);
    }
    return 0;
}

// Reads the commands available; -1 = connection closed
static int read_commands(client_t *c, uint8_t *buf, size_t *fill, size_t cap) {
    ssize_t k = recv(c->fd, buf + *fill, cap - *fill, MSG_DONTWAIT);
    if (k == 0) return -1;
    if (k < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
    *fill += (size_t)k;
    size_t pos = 0;
    while (*fill - pos >= 8) {
        uint32_t type, len; memcpy(&type, buf + pos, 4); memcpy(&len, buf + pos + 4, 4);
        if (len > 4096) { LOG("Command of %u bytes — stream out of step, disconnecting", len); return -1; }
        if (*fill - pos < 8 + len) break;
        const uint8_t *body = buf + pos + 8;
        if (type == CMD_HELLO && len >= 4) {
            uint32_t ver; memcpy(&ver, body, 4);
            LOG("Hello from \"%.*s\", protocol %u.%u.%u", (int)(len - 4), body + 4, ver >> 24, (ver >> 16) & 0xFF, ver & 0xFFFF);
            if (send_device_info(c) || send_client_sync(c)) return -1;
        } else if (type == CMD_SET_SETTING && len >= 8) {
            uint32_t s, v; memcpy(&s, body, 4); memcpy(&v, body + 4, 4);
            if (handle_setting(c, s, v)) return -1;
        } else if (type == CMD_PING) {
            if (send_msg(c, MSG_PONG, 0, STREAM_STATUS, NULL, 0)) return -1;
        }
        pos += 8 + len;
    }
    memmove(buf, buf + pos, *fill - pos); *fill -= pos;
    return 0;
}

// ---------------------------------------------------------------- Onlooker
// The server serves one client at a time. A second caller while one is streaming (in SDR Oxide the
// "Test connection" button, which only does the handshake) used to sit unanswered in the backlog
// and time out after 3 s. Now it is taken on the side: its HELLO gets the device info and the state
// with can_control = 0 (the receiver belongs to the running client), then it is disconnected.
// Nothing is streamed to it, and the running stream is not paused.
// Why: HDZ 2026-12-02: „die verbindung lässt sich nicht testen obwohl sie läuft“.
static int listen_fd = -1;
#define GUEST_TIMEOUT_S 3

typedef struct { int fd; uint8_t buf[512]; size_t fill; time_t since; char peer[64]; } guest_t;

static void guest_close(guest_t *g) { if (g->fd >= 0) close(g->fd); g->fd = -1; g->fill = 0; }

static void guest_accept(guest_t *g) {
    struct sockaddr_in pa; socklen_t pl = sizeof pa;
    int fd = accept(listen_fd, (struct sockaddr *)&pa, &pl);
    if (fd < 0) return;
    g->fd = fd; g->fill = 0; g->since = time(NULL);
    snprintf(g->peer, sizeof g->peer, "%s:%d", inet_ntoa(pa.sin_addr), ntohs(pa.sin_port));
}

// Reads what the onlooker sent; answers its HELLO with the running client's state.
static void guest_read(guest_t *g, const client_t *owner) {
    ssize_t k = recv(g->fd, g->buf + g->fill, sizeof g->buf - g->fill, MSG_DONTWAIT);
    if (k == 0 || (k < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) { guest_close(g); return; }
    if (k > 0) g->fill += (size_t)k;
    if (g->fill < 8) return;
    uint32_t type, len; memcpy(&type, g->buf, 4); memcpy(&len, g->buf + 4, 4);
    if (type != CMD_HELLO || len > sizeof g->buf - 8) { guest_close(g); return; }
    if (g->fill < 8 + len) return;
    client_t c; memset(&c, 0, sizeof c);
    c.fd = g->fd;
    c.iq_stage = owner->iq_stage; c.fft_stage = owner->fft_stage;
    c.iq_center = owner->iq_center; c.fft_center = owner->fft_center;
    int bad = send_device_info(&c) || send_client_sync_ctl(&c, 0);
    LOG("Onlooker %s: %s, no control, disconnected", g->peer, bad ? "sending failed" : "device info sent");
    guest_close(g);
}

static void serve(int fd, const char *peer) {
    client_t c; memset(&c, 0, sizeof c);
    c.fd = fd;
    c.fft_acc = calloc(FFT_N, sizeof(float));
    c.fft_in = calloc(FFT_N, sizeof(float complex));
    client_defaults(&c);
    uint8_t cmd[8192]; size_t fill = 0;
    float complex blk[BLOCK];
    time_t t_last = time(NULL); uint64_t drops0 = atomic_load(&ring_drops);
    guest_t guest = { .fd = -1 };
    LOG("Client %s connected", peer);
    while (!stop_flag) {
        // The client, and beside it either the listening socket (for an onlooker) or the onlooker itself.
        struct pollfd pf[2] = { { fd, POLLIN, 0 }, { guest.fd >= 0 ? guest.fd : listen_fd, POLLIN, 0 } };
        int pr = poll(pf, pf[1].fd >= 0 ? 2 : 1, 5);
        if (pr > 0 && (pf[0].revents & (POLLIN | POLLHUP | POLLERR))) {
            if (read_commands(&c, cmd, &fill, sizeof cmd)) break;
        }
        if (pr > 0 && pf[1].fd >= 0 && (pf[1].revents & (POLLIN | POLLHUP | POLLERR))) {
            if (guest.fd < 0) guest_accept(&guest); else guest_read(&guest, &c);
        }
        if (guest.fd >= 0 && time(NULL) - guest.since > GUEST_TIMEOUT_S) {
            LOG("Onlooker %s: no HELLO within %d s, disconnected", guest.peer, GUEST_TIMEOUT_S);
            guest_close(&guest);
        }
        // Take data from the ring
        uint64_t r = atomic_load_explicit(&ring_r, memory_order_relaxed);
        uint64_t w = atomic_load_explicit(&ring_w, memory_order_acquire);
        int err = 0;
        while (w - r >= BLOCK) {
            for (int i = 0; i < BLOCK; i++) {
                uint32_t k = (uint32_t)((r + i) & (RING_N - 1));
                blk[i] = (ring_i[k] + I * ring_q[k]) * (1.0f / 32768.0f);
            }
            r += BLOCK;
            atomic_store_explicit(&ring_r, r, memory_order_release);
            if (!c.enabled) continue;
            if ((c.mode & MODE_FFT_ONLY) && process_fft(&c, blk, BLOCK)) { err = 1; break; }
            if ((c.mode & MODE_IQ_ONLY) && process_iq(&c, blk, BLOCK)) { err = 1; break; }
        }
        if (err) break;
        time_t now = time(NULL);
        if (now - t_last >= 10) {
            uint64_t d = atomic_load(&ring_drops);
            if (d != drops0) LOG("Ring overflowed: %llu samples dropped", (unsigned long long)(d - drops0));
            drops0 = d; t_last = now;
        }
    }
    LOG("Client %s disconnected", peer);
    guest_close(&guest);
    for (int i = 0; i < c.nstages; i++) hb_free(&c.hb[i]);
    free(c.iq_out); free(c.fft_acc); free(c.fft_in);
    close(fd);
}

static void on_sig(int s) { (void)s; stop_flag = 1; }

int main(int argc, char **argv) {
    int port = 5555;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-p") && i + 1 < argc) port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-v")) verbose = 1;
        else if (!strcmp(argv[i], "-i") && i + 1 < argc) { i++; low_if = strcmp(argv[i], "zero") != 0; }
        // "aus" kept beside "off": the units on the first stations were written with it.
        else if (!strcmp(argv[i], "-a") && i + 1 < argc) { i++; agc_hz = !strcmp(argv[i], "aus") || !strcmp(argv[i], "off") ? 0 : atoi(argv[i]);
            if (agc_hz != 0 && agc_hz != 5 && agc_hz != 50 && agc_hz != 100) { fprintf(stderr, "-a: off, 5, 50 or 100\n"); return 2; } }
        else if (!strcmp(argv[i], "-r") && i + 1 < argc) { fixed_grdb = atoi(argv[++i]); if (fixed_grdb < 20) fixed_grdb = 20; if (fixed_grdb > 59) fixed_grdb = 59; }
        else { fprintf(stderr, "Usage: %s [-p port] [-a off|5|50|100] [-r 20..59] [-i lowif|zero] [-v]\n", argv[0]); return 2; }
    }
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig); signal(SIGPIPE, SIG_IGN);

    // Prepare the FFT (Blackman-Harris, 4 terms)
    fftbuf = fftwf_alloc_complex(FFT_N);
    fftplan = fftwf_plan_dft_1d(FFT_N, fftbuf, fftbuf, FFTW_FORWARD, FFTW_ESTIMATE);
    fftwin = malloc(FFT_N * sizeof(float)); fftwin_sum = 0;
    for (int k = 0; k < FFT_N; k++) {
        double t = 2 * M_PI * k / (FFT_N - 1);
        fftwin[k] = (float)(0.35875 - 0.48829 * cos(t) + 0.14128 * cos(2 * t) - 0.01168 * cos(3 * t));
        fftwin_sum += fftwin[k];
    }

    // Open the device
    sdrplay_api_ErrT e; float ver;
    if ((e = sdrplay_api_Open()) != sdrplay_api_Success) { LOG("Opening the API: %s", sdrplay_api_GetErrorString(e)); return 1; }
    sdrplay_api_ApiVersion(&ver);
    sdrplay_api_LockDeviceApi();
    sdrplay_api_DeviceT devs[4]; unsigned int nd = 0;
    sdrplay_api_GetDevices(devs, &nd, 4);
    if (!nd) { LOG("no RSP found"); sdrplay_api_UnlockDeviceApi(); sdrplay_api_Close(); return 1; }
    dev = devs[0];
    if ((e = sdrplay_api_SelectDevice(&dev)) != sdrplay_api_Success) { LOG("Selecting the device: %s", sdrplay_api_GetErrorString(e)); return 1; }
    sdrplay_api_UnlockDeviceApi();
    dev_handle = dev.dev;
    snprintf(serial_str, sizeof serial_str, "%s", dev.SerNo);
    sdrplay_api_GetDeviceParams(dev_handle, &dparams);
    if (low_if) FS_HZ = 2048000.0;
    dparams->devParams->fsFreq.fsHz = low_if ? 8192000.0 : FS_HZ;
    sdrplay_api_RxChannelParamsT *ch = dparams->rxChannelA;
    ch->tunerParams.rfFreq.rfHz = device_center;
    ch->tunerParams.bwType = sdrplay_api_BW_1_536;
    ch->tunerParams.ifType = low_if ? sdrplay_api_IF_2_048 : sdrplay_api_IF_Zero;
    ch->tunerParams.gain.gRdB = fixed_grdb;
    ch->tunerParams.gain.LNAstate = (unsigned char)((lna_states(device_center) - 1) - (int)device_gain_idx < 0 ? 0 : (lna_states(device_center) - 1) - (int)device_gain_idx);
    ch->ctrlParams.agc.enable = agc_hz == 5 ? sdrplay_api_AGC_5HZ : agc_hz == 50 ? sdrplay_api_AGC_50HZ
                              : agc_hz == 100 ? sdrplay_api_AGC_100HZ : sdrplay_api_AGC_DISABLE;
    ch->ctrlParams.agc.setPoint_dBfs = -30;
    ch->ctrlParams.dcOffset.DCenable = 1; ch->ctrlParams.dcOffset.IQenable = 1;
    // Notch filters explicitly off (the API default is already 0): the MW/FM broadcast notch and
    // the DAB notch. Why: HDZ 2026-12-02 „mach den Filter für MW und DAB aus“ — set and logged,
    // so the state is on record rather than assumed.
    if (dev.hwVer == SDRPLAY_RSP1A_ID) {
        dparams->devParams->rsp1aParams.rfNotchEnable = 0;
        dparams->devParams->rsp1aParams.rfDabNotchEnable = 0;
    }
    sdrplay_api_CallbackFnsT cb = { rx_cb, NULL, ev_cb };
    if ((e = sdrplay_api_Init(dev_handle, &cb, NULL)) != sdrplay_api_Success) { LOG("Init: %s", sdrplay_api_GetErrorString(e)); return 1; }
    LOG("API %.2f, RSP hwVer %d serial %s, %.3f MS/s, %s, filter 1.536 MHz, port %d", ver, dev.hwVer, serial_str, FS_HZ / 1e6,
        low_if ? "low-IF 2.048 MHz (sampling 8.192 MS/s)" : "zero-IF", port);
    if (agc_hz) LOG("AGC %d Hz, set point -30 dBFS", agc_hz); else LOG("AGC off, fixed IF attenuation %d dB", fixed_grdb);
    if (dev.hwVer == SDRPLAY_RSP1A_ID)
        LOG("Notch filters: MW/FM %s, DAB %s, bias-T %s",
            dparams->devParams->rsp1aParams.rfNotchEnable ? "ON" : "off",
            dparams->devParams->rsp1aParams.rfDabNotchEnable ? "ON" : "off",
            ch->rsp1aTunerParams.biasTEnable ? "ON" : "off");

    int ls = socket(AF_INET, SOCK_STREAM, 0), one = 1;
    listen_fd = ls;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = INADDR_ANY };
    if (bind(ls, (struct sockaddr *)&a, sizeof a) || listen(ls, 4)) { LOG("Port %d: %s", port, strerror(errno)); return 1; }

    while (!stop_flag) {
        struct pollfd pf = { ls, POLLIN, 0 };
        int pr = poll(&pf, 1, 200);
        atomic_store(&ring_r, atomic_load(&ring_w));   // nothing piles up without a client
        if (pr <= 0) continue;
        struct sockaddr_in pa; socklen_t pl = sizeof pa;
        int fd = accept(ls, (struct sockaddr *)&pa, &pl);
        if (fd < 0) continue;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        int sb = 1 << 20; setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
        char peer[64]; snprintf(peer, sizeof peer, "%s:%d", inet_ntoa(pa.sin_addr), ntohs(pa.sin_port));
        serve(fd, peer);
    }
    LOG("Exit");
    close(ls);
    sdrplay_api_Uninit(dev_handle);
    sdrplay_api_ReleaseDevice(&dev);
    sdrplay_api_Close();
    return 0;
}

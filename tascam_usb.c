/*
 * tascam_usb.c - TASCAM US-1800 USB audio output driver (macOS, userspace)
 *
 * Sends audio from stdin (S24_3LE raw PCM) to the TASCAM US-1800 via
 * isochronous USB transfers using IOKit LowLatency API.
 *
 * Usage:
 *   ./tascam_usb [channels] [sample_rate] [--stereo-stdin]
 *   ./tascam_usb --test-tone [volume]
 *
 * Defaults: 2 channels, 48000 Hz
 *
 * Build:
 *   clang -O2 -o tascam_usb tascam_usb.c \
 *     -framework IOKit -framework CoreFoundation -lm
 *
 * Env:
 *   TASCAM_USB_RING_LOG_SEC — [ring] interval (0=off default; 2–120 to enable).
 *   TASCAM_USB_STEREO_STDIN=1 or --stereo-stdin (4ch): stereo S24 stdin → quad in driver.
 *   TASCAM_USB_PREBUFFER_KB — ring fill before isoch starts (default 10; 8–256). Lower = tighter monitoring latency.
 *   TASCAM_USB_TRIM_GRACE_SEC — delay before trim + startup_shed (default 0.15s; 0.15–6).
 *   TASCAM_USB_TRIM_SLACK_MS — jitter pad in hi target, pre-headroom (default 22; 12–80).
 *   TASCAM_USB_STARTUP_LIVE_MS — ms of 4ch audio allowed above prebuffer after shed (40–400, default 42).
 *   TASCAM_USB_STEADY_TRIM — 1 (default) = trim when ring_avail > hi; 0 = off (only startup_shed + rare
 *     panic shed ~550ms+). If glitches match with BlackHole *and* VB-Cable, suspect this path or isoch
 *     resync — try 0 and watch tascam.log for latency_trim vs isoch_frame_issue.
 *   TASCAM_USB_STEADY_HEADROOM_MS — extra ring depth above prebuffer+slack before steady trim (default 55;
 *     40–500). Lower → tighter monitoring (drums); too low risks underruns or trim stutter.
 *   TASCAM_USB_PROACTIVE_RESYNC_SEC — realign isoch start_frame to bus every N seconds (default 17; 0 = off).
 *   TASCAM_USB_PROACTIVE_BLEND_FRAMES — after proactive resync only, S24 linear crossfade (smootherstep on mix)
 *     this many sample frames (default 4800 ~100 ms @ 48 kHz; 0 = off). Ring trims stay instant.
 *
 * Build-time (edit/recompile): LATENCY_PANIC_RING_EXTRA_MS, LATENCY_PANIC_MAX_SKIP_MS — panic shed when STEADY_TRIM=0.
 */
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <IOKit/IOCFPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <signal.h>
#include <pthread.h>
#include <fcntl.h>
#include <time.h>
#include <strings.h>
#include <stdint.h>

#define VID 0x0644
#define PID 0x8030
#define FRAMES_PER_PKT 6
#define ISOC_FRAMES 8
#define NUM_XFERS 8

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Packed S24_3LE (sign-extended to int32 for DSP). */
#define S24_MAX 8388607
#define S24_MIN (-8388608)
#define PCM_BYTES_PER_FRAME (3)
/* Hardware / isoch layout supports up to 8ch; blend state sized for max. */
#define CHANNEL_CAP 8
/* stdin stereo path: one S24 stereo frame in, duplicated to interleaved L,R,L,R in ring. */
#define STEREO_S24_PACKED_BYTES (2 * PCM_BYTES_PER_FRAME)
#define QUAD_RING_BYTES_PER_STEREO_FRAME (STEREO_S24_PACKED_BYTES * 2)

/* Bytes from RING_SIZE reserved so hi never equals ring full (avoids wr==rd ambiguity). */
#define RING_AVAIL_HEADROOM_BYTES (96 * 1024)

static volatile int g_running = 1;
static void on_signal(int s) { (void)s; g_running = 0; }

static IOUSBInterfaceInterface300 **g_iface = NULL;
static int g_pipe_out = 0;
static int g_channels = 2;
static int g_rate = 48000;
static int g_sent = 0, g_done = 0, g_errs = 0;
/* Successful LowLatencyWriteIsochPipeAsync after kr 0xe00002ee (IsoTooOld / stale start_frame). */
static int g_isoc_stale_start_retries = 0;
/* xfers where overall IOReturn succeeded but a slot had bad frStatus or short frActCount */
static int g_iso_frame_glitch = 0;

static int g_test_tone = 0;
static double g_tone_vol = 0.1;
static double g_tone_phase = 0.0;
/* When set with 4ch USB: stdin is stereo packed S24_3LE; expand each frame to L,R,L,R in ring. */
static int g_stereo_stdin = 0;

typedef struct {
    uint8_t *audio;
    IOUSBLowLatencyIsocFrame *frames;
    UInt64 start_frame;
    int idx;
} Xfer;

static Xfer g_xfers[NUM_XFERS];
static UInt64 g_next_frame = 0;

static void fill_tone(uint8_t *buf, int n_frames);

/* Ring buffer for stdin pre-buffering (fed by reader thread) */
#define RING_SIZE (1 << 20)  /* 1 MiB — absorbs ~40–80 ms of 4ch@48k S24 backpressure vs 512 KiB */
#define RING_MASK (RING_SIZE - 1)
/* Pre-stream fill (bytes); runtime override TASCAM_USB_PREBUFFER_KB (8–256). */
#define PREBUFFER_DEFAULT_BYTES (10 * 1024)
static int g_prebuffer_bytes = PREBUFFER_DEFAULT_BYTES;
/* Seconds after "Streaming..." before trim/shed (override TASCAM_USB_TRIM_GRACE_SEC). */
static double g_trim_grace_sec = 0.15;
/* One-shot: drop ring above prebuffer + this many ms of 4ch PCM (TASCAM_USB_STARTUP_LIVE_MS). */
static int g_startup_live_ms = 42;
/* Extra ms in hi = prebuffer + slack + headroom; lower slack → lower steady-state latency ceiling. */
static int g_trim_slack_ms = 22;
/* Steady-state hi-based latency trimming (TASCAM_USB_STEADY_TRIM; 0 to A/B robotic bursts). */
static int g_steady_latency_trim = 1;
/* Milliseconds of quad PCM allowed above prebuffer+slack before trim (env STEADY_HEADROOM_MS). */
static int g_steady_headroom_ms = 55;
/* Periodic resync() interval; set in main from env (default 17 s). */
static double g_proactive_resync_sec = 17.0;
static double g_last_proactive_resync_mono = 0.0;
static int g_proactive_resync_count = 0;
/* Crossfade after proactive resync only (USB timing); long default → minimal audible tweak. */
static int g_proactive_blend_frames_config = 4800;
static volatile int g_proactive_blend_arm = 0;
static int g_proactive_blend_frames_left = 0;
static int g_proactive_blend_total_frames = 0;
static int g_proactive_blend_anchor_valid = 0;
static int g_last_frame_blend_valid = 0;
static int g_prev_frame_blend_valid = 0;
static uint8_t g_proactive_blend_anchor[CHANNEL_CAP * PCM_BYTES_PER_FRAME];
static uint8_t g_last_frame_blend[CHANNEL_CAP * PCM_BYTES_PER_FRAME];
static uint8_t g_prev_frame_blend[CHANNEL_CAP * PCM_BYTES_PER_FRAME];

static uint8_t g_ring[RING_SIZE];
static int g_ring_wr = 0;
static int g_ring_rd = 0;
static pthread_t g_reader_thread;
static int g_underruns = 0;
/* Dropped bytes from stdin ring to shed backlog after glitches (avoids stuck +100–200 ms delay). */
static int g_latency_trims = 0;

static int ring_avail(void)
{
    int wr = __atomic_load_n(&g_ring_wr, __ATOMIC_ACQUIRE);
    int rd = __atomic_load_n(&g_ring_rd, __ATOMIC_RELAXED);
    return (wr - rd) & RING_MASK;
}

static void *reader_thread(void *arg)
{
    (void)arg;
    if (!g_stereo_stdin) {
        uint8_t tmp[16384];
        while (g_running) {
            int wr = __atomic_load_n(&g_ring_wr, __ATOMIC_RELAXED);
            int rd = __atomic_load_n(&g_ring_rd, __ATOMIC_ACQUIRE);
            int used = (wr - rd) & RING_MASK;
            int space = (RING_SIZE - 1) - used;
            if (space < (int)sizeof(tmp)) { usleep(1000); continue; }
            int n = (int)read(STDIN_FILENO, tmp, sizeof(tmp));
            if (n <= 0) { g_running = 0; break; }
            for (int i = 0; i < n; i++)
                g_ring[(wr + i) & RING_MASK] = tmp[i];
            __atomic_store_n(&g_ring_wr, (wr + n) & RING_MASK, __ATOMIC_RELEASE);
        }
        return NULL;
    }

    /* Stereo on stdin → quad in ring (replaces stereo_to_quad_s24.py + extra pipe). */
    uint8_t inb[16384 + STEREO_S24_PACKED_BYTES];
    int carry = 0;
    while (g_running) {
        int wr = __atomic_load_n(&g_ring_wr, __ATOMIC_RELAXED);
        int rd = __atomic_load_n(&g_ring_rd, __ATOMIC_ACQUIRE);
        int used = (wr - rd) & RING_MASK;
        int space = (RING_SIZE - 1) - used;
        int room_stereo = (space / QUAD_RING_BYTES_PER_STEREO_FRAME) * STEREO_S24_PACKED_BYTES;
        if (room_stereo < STEREO_S24_PACKED_BYTES && carry < STEREO_S24_PACKED_BYTES) {
            usleep(1000);
            continue;
        }

        int max_read = (int)sizeof(inb) - carry;
        if (max_read > room_stereo - carry) max_read = room_stereo - carry;
        if (max_read < 1) {
            usleep(1000);
            continue;
        }

        int nr = (int)read(STDIN_FILENO, inb + carry, max_read);
        if (nr <= 0) {
            g_running = 0;
            break;
        }

        int tot = carry + nr;
        int n6 = (tot / STEREO_S24_PACKED_BYTES) * STEREO_S24_PACKED_BYTES;
        int w = wr;
        for (int p = 0; p < n6; p += STEREO_S24_PACKED_BYTES) {
            uint8_t *s = inb + p;
            for (int t = 0; t < STEREO_S24_PACKED_BYTES; t++) {
                g_ring[w & RING_MASK] = s[t];
                w++;
            }
            for (int t = 0; t < STEREO_S24_PACKED_BYTES; t++) {
                g_ring[w & RING_MASK] = s[t];
                w++;
            }
        }
        __atomic_store_n(&g_ring_wr, w & RING_MASK, __ATOMIC_RELEASE);

        carry = tot - n6;
        if (carry > 0) memmove(inb, inb + n6, (size_t)carry);
    }
    return NULL;
}

/* Periodic [ring] lines must not run on the USB CFRunLoop thread — fprintf can block on
 * a full stderr pipe / slow disk and stall isoch completions (audible ~10–30s cadence). */
/* 0 = off (default). Periodic file I/O from logs correlates with glitches when stderr is capture.log. */
static double g_ring_log_interval_sec = 0.0;

static void *ring_log_thread(void *arg)
{
    (void)arg;
    while (g_running) {
        double left = g_ring_log_interval_sec;
        while (left > 0.0 && g_running) {
            double chunk = left > 0.25 ? 0.25 : left;
            usleep((useconds_t)(chunk * 1000000.0));
            left -= chunk;
        }
        if (!g_running) break;
        if (!g_test_tone)
            fprintf(stderr,
                    "[tascam_usb][ring] avail=%d underruns=%d latency_trims=%d iso_frame_glitch_xfers=%d\n",
                    ring_avail(), g_underruns, g_latency_trims, g_iso_frame_glitch);
    }
    return NULL;
}

/* Hold last good isoch buffer on underrun (silence was audible as dropouts / 'weird' gaps). */
#define MAX_ISO_AUDIO_BYTES (ISOC_FRAMES * FRAMES_PER_PKT * CHANNEL_CAP * PCM_BYTES_PER_FRAME)
static uint8_t g_last_stdin[MAX_ISO_AUDIO_BYTES];
static int g_last_stdin_n;

static double mono_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* Set when "Streaming..." begins. */
static double g_iso_stream_start_mono = 0.0;
static int g_startup_shed_done = 0;
/* Steady-state latency_trim uses this — multiple isoch completions can call fill_stdin back-to-back;
 * without a cooldown each path may skip max_skip → seconds of robotic stutter + stderr blocks RT thread. */
static double g_last_steady_trim_mono = -1e9;
static double g_last_lt_log_mono = -1e9;
static int g_latency_trim_log_batch = 0;
#ifndef LATENCY_TRIM_COOLDOWN_SEC
#define LATENCY_TRIM_COOLDOWN_SEC 0.035
#endif
/* While in cooldown, still trim if backlog is clearly huge (bytes above hi). */
#ifndef LATENCY_TRIM_COOLDOWN_OVERRUN_BYTES
#define LATENCY_TRIM_COOLDOWN_OVERRUN_BYTES (18 * 1024)
#endif
#ifndef LATENCY_TRIM_LOG_MIN_SEC
#define LATENCY_TRIM_LOG_MIN_SEC 1.2
#endif
/* Trim only when clearly over hi — ignores small reader oscillation. */
#ifndef LATENCY_TRIM_MIN_EXCESS
#define LATENCY_TRIM_MIN_EXCESS 3072
#endif
/* Per isoch pull, skip at most this many ms of PCM toward hi (spread backlog over many frames). */
#ifndef LATENCY_TRIM_MAX_SKIP_MS
#define LATENCY_TRIM_MAX_SKIP_MS 72
#endif
/* Extra ms above prebuffer+slack when STEADY_TRIM=0 (panic shed only). */
#ifndef LATENCY_PANIC_RING_EXTRA_MS
#define LATENCY_PANIC_RING_EXTRA_MS 550
#endif
/* Max ms to shed per isoch pull in panic path (more conservative than steady trim). */
#ifndef LATENCY_PANIC_MAX_SKIP_MS
#define LATENCY_PANIC_MAX_SKIP_MS 40
#endif

static inline int pcm_frame_bytes(void) { return g_channels * PCM_BYTES_PER_FRAME; }

static int32_t s24le_load_i32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    if (u & 0x800000u) u |= 0xFF000000u;
    return (int32_t)u;
}

static void s24le_store_i32(uint8_t *p, int32_t v)
{
    if (v > S24_MAX) v = S24_MAX;
    if (v < S24_MIN) v = S24_MIN;
    uint32_t u = (uint32_t)v & 0xFFFFFFu;
    p[0] = (uint8_t)(u & 0xFF);
    p[1] = (uint8_t)((u >> 8) & 0xFF);
    p[2] = (uint8_t)((u >> 16) & 0xFF);
}

/* Perlin smootherstep on [0,1] — single definition for crossfade easing. */
static double smootherstep01(double u)
{
    if (u <= 0.0) return 0.0;
    if (u >= 1.0) return 1.0;
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0);
}

/* Round float blend sample to S24 (half away from zero); clamp before packing. */
static int32_t double_to_s24_blend(double o)
{
    double r = o >= 0.0 ? o + 0.5 : o - 0.5;
    if (r > (double)S24_MAX) return S24_MAX;
    if (r < (double)S24_MIN) return S24_MIN;
    return (int32_t)r;
}

/* Advance ring read pointer by skip (caller frame-aligns); returns new rd and refreshed avail. */
static int ring_drop_front_bytes(int rd, int skip, int *avail_out)
{
    rd = (rd + skip) & RING_MASK;
    __atomic_store_n(&g_ring_rd, rd, __ATOMIC_RELEASE);
    int wr = __atomic_load_n(&g_ring_wr, __ATOMIC_ACQUIRE);
    *avail_out = (wr - rd) & RING_MASK;
    return rd;
}

static void fill_tone(uint8_t *buf, int n_frames)
{
    for (int f = 0; f < n_frames; f++) {
        double s = sin(2.0 * M_PI * 440.0 * g_tone_phase / g_rate) * g_tone_vol;
        g_tone_phase += 1.0;
        int64_t v = llrint(s * (double)S24_MAX);
        if (v > S24_MAX) v = S24_MAX;
        if (v < S24_MIN) v = S24_MIN;
        int stride = pcm_frame_bytes();
        for (int ch = 0; ch < g_channels; ch++)
            s24le_store_i32(buf + f * stride + ch * PCM_BYTES_PER_FRAME, (int32_t)v);
    }
}

/* Crossfade from last output (g_last_frame_blend) into new PCM — proactive resync only. */
static void arm_pcm_crossfade(int frames)
{
    if (frames <= 0 || !g_last_frame_blend_valid) return;
    if (g_proactive_blend_frames_left > 0) return;
    int fb = pcm_frame_bytes();
    if (g_prev_frame_blend_valid) {
        for (int c = 0; c < g_channels; c++) {
            int32_t p = s24le_load_i32(g_prev_frame_blend + c * PCM_BYTES_PER_FRAME);
            int32_t l = s24le_load_i32(g_last_frame_blend + c * PCM_BYTES_PER_FRAME);
            int32_t sm = (int32_t)(((int64_t)p + (int64_t)l * 2) / 3);
            s24le_store_i32(g_proactive_blend_anchor + c * PCM_BYTES_PER_FRAME, sm);
        }
    } else {
        memcpy(g_proactive_blend_anchor, g_last_frame_blend, (size_t)fb);
    }
    g_proactive_blend_anchor_valid = 1;
    g_proactive_blend_total_frames = frames;
    g_proactive_blend_frames_left = frames;
}

static int fill_stdin(uint8_t *buf, int n_bytes)
{
    int wr = __atomic_load_n(&g_ring_wr, __ATOMIC_ACQUIRE);
    int rd = __atomic_load_n(&g_ring_rd, __ATOMIC_RELAXED);
    int avail = (wr - rd) & RING_MASK;

    /* After grace: if ring has grown well past nominal (post-glitch backlog), skip ahead. */
    {
        int frame = pcm_frame_bytes();
        int trim_ok = (g_iso_stream_start_mono > 0.0 &&
                       (mono_seconds() - g_iso_stream_start_mono) >= g_trim_grace_sec);
        if (frame > 0 && g_rate > 0 && trim_ok) {
            int64_t bps = (int64_t)g_rate * frame;
            /* One-shot cold-start: stack can exceed hi before USB catches up — shed once. */
            if (!g_startup_shed_done) {
                int cap = g_prebuffer_bytes + (int)(bps * g_startup_live_ms / 1000);
                cap = (cap / frame) * frame;
                if (avail > cap + LATENCY_TRIM_MIN_EXCESS) {
                    int shed = avail - cap;
                    shed = (shed / frame) * frame;
                    int avail_before = avail;
                    rd = ring_drop_front_bytes(rd, shed, &avail);
                    fprintf(stderr,
                            "[tascam_usb] startup_shed: dropped %d bytes (avail %d → %d, cap=%d live_ms=%d)\n",
                            shed, avail_before, avail, cap, g_startup_live_ms);
                }
                g_startup_shed_done = 1;
            }

            int slack = (int)(bps * g_trim_slack_ms / 1000);
            if (slack < frame * 8) slack = frame * 8;
            if (g_steady_latency_trim) {
                int steady_headroom = (int)(bps * g_steady_headroom_ms / 1000);
                steady_headroom = (steady_headroom / frame) * frame;
                int hi = g_prebuffer_bytes + slack + steady_headroom;
                int hi_cap = RING_SIZE - RING_AVAIL_HEADROOM_BYTES;
                if (hi > hi_cap) hi = hi_cap;
                int excess = avail - hi;
                if (excess >= LATENCY_TRIM_MIN_EXCESS) {
                    double nowm = mono_seconds();
                    if (nowm - g_last_steady_trim_mono < LATENCY_TRIM_COOLDOWN_SEC &&
                        excess < LATENCY_TRIM_COOLDOWN_OVERRUN_BYTES) {
                        /* Cooldown: parallel isoch completions were stacking trims. */
                    } else {
                        int skip = excess;
                        int max_skip = (int)(bps * LATENCY_TRIM_MAX_SKIP_MS / 1000);
                        max_skip = (max_skip / frame) * frame;
                        if (max_skip < frame * 16) max_skip = frame * 16;
                        if (skip > max_skip) skip = max_skip;
                        skip = (skip / frame) * frame;
                        if (skip >= frame) {
                            int avail_before = avail;
                            rd = ring_drop_front_bytes(rd, skip, &avail);
                            g_latency_trims++;
                            g_last_steady_trim_mono = nowm;
                            g_latency_trim_log_batch++;
                            if (nowm - g_last_lt_log_mono >= LATENCY_TRIM_LOG_MIN_SEC) {
                                char tsb[32];
                                time_t wall = time(NULL);
                                strftime(tsb, sizeof(tsb), "%Y-%m-%d %H:%M:%S", localtime(&wall));
                                fprintf(stderr,
                                        "[tascam_usb][glitch] %s latency_trim skipped_bytes=%d avail_before=%d avail_after=%d hi=%d (max_skip_ms=%d) "
                                        "batched_trims=%d\n",
                                        tsb, skip, avail_before, avail, hi, LATENCY_TRIM_MAX_SKIP_MS,
                                        g_latency_trim_log_batch);
                                g_last_lt_log_mono = nowm;
                                g_latency_trim_log_batch = 0;
                            }
                        }
                    }
                }
            } else {
                /* Steady trim off: shed only when ring holds far more than PANIC extra ms. */
                int panic_hi = g_prebuffer_bytes + slack +
                               (int)(bps * LATENCY_PANIC_RING_EXTRA_MS / 1000);
                panic_hi = (panic_hi / frame) * frame;
                int hi_cap = RING_SIZE - RING_AVAIL_HEADROOM_BYTES;
                if (panic_hi > hi_cap) panic_hi = hi_cap;
                int excess_p = avail - panic_hi;
                if (excess_p >= LATENCY_TRIM_MIN_EXCESS * 4) {
                    double nowm = mono_seconds();
                    int skip = excess_p;
                    int max_skip = (int)(bps * LATENCY_PANIC_MAX_SKIP_MS / 1000);
                    max_skip = (max_skip / frame) * frame;
                    if (max_skip < frame * 16) max_skip = frame * 16;
                    if (skip > max_skip) skip = max_skip;
                    skip = (skip / frame) * frame;
                    if (skip >= frame) {
                        int avail_before = avail;
                        rd = ring_drop_front_bytes(rd, skip, &avail);
                        g_latency_trims++;
                        if (nowm - g_last_lt_log_mono >= 0.5) {
                            fprintf(stderr,
                                    "[tascam_usb][glitch] panic_shed steady_trim=off skipped_bytes=%d "
                                    "avail %d→%d panic_hi=%d\n",
                                    skip, avail_before, avail, panic_hi);
                            g_last_lt_log_mono = nowm;
                        }
                    }
                }
            }
        }
    }

    if (avail < n_bytes) {
        g_underruns++;
        {
            static double last_ur_log = -1.0;
            double nowm = mono_seconds();
            if (last_ur_log < 0.0 || nowm - last_ur_log >= 0.4) {
                last_ur_log = nowm;
                char tsb[32];
                time_t wall = time(NULL);
                strftime(tsb, sizeof(tsb), "%Y-%m-%d %H:%M:%S", localtime(&wall));
                fprintf(stderr,
                        "[tascam_usb][glitch] %s underrun total=%d ring_avail=%d need=%d\n",
                        tsb, g_underruns, avail, n_bytes);
            }
        }
        if (g_last_stdin_n == n_bytes && n_bytes <= MAX_ISO_AUDIO_BYTES && n_bytes > 0)
            memcpy(buf, g_last_stdin, (size_t)n_bytes);
        else
            memset(buf, 0, n_bytes);
        return n_bytes;
    }

    if (__atomic_load_n(&g_proactive_blend_arm, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&g_proactive_blend_arm, 0, __ATOMIC_RELEASE);
        arm_pcm_crossfade(g_proactive_blend_frames_config);
    }

    for (int i = 0; i < n_bytes; i++)
        buf[i] = g_ring[(rd + i) & RING_MASK];
    __atomic_store_n(&g_ring_rd, (rd + n_bytes) & RING_MASK, __ATOMIC_RELEASE);

    {
        int frame = pcm_frame_bytes();
        if (g_proactive_blend_frames_left > 0 && g_proactive_blend_anchor_valid && n_bytes >= frame) {
            int max_f = n_bytes / frame;
            for (int fi = 0; fi < max_f && g_proactive_blend_frames_left > 0; fi++) {
                int k = g_proactive_blend_total_frames - g_proactive_blend_frames_left;
                double u = (double)(k + 1) / (double)g_proactive_blend_total_frames;
                double t = smootherstep01(u);
                double wa = 1.0 - t;
                double wb = t;
                uint8_t *dst = buf + fi * frame;
                for (int c = 0; c < g_channels; c++) {
                    int32_t an = s24le_load_i32(g_proactive_blend_anchor + c * PCM_BYTES_PER_FRAME);
                    int32_t nw = s24le_load_i32(dst + c * PCM_BYTES_PER_FRAME);
                    double o = (double)an * wa + (double)nw * wb;
                    s24le_store_i32(dst + c * PCM_BYTES_PER_FRAME, double_to_s24_blend(o));
                }
                g_proactive_blend_frames_left--;
            }
            if (g_proactive_blend_frames_left <= 0)
                g_proactive_blend_anchor_valid = 0;
        }
        if (n_bytes >= frame) {
            if (g_last_frame_blend_valid) {
                memcpy(g_prev_frame_blend, g_last_frame_blend, (size_t)frame);
                g_prev_frame_blend_valid = 1;
            }
            memcpy(g_last_frame_blend, buf + n_bytes - frame, (size_t)frame);
            g_last_frame_blend_valid = 1;
        }
    }

    if (n_bytes <= MAX_ISO_AUDIO_BYTES) {
        memcpy(g_last_stdin, buf, (size_t)n_bytes);
        g_last_stdin_n = n_bytes;
    }
    return n_bytes;
}

static void resync(void);
static void submit(Xfer *x);

static void log_iso_frame_glitch_maybe(Xfer *x, IOReturn first_bad, UInt16 brq, UInt16 bac)
{
    static double last_if_log = -1.0;
    double nowm = mono_seconds();
    if (last_if_log >= 0.0 && nowm - last_if_log < 0.25)
        return;
    last_if_log = nowm;
    char tsb[32];
    time_t wall = time(NULL);
    strftime(tsb, sizeof(tsb), "%Y-%m-%d %H:%M:%S", localtime(&wall));
    fprintf(stderr,
            "[tascam_usb][glitch] %s isoch_frame_issue xfer=%d first_fr_ior=0x%x req=%u act=%u "
            "cumulative_iso_frame_xfers=%d (resync — can sound robotic if periodic)\n",
            tsb, x->idx, (unsigned)first_bad, (unsigned)brq, (unsigned)bac, g_iso_frame_glitch);
}

static void on_complete(void *ref, IOReturn result, void *arg0)
{
    (void)arg0;
    Xfer *x = (Xfer *)ref;
    g_done++;
    if (result != kIOReturnSuccess) {
        g_errs++;
        /* Stale start_frame vs USB bus causes kIOReturnIsoTooOld / xfers that never
         * hit the device cleanly — realign like submit()'s 0xe00002ee retry path. */
        resync();
        static double last_xfer_err_log = -1.0;
        double nowm = mono_seconds();
        IOReturn fr0 = kIOReturnSuccess;
        if (x->frames && ISOC_FRAMES > 0) fr0 = x->frames[0].frStatus;
        if (last_xfer_err_log < 0.0 || nowm - last_xfer_err_log >= 0.25) {
            last_xfer_err_log = nowm;
            char tsb[32];
            time_t wall = time(NULL);
            strftime(tsb, sizeof(tsb), "%Y-%m-%d %H:%M:%S", localtime(&wall));
            fprintf(stderr,
                    "[tascam_usb][glitch] %s isoch_complete_err xfer=%d ior=0x%x fr0.status=0x%x "
                    "total_errs=%d (resync g_next_frame)\n",
                    tsb, x->idx, (unsigned)result, (unsigned)fr0, g_errs);
        }
    } else if (x->frames) {
        /* Apple: inspect frStatus/frActCount at completion — overall success can still
         * carry short writes; those are inaudible to our counters but audible on monitors. */
        int bad_xfer = 0;
        IOReturn first_bad = kIOReturnSuccess;
        UInt16 brq = 0, bac = 0;
        for (int i = 0; i < ISOC_FRAMES; i++) {
            if (x->frames[i].frStatus != kIOReturnSuccess) {
                bad_xfer = 1;
                if (first_bad == kIOReturnSuccess) first_bad = x->frames[i].frStatus;
            }
            if (x->frames[i].frActCount < x->frames[i].frReqCount) {
                bad_xfer = 1;
                brq = x->frames[i].frReqCount;
                bac = x->frames[i].frActCount;
                if (first_bad == kIOReturnSuccess) first_bad = x->frames[i].frStatus;
            }
        }
        if (bad_xfer) {
            g_iso_frame_glitch++;
            resync();
            log_iso_frame_glitch_maybe(x, first_bad, brq, bac);
        }
    }
    if (g_running) submit(x);
}

static void resync(void)
{
    UInt64 f = 0;
    AbsoluteTime t;
    (*g_iface)->GetBusFrameNumber(g_iface, &f, &t);
    g_next_frame = f + 50;
}

static void submit(Xfer *x)
{
    int pkt = FRAMES_PER_PKT * pcm_frame_bytes();
    int total = ISOC_FRAMES * FRAMES_PER_PKT;

    if (g_test_tone)
        fill_tone(x->audio, total);
    else
        fill_stdin(x->audio, total * pcm_frame_bytes());

    for (int i = 0; i < ISOC_FRAMES; i++) {
        x->frames[i].frStatus = 0;
        x->frames[i].frReqCount = pkt;
        x->frames[i].frActCount = 0;
        x->frames[i].frTimeStamp.hi = 0;
        x->frames[i].frTimeStamp.lo = 0;
    }

    x->start_frame = g_next_frame;
    g_next_frame += 1;

    kern_return_t kr = (*g_iface)->LowLatencyWriteIsochPipeAsync(
        g_iface, g_pipe_out, x->audio, x->start_frame,
        ISOC_FRAMES, 1, x->frames, on_complete, x);

    if (kr == (kern_return_t)0xe00002ee) {
        resync();
        x->start_frame = g_next_frame;
        g_next_frame += 1;
        kr = (*g_iface)->LowLatencyWriteIsochPipeAsync(
            g_iface, g_pipe_out, x->audio, x->start_frame,
            ISOC_FRAMES, 1, x->frames, on_complete, x);
        if (kr == kIOReturnSuccess) {
            g_isoc_stale_start_retries++;
            {
                static double last_stale_ok_log = -1.0;
                double tm = mono_seconds();
                if (last_stale_ok_log < 0.0 || tm - last_stale_ok_log >= 3.0) {
                    last_stale_ok_log = tm;
                    fprintf(stderr,
                            "[tascam_usb][glitch] isoch stale start_frame → resubmit ok "
                            "(stale_start_retries=%d; can sound like a short dropout)\n",
                            g_isoc_stale_start_retries);
                }
            }
            g_sent++;
            return;
        }
    }

    if (kr == kIOReturnSuccess) g_sent++;
    else {
        g_errs++;
        static double last_sub_err_log = -1.0;
        double nowm = mono_seconds();
        if (last_sub_err_log < 0.0 || nowm - last_sub_err_log >= 0.25) {
            last_sub_err_log = nowm;
            char tsb[32];
            time_t wall = time(NULL);
            strftime(tsb, sizeof(tsb), "%Y-%m-%d %H:%M:%S", localtime(&wall));
            fprintf(stderr,
                    "[tascam_usb][glitch] %s isoch_submit_err xfer=%d kr=0x%x total_errs=%d\n",
                    tsb, x->idx, (unsigned)kr, g_errs);
        }
    }
}

static IOUSBDeviceInterface300 **open_device(void)
{
    CFMutableDictionaryRef match = IOServiceMatching(kIOUSBDeviceClassName);
    int32_t vid = VID, pid = PID;
    CFNumberRef vr = CFNumberCreate(NULL, kCFNumberSInt32Type, &vid);
    CFNumberRef pr = CFNumberCreate(NULL, kCFNumberSInt32Type, &pid);
    CFDictionarySetValue(match, CFSTR(kUSBVendorID), vr);
    CFDictionarySetValue(match, CFSTR(kUSBProductID), pr);
    CFRelease(vr); CFRelease(pr);

    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, match);
    if (!svc) return NULL;

    IOCFPlugInInterface **plug = NULL;
    SInt32 score;
    IOCreatePlugInInterfaceForService(svc, kIOUSBDeviceUserClientTypeID,
                                       kIOCFPlugInInterfaceID, &plug, &score);
    IOObjectRelease(svc);
    if (!plug) return NULL;

    IOUSBDeviceInterface300 **dev = NULL;
    (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID300),
                            (LPVOID *)&dev);
    (*plug)->Release(plug);
    return dev;
}

static IOUSBInterfaceInterface300 **open_interface(IOUSBDeviceInterface300 **dev, int idx)
{
    IOUSBFindInterfaceRequest req = {
        kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare,
        kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare
    };
    io_iterator_t iter;
    (*dev)->CreateInterfaceIterator(dev, &req, &iter);

    io_service_t svc;
    int n = 0;
    IOUSBInterfaceInterface300 **iface = NULL;
    while ((svc = IOIteratorNext(iter))) {
        if (n == idx) {
            IOCFPlugInInterface **plug = NULL;
            SInt32 score;
            IOCreatePlugInInterfaceForService(svc, kIOUSBInterfaceUserClientTypeID,
                                               kIOCFPlugInInterfaceID, &plug, &score);
            if (plug) {
                (*plug)->QueryInterface(plug,
                    CFUUIDGetUUIDBytes(kIOUSBInterfaceInterfaceID300),
                    (LPVOID *)&iface);
                (*plug)->Release(plug);
            }
        }
        IOObjectRelease(svc);
        n++;
    }
    IOObjectRelease(iter);
    return iface;
}

static int find_isoc_out_pipe(IOUSBInterfaceInterface300 **iface)
{
    UInt8 n;
    (*iface)->GetNumEndpoints(iface, &n);
    for (UInt8 i = 1; i <= n; i++) {
        UInt8 dir, num, tt, interval;
        UInt16 maxPkt;
        (*iface)->GetPipeProperties(iface, i, &dir, &num, &tt, &maxPkt, &interval);
        if (dir == kUSBOut && tt == kUSBIsoc) return i;
    }
    return -1;
}

static void send_vendor(IOUSBDeviceInterface300 **dev, uint8_t req,
                         uint8_t rt, uint16_t val, uint16_t idx,
                         void *data, uint16_t len)
{
    IOUSBDevRequest r = { rt, req, val, idx, len, data, 0 };
    (*dev)->DeviceRequest(dev, &r);
}

static void parse_usb_env(void)
{
    const char *pb = getenv("TASCAM_USB_PREBUFFER_KB");
    if (pb && pb[0]) {
        int kb = atoi(pb);
        if (kb >= 8 && kb <= 256) g_prebuffer_bytes = kb * 1024;
    }
    const char *tg = getenv("TASCAM_USB_TRIM_GRACE_SEC");
    if (tg && tg[0]) {
        char *end = NULL;
        double v = strtod(tg, &end);
        if (end != tg && v >= 0.15 && v <= 6.0) g_trim_grace_sec = v;
    }
    const char *sl = getenv("TASCAM_USB_STARTUP_LIVE_MS");
    if (sl && sl[0]) {
        int ms = atoi(sl);
        if (ms >= 40 && ms <= 400) g_startup_live_ms = ms;
    }
    const char *tr = getenv("TASCAM_USB_STEADY_TRIM");
    if (tr && tr[0]) {
        if (tr[0] == '0' && tr[1] == '\0') g_steady_latency_trim = 0;
        else if (!strcasecmp(tr, "off") || !strcasecmp(tr, "no") || !strcasecmp(tr, "false"))
            g_steady_latency_trim = 0;
    }
    const char *tsm = getenv("TASCAM_USB_TRIM_SLACK_MS");
    if (tsm && tsm[0]) {
        int ms = atoi(tsm);
        if (ms >= 12 && ms <= 80) g_trim_slack_ms = ms;
    }
    const char *shm = getenv("TASCAM_USB_STEADY_HEADROOM_MS");
    if (shm && shm[0]) {
        int ms = atoi(shm);
        if (ms >= 40 && ms <= 500) g_steady_headroom_ms = ms;
    }
    g_proactive_resync_sec = 17.0;
    const char *prs = getenv("TASCAM_USB_PROACTIVE_RESYNC_SEC");
    if (prs && prs[0]) {
        char *endp = NULL;
        double v = strtod(prs, &endp);
        if (endp != prs && v >= 0.0 && v <= 600.0) g_proactive_resync_sec = v;
    }
    g_proactive_blend_frames_config = 4800;
    const char *prb = getenv("TASCAM_USB_PROACTIVE_BLEND_FRAMES");
    if (prb && prb[0]) {
        int b = atoi(prb);
        if (b >= 0 && b <= 32768) g_proactive_blend_frames_config = b;
    }
}

int main(int argc, char *argv[])
{
    g_test_tone = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--test-tone") == 0) {
            g_test_tone = 1;
            if (i + 1 < argc) g_tone_vol = atof(argv[++i]);
        } else if (strcmp(argv[i], "--stereo-stdin") == 0) {
            g_stereo_stdin = 1;
        } else if (g_channels == 2 && atoi(argv[i]) > 0 && atoi(argv[i]) <= 8) {
            g_channels = atoi(argv[i]);
        } else if (atoi(argv[i]) >= 44100) {
            g_rate = atoi(argv[i]);
        }
    }
    if (!g_stereo_stdin) {
        const char *es = getenv("TASCAM_USB_STEREO_STDIN");
        if (es && es[0] == '1' && es[1] == '\0') g_stereo_stdin = 1;
    }
    if (g_stereo_stdin && g_channels != 4) {
        fprintf(stderr, "tascam_usb: --stereo-stdin requires 4 channel USB mode\n");
        return 1;
    }

    parse_usb_env();

    signal(SIGINT, on_signal);
    signal(SIGPIPE, on_signal);

    fprintf(stderr, "TASCAM US-1800: %dch %dHz S24_3LE",
            g_channels, g_rate);
    if (g_test_tone)
        fprintf(stderr, " (test tone 440Hz vol=%.1f%%)", g_tone_vol * 100);
    if (g_stereo_stdin) fprintf(stderr, " (stdin stereo→quad in driver)");
    fprintf(stderr, "\n");
    if (!g_steady_latency_trim)
        fprintf(stderr, "tascam_usb: TASCAM_USB_STEADY_TRIM=0 (steady latency_trim disabled)\n");
    if (!g_test_tone && g_proactive_resync_sec > 0.0)
        fprintf(stderr,
                "tascam_usb: proactive isoch resync every %.1fs + S24 blend %d frm (~%.1f ms @ %d Hz; "
                "PROACTIVE_BLEND_FRAMES=0 off; PROACTIVE_RESYNC_SEC=0 disables)\n",
                g_proactive_resync_sec, g_proactive_blend_frames_config,
                (g_rate > 0 ? (double)g_proactive_blend_frames_config * 1000.0 / (double)g_rate : 0.0),
                g_rate);

    IOUSBDeviceInterface300 **dev = open_device();
    if (!dev) { fprintf(stderr, "Device not found\n"); return 1; }

    (*dev)->USBDeviceOpen(dev);
    (*dev)->SetConfiguration(dev, 1);

    IOUSBInterfaceInterface300 **if0 = open_interface(dev, 0);
    IOUSBInterfaceInterface300 **if1 = open_interface(dev, 1);
    if (!if0 || !if1) { fprintf(stderr, "Interfaces not found\n"); return 1; }

    (*if0)->USBInterfaceOpen(if0);
    (*if1)->USBInterfaceOpen(if1);
    g_iface = if0;

    /* Init: firmware read */
    uint8_t fw[2] = {0};
    send_vendor(dev, 0x56, 0xC0, 0, 0, fw, 2);
    fprintf(stderr, "Firmware: %d.%d\n", fw[1], fw[0]);

    /* Set alternate interfaces */
    (*if0)->SetAlternateInterface(if0, 1);
    (*if1)->SetAlternateInterface(if1, 1);

    g_pipe_out = find_isoc_out_pipe(if0);
    if (g_pipe_out < 0) { fprintf(stderr, "No isoc OUT pipe\n"); goto done; }

    /* Set sample rate */
    uint8_t freq[3] = {
        (g_rate >> 0) & 0xFF, (g_rate >> 8) & 0xFF, (g_rate >> 16) & 0xFF
    };
    send_vendor(dev, 0x01, 0x22, 0x0100, 0x83, freq, 3);
    send_vendor(dev, 0x01, 0x22, 0x0100, 0x02, freq, 3);

    usleep(50000);

    /* DMA channel config (matching driver's setAJDMAInputChannels for 18 inputs) */
    uint8_t reg = 0;
    send_vendor(dev, 0x49, 0xC0, 0, 0, &reg, 1);
    uint8_t new_reg = (reg & ~0x20) | 0x10;
    send_vendor(dev, 0x49, 0x40, new_reg, 0, NULL, 0);
    fprintf(stderr, "DMA reg: 0x%02X -> 0x%02X\n", reg, new_reg);

    /* Allocate transfer buffers */
    int max_pkt = CHANNEL_CAP * PCM_BYTES_PER_FRAME * FRAMES_PER_PKT;
    UInt32 abuf_sz = ISOC_FRAMES * max_pkt;
    UInt32 fbuf_sz = ISOC_FRAMES * sizeof(IOUSBLowLatencyIsocFrame);

    for (int i = 0; i < NUM_XFERS; i++) {
        void *a = NULL, *f = NULL;
        (*g_iface)->LowLatencyCreateBuffer(g_iface, &a, abuf_sz, kUSBLowLatencyWriteBuffer);
        (*g_iface)->LowLatencyCreateBuffer(g_iface, &f, fbuf_sz, kUSBLowLatencyFrameListBuffer);
        g_xfers[i].audio = (uint8_t *)a;
        g_xfers[i].frames = (IOUSBLowLatencyIsocFrame *)f;
        g_xfers[i].idx = i;
    }

    CFRunLoopSourceRef src = NULL;
    (*g_iface)->CreateInterfaceAsyncEventSource(g_iface, &src);
    CFRunLoopAddSource(CFRunLoopGetCurrent(), src, kCFRunLoopDefaultMode);

    /* Start stdin reader thread and pre-buffer before streaming */
    if (!g_test_tone) {
        pthread_create(&g_reader_thread, NULL, reader_thread, NULL);
        fprintf(stderr, "Pre-buffering stdin...");
        int target = g_prebuffer_bytes;
        if (target > (RING_SIZE / 2)) target = RING_SIZE / 2;
        for (int w = 0; w < 400 && g_running && ring_avail() < target; w++)
            usleep(5000);
        fprintf(stderr, " %d bytes ready\n", ring_avail());
    }

    /* Start streaming */
    resync();
    for (int i = 0; i < NUM_XFERS; i++) submit(&g_xfers[i]);
    fprintf(stderr, "Streaming...\n");
    if (!g_test_tone) {
        g_iso_stream_start_mono = mono_seconds();
        g_startup_shed_done = 0;
        g_last_proactive_resync_mono = mono_seconds();
    }

    pthread_t ringlog_thread;
    int ringlog_started = 0;
    if (!g_test_tone) {
        const char *rl = getenv("TASCAM_USB_RING_LOG_SEC");
        if (rl && rl[0]) {
            char *end = NULL;
            double v = strtod(rl, &end);
            if (end != rl && v >= 2.0 && v <= 120.0) g_ring_log_interval_sec = v;
        }
        if (g_ring_log_interval_sec > 0.0 &&
            pthread_create(&ringlog_thread, NULL, ring_log_thread, NULL) == 0)
            ringlog_started = 1;
    }

    time_t t0 = time(NULL);
    while (g_running) {
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.005, false);
        if (!g_test_tone && g_proactive_resync_sec > 0.0) {
            double mn = mono_seconds();
            if (mn - g_last_proactive_resync_mono >= g_proactive_resync_sec) {
                g_last_proactive_resync_mono = mn;
                /* Arm crossfade before resync so the next isoch fill bridges pre-jump output. */
                if (g_proactive_blend_frames_config > 0)
                    __atomic_store_n(&g_proactive_blend_arm, 1, __ATOMIC_RELEASE);
                resync();
                g_proactive_resync_count++;
                if (g_proactive_resync_count <= 3 || g_proactive_resync_count % 20 == 0)
                    fprintf(stderr, "[tascam_usb] proactive_resync #%d\n", g_proactive_resync_count);
            }
        }
        if (g_test_tone && difftime(time(NULL), t0) >= 10.0) break;
    }
    g_running = 0;

    for (int i = 0; i < 5; i++)
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.05, false);

    if (ringlog_started)
        pthread_join(ringlog_thread, NULL);
    if (!g_test_tone)
        pthread_join(g_reader_thread, NULL);

    fprintf(stderr,
            "[tascam_usb] session end: sent=%d done=%d isoch_failures=%d stale_start_retries=%d "
            "proactive_resyncs=%d underruns=%d latency_trims=%d iso_frame_glitch_xfers=%d\n",
            g_sent, g_done, g_errs, g_isoc_stale_start_retries, g_proactive_resync_count,
            g_underruns, g_latency_trims, g_iso_frame_glitch);

    CFRunLoopRemoveSource(CFRunLoopGetCurrent(), src, kCFRunLoopDefaultMode);
    CFRelease(src);

    for (int i = 0; i < NUM_XFERS; i++) {
        if (g_xfers[i].audio) (*g_iface)->LowLatencyDestroyBuffer(g_iface, g_xfers[i].audio);
        if (g_xfers[i].frames) (*g_iface)->LowLatencyDestroyBuffer(g_iface, g_xfers[i].frames);
    }

done:
    if (if0) { (*if0)->USBInterfaceClose(if0); (*if0)->Release(if0); }
    if (if1) { (*if1)->USBInterfaceClose(if1); (*if1)->Release(if1); }
    (*dev)->USBDeviceClose(dev);
    (*dev)->Release(dev);
    return 0;
}

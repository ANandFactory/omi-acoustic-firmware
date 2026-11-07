/*
 * Acoustic Test — microphone quality validation via Opus→BLE streaming.
 *
 * Shell commands:
 *   acoustic capture <seconds>  — mic → Opus → BLE stream to host
 *   acoustic noisefloor         — ambient noise RMS (no stimulus needed)
 *   acoustic tone <freq>        — on-device Goertzel SNR at target frequency
 *   acoustic rms                — raw mic RMS (100ms capture, no Opus)
 *
 * The host plays reference audio, this firmware captures and streams.
 * Host-side analysis (SNR, THD, xcorr, coherence) happens in Python.
 * This avoids the UART bottleneck — BLE at 2M PHY delivers full-rate audio.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/audio/dmic.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <hal/nrf_ficr.h>

#include "opus.h"

LOG_MODULE_REGISTER(acoustic_test, CONFIG_LOG_DEFAULT_LEVEL);

/* ---- Audio constants (matching production) ---- */

#define SAMPLE_RATE         16000
#define SAMPLE_BITS         16
#define CHANNELS            1  /* mono PDM — single mic, left channel only */
#define OPUS_FRAME_SAMPLES  320
#define OPUS_MAX_BYTES      160
#define OPUS_BITRATE        32000
#define OPUS_COMPLEXITY     0
#define OPUS_ENCODER_SIZE   7180

#define MIC_CAPTURE_MS      100
#define MIC_BLOCK_SIZE      (sizeof(int16_t) * (SAMPLE_RATE / 10))
#define MIC_BLOCK_COUNT     4
#define MIC_MONO_SAMPLES    (SAMPLE_RATE / 10)  /* 1600 samples per 100ms */
#define BLE_HEADER_SIZE     3

/* ---- Device handles ---- */

static const struct device *const dmic_dev = DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});

K_MEM_SLAB_DEFINE_STATIC(mic_slab, MIC_BLOCK_SIZE, MIC_BLOCK_COUNT, 4);

static int16_t mono_buf[MIC_MONO_SAMPLES];

/* ---- Opus encoder ---- */

#define CANARY_SIZE 64
#define CANARY_PATTERN 0xDEADBEEF

__ALIGN(4)
static uint8_t opus_encoder_mem[OPUS_ENCODER_SIZE + CANARY_SIZE];
static OpusEncoder *const opus_enc = (OpusEncoder *)opus_encoder_mem;
static bool opus_ready;

static void canary_init(void)
{
    uint32_t *c = (uint32_t *)&opus_encoder_mem[OPUS_ENCODER_SIZE];
    for (int i = 0; i < CANARY_SIZE / 4; i++) c[i] = CANARY_PATTERN;
}

static int opus_init_encoder(void)
{
    if (opus_ready) return 0;
    if (opus_encoder_get_size(1) != OPUS_ENCODER_SIZE) return -EINVAL;

    int err = opus_encoder_init(opus_enc, SAMPLE_RATE, 1,
                                OPUS_APPLICATION_RESTRICTED_LOWDELAY);
    if (err != OPUS_OK) return -EIO;

    opus_encoder_ctl(opus_enc, OPUS_SET_BITRATE(OPUS_BITRATE));
    opus_encoder_ctl(opus_enc, OPUS_SET_VBR(1));
    opus_encoder_ctl(opus_enc, OPUS_SET_VBR_CONSTRAINT(0));
    opus_encoder_ctl(opus_enc, OPUS_SET_COMPLEXITY(OPUS_COMPLEXITY));
    opus_encoder_ctl(opus_enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    opus_encoder_ctl(opus_enc, OPUS_SET_LSB_DEPTH(16));
    opus_encoder_ctl(opus_enc, OPUS_SET_DTX(0));
    opus_encoder_ctl(opus_enc, OPUS_SET_INBAND_FEC(0));
    opus_encoder_ctl(opus_enc, OPUS_SET_PACKET_LOSS_PERC(0));

    canary_init();
    opus_ready = true;
    return 0;
}

/* ---- BLE audio service (same UUIDs as production for host compatibility) ---- */

static struct bt_uuid_128 audio_svc_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10000, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));
static struct bt_uuid_128 audio_data_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10001, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));
static struct bt_uuid_128 audio_codec_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10002, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));

static bool ble_subscribed;
static struct bt_conn *ble_conn;

static ssize_t audio_read(struct bt_conn *conn,
                          const struct bt_gatt_attr *attr,
                          void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, NULL, 0);
}

static uint8_t codec_id = 21; /* Opus */

static ssize_t codec_read(struct bt_conn *conn,
                          const struct bt_gatt_attr *attr,
                          void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             &codec_id, sizeof(codec_id));
}

static void audio_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ble_subscribed = (value == BT_GATT_CCC_NOTIFY);
}

static struct bt_gatt_attr audio_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(&audio_svc_uuid),
    BT_GATT_CHARACTERISTIC(&audio_data_uuid.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           audio_read, NULL, NULL),
    BT_GATT_CCC(audio_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(&audio_codec_uuid.uuid,
                           BT_GATT_CHRC_READ,
                           BT_GATT_PERM_READ,
                           codec_read, NULL, NULL),
};

static struct bt_gatt_service audio_service = BT_GATT_SERVICE(audio_attrs);
static bool service_registered;

static void conn_cb(struct bt_conn *conn, uint8_t err)
{
    if (err == 0) ble_conn = bt_conn_ref(conn);
}

static const struct bt_data acoustic_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void disconn_cb(struct bt_conn *conn, uint8_t reason)
{
    ble_subscribed = false;
    if (ble_conn) { bt_conn_unref(ble_conn); ble_conn = NULL; }
    bt_le_adv_start(BT_LE_ADV_CONN, acoustic_ad, ARRAY_SIZE(acoustic_ad), NULL, 0);
}

BT_CONN_CB_DEFINE(acoustic_conn_cbs) = {
    .connected = conn_cb,
    .disconnected = disconn_cb,
};

int acoustic_ble_init(void)
{
    int err = bt_enable(NULL);
    if (err && err != -EALREADY) return err;

    if (!service_registered) {
        err = bt_gatt_service_register(&audio_service);
        if (err) return err;
        service_registered = true;
    }
    return 0;
}

static int ble_send_opus(const uint8_t *data, uint16_t len, uint16_t *pkt_id)
{
    if (!ble_conn || !ble_subscribed) return -ENOTCONN;

    uint8_t pkt[BLE_HEADER_SIZE + OPUS_MAX_BYTES];
    uint16_t id = (*pkt_id)++;
    pkt[0] = id & 0xFF;
    pkt[1] = (id >> 8) & 0xFF;
    pkt[2] = 0;
    memcpy(pkt + BLE_HEADER_SIZE, data, len);

    struct bt_gatt_notify_params params = {
        .attr = &audio_attrs[1],
        .data = pkt,
        .len = BLE_HEADER_SIZE + len,
    };

    for (int retry = 0; retry < 5; retry++) {
        int err = bt_gatt_notify_cb(ble_conn, &params);
        if (err != -ENOMEM && err != -EAGAIN) return err;
        k_msleep(2);
    }
    return -ENOMEM;
}

/* ---- Mic helpers ---- */

static void mic_on(void)
{
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 1);
    gpio_pin_configure_dt(&mic_wake, GPIO_INPUT);
    gpio_pin_configure_dt(&mic_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_en, 1);
}

static void mic_off(void)
{
    gpio_pin_set(mic_en.port, mic_en.pin, 0);
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 0);
}

static int mic_configure(void)
{
    if (!device_is_ready(dmic_dev)) return -ENODEV;

    mic_on();
    k_msleep(10);

    struct pcm_stream_cfg stream = {
        .pcm_rate = SAMPLE_RATE,
        .pcm_width = SAMPLE_BITS,
        .block_size = MIC_BLOCK_SIZE,
        .mem_slab = &mic_slab,
    };
    struct dmic_cfg cfg = {
        .io = { .min_pdm_clk_freq = 1000000, .max_pdm_clk_freq = 3500000,
                .min_pdm_clk_dc = 40, .max_pdm_clk_dc = 60 },
        .streams = &stream,
        .channel = { .req_num_streams = 1, .req_num_chan = 1 },
    };
    cfg.channel.req_chan_map_lo =
        dmic_build_channel_map(0, 0, PDM_CHAN_LEFT);

    int ret = dmic_configure(dmic_dev, &cfg);
    if (ret < 0) { mic_off(); return ret; }

    ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_START);
    if (ret < 0) { mic_off(); return ret; }

    /* Discard first 3 blocks (mic settling) */
    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic_dev, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) k_mem_slab_free(&mic_slab, discard);
    }
    return 0;
}

static void mic_stop(void)
{
    dmic_trigger(dmic_dev, DMIC_TRIGGER_STOP);
    for (int d = 0; d < MIC_BLOCK_COUNT; d++) {
        void *drain = NULL;
        uint32_t dsz = 0;
        if (dmic_read(dmic_dev, 0, &drain, &dsz, 10) < 0 || !drain) break;
        k_mem_slab_free(&mic_slab, drain);
    }
    mic_off();
}

/* ---- Worker thread (Opus needs large stack) ---- */

#define WORKER_STACK_SIZE 40960
K_THREAD_STACK_DEFINE(worker_stack, WORKER_STACK_SIZE);
static struct k_thread worker_thread;
static K_SEM_DEFINE(work_sem, 0, 1);
static K_SEM_DEFINE(done_sem, 0, 1);

typedef void (*work_fn_t)(void);
static work_fn_t pending_fn;
static int work_seconds;

/* Results shared between worker and shell */
static struct {
    int frames;
    int send_ok;
    int send_err;
    int batches;
    uint32_t elapsed_ms;
} capture_result;

static void worker_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    while (1) {
        k_sem_take(&work_sem, K_FOREVER);
        if (pending_fn) pending_fn();
        k_sem_give(&done_sem);
    }
}

static bool worker_started;

static void ensure_worker(void)
{
    if (worker_started) return;
    k_thread_create(&worker_thread, worker_stack, WORKER_STACK_SIZE,
                    worker_entry, NULL, NULL, NULL,
                    K_PRIO_COOP(7), 0, K_NO_WAIT);
    k_thread_name_set(&worker_thread, "acoustic_worker");
    worker_started = true;
}

static void dispatch(work_fn_t fn, int seconds)
{
    ensure_worker();
    work_seconds = seconds;
    memset(&capture_result, 0, sizeof(capture_result));
    pending_fn = fn;
    k_sem_give(&work_sem);
    k_sem_take(&done_sem, K_FOREVER);
}

/* ---- acoustic capture: mic → Opus → BLE ---- */

#define BATCH_SIZE 2
#define OPUS_FRAMES_PER_BLOCK (MIC_MONO_SAMPLES / OPUS_FRAME_SAMPLES)

static void do_capture_to_ble(void)
{
    int err = opus_init_encoder();
    if (err) {
        printk("Opus init failed (%d)\n", err);
        return;
    }

    err = mic_configure();
    if (err) {
        printk("Mic configure failed (%d)\n", err);
        return;
    }

    int total_batches = (work_seconds * 10 + BATCH_SIZE - 1) / BATCH_SIZE;
    uint16_t pkt_id = 0;
    uint32_t start_ms = k_uptime_get_32();
    uint8_t opus_out[OPUS_MAX_BYTES];

    printk("ACOUSTIC_CAPTURE_START|%d|%d\n", work_seconds, total_batches);

    for (int b = 0; b < total_batches; b++) {
        /* Batch capture: drain BATCH_SIZE blocks rapidly */
        void *blocks[BATCH_SIZE] = {0};
        uint32_t sizes[BATCH_SIZE] = {0};
        int got = 0;

        for (int i = 0; i < BATCH_SIZE; i++) {
            err = dmic_read(dmic_dev, 0, &blocks[i], &sizes[i], 2000);
            if (err < 0 || !blocks[i]) break;
            got++;
        }

        /* Process captured blocks (encode + BLE send) */
        for (int i = 0; i < got; i++) {
            int16_t *mono = (int16_t *)blocks[i];

            for (int f = 0; f < OPUS_FRAMES_PER_BLOCK; f++) {
                int16_t *frame_ptr = &mono[f * OPUS_FRAME_SAMPLES];
                int enc_bytes = opus_encode(opus_enc, frame_ptr,
                                           OPUS_FRAME_SAMPLES,
                                           opus_out, OPUS_MAX_BYTES);
                if (enc_bytes <= 0) continue;

                capture_result.frames++;
                err = ble_send_opus(opus_out, enc_bytes, &pkt_id);
                if (err == 0) {
                    capture_result.send_ok++;
                } else {
                    capture_result.send_err++;
                }
            }
            k_mem_slab_free(&mic_slab, blocks[i]);
        }
        capture_result.batches++;
    }

    mic_stop();
    capture_result.elapsed_ms = k_uptime_get_32() - start_ms;

    printk("ACOUSTIC_CAPTURE_END|frames=%d|sent=%d|errors=%d|elapsed=%ums\n",
           capture_result.frames, capture_result.send_ok,
           capture_result.send_err, capture_result.elapsed_ms);
}

/* ---- acoustic noisefloor: RMS check without stimulus ---- */

static int do_noisefloor(const struct shell *sh)
{
    int64_t start = k_uptime_get();
    int err = mic_configure();
    if (err) {
        shell_print(sh, "RESULT|acoustic_noisefloor|F|0|50|2000|rms|%lld|mic_err=%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    void *buf = NULL;
    uint32_t sz = 0;
    err = dmic_read(dmic_dev, 0, &buf, &sz, 2000);
    if (err < 0 || !buf) {
        mic_stop();
        shell_print(sh, "RESULT|acoustic_noisefloor|F|0|50|2000|rms|%lld|read_err=%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    int16_t *samples = (int16_t *)buf;
    int n = sz / sizeof(int16_t);
    mic_stop();

    /* Compute RMS */
    int64_t sum_sq = 0;
    for (int i = 0; i < n; i++) {
        sum_sq += (int64_t)samples[i] * samples[i];
    }
    uint32_t rms = (uint32_t)sqrt((double)sum_sq / n);
    k_mem_slab_free(&mic_slab, buf);
    int64_t dur = k_uptime_get() - start;

    /* Noisefloor: RMS should be low (50-2000) in a quiet environment.
     * < 50 = dead mic, > 2000 = excessive noise/feedback */
    const char *v = (rms >= 50 && rms <= 2000) ? "P" : "F";
    shell_print(sh, "RESULT|acoustic_noisefloor|%s|%u|50|2000|rms|%lld|ambient",
                v, rms, dur);
    return (rms >= 50 && rms <= 2000) ? 0 : -1;
}

/* ---- acoustic tone: on-device Goertzel SNR at target frequency ---- */

static int do_tone_test(const struct shell *sh, int freq_hz)
{
    int64_t start = k_uptime_get();
    int err = mic_configure();
    if (err) {
        shell_print(sh, "RESULT|acoustic_tone_%d|F|0|3|60|dB|%lld|mic_err=%d",
                    freq_hz, k_uptime_get() - start, err);
        return -1;
    }

    /* Capture 500ms (5 blocks) for better frequency resolution */
    static int16_t capture[MIC_MONO_SAMPLES * 5];
    int total_samples = 0;

    for (int b = 0; b < 5; b++) {
        void *buf = NULL;
        uint32_t sz = 0;
        err = dmic_read(dmic_dev, 0, &buf, &sz, 2000);
        if (err < 0 || !buf) break;
        int16_t *samples = (int16_t *)buf;
        int n = sz / sizeof(int16_t);
        if (n > MIC_MONO_SAMPLES) n = MIC_MONO_SAMPLES;
        memcpy(&capture[b * MIC_MONO_SAMPLES], samples, n * sizeof(int16_t));
        k_mem_slab_free(&mic_slab, buf);
        total_samples += n;
    }
    mic_stop();

    if (total_samples < MIC_MONO_SAMPLES) {
        shell_print(sh, "RESULT|acoustic_tone_%d|F|0|3|60|dB|%lld|no_samples",
                    freq_hz, k_uptime_get() - start);
        return -1;
    }

    /* Goertzel algorithm for target frequency (matches FCT acst_goertzel) */
    double k = (double)freq_hz * total_samples / SAMPLE_RATE;
    double w = 2.0 * 3.14159265358979 * k / total_samples;
    double coeff = 2.0 * cos(w);
    double s0 = 0, s1 = 0, s2 = 0;
    double total_power = 0;

    for (int i = 0; i < total_samples; i++) {
        double x = (double)capture[i];
        total_power += x * x;
        s0 = x + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }

    double raw_power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    double signal_amp = sqrt(raw_power) / (total_samples / 2.0);
    double total_rms = sqrt(total_power / total_samples);
    double signal_rms = signal_amp / 1.414;
    double noise_rms_sq = total_rms * total_rms - signal_rms * signal_rms;
    double noise_rms = (noise_rms_sq > 0) ? sqrt(noise_rms_sq) : 1.0;
    int snr_db = (noise_rms > 0) ? (int)(20.0 * log10(signal_rms / noise_rms)) : 0;
    int64_t dur = k_uptime_get() - start;

    const char *v = (snr_db >= 3) ? "P" : "F";
    shell_print(sh, "RESULT|acoustic_tone_%d|%s|%d|3|60|dB|%lld|amp=%d_rms=%d",
                freq_hz, v, snr_db, dur,
                (int)signal_amp, (int)total_rms);
    return (snr_db >= 3) ? 0 : -1;
}

/* ---- acoustic rms: raw mic RMS without Opus ---- */

static int do_rms_test(const struct shell *sh)
{
    int64_t start = k_uptime_get();
    int err = mic_configure();
    if (err) {
        shell_print(sh, "RESULT|acoustic_rms|F|0|100|20000|rms|%lld|mic_err=%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    void *buf = NULL;
    uint32_t sz = 0;
    err = dmic_read(dmic_dev, 0, &buf, &sz, 2000);
    if (err < 0 || !buf) {
        mic_stop();
        shell_print(sh, "RESULT|acoustic_rms|F|0|100|20000|rms|%lld|read_err=%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    int16_t *samples = (int16_t *)buf;
    int n = sz / sizeof(int16_t);
    mic_stop();

    int64_t sum_sq = 0;
    for (int i = 0; i < n; i++) {
        sum_sq += (int64_t)samples[i] * samples[i];
    }
    uint32_t rms = (uint32_t)sqrt((double)sum_sq / n);
    k_mem_slab_free(&mic_slab, buf);
    int64_t dur = k_uptime_get() - start;

    /* RMS 100-20000: mic is alive and receiving audio.
     * < 100 = dead mic or muted, > 20000 = clipping or feedback */
    const char *v = (rms >= 100 && rms <= 20000) ? "P" : "F";
    shell_print(sh, "RESULT|acoustic_rms|%s|%u|100|20000|rms|%lld|",
                v, rms, dur);
    return (rms >= 100 && rms <= 20000) ? 0 : -1;
}

/* ---- Shell commands ---- */

static int cmd_acoustic(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 2) {
        shell_print(sh, "Usage: acoustic <capture|noisefloor|tone|rms> [args]");
        return -EINVAL;
    }

    if (strcmp(argv[1], "capture") == 0) {
        int seconds = (argc > 2) ? atoi(argv[2]) : 5;
        if (seconds < 1 || seconds > 30) {
            shell_print(sh, "Seconds must be 1-30");
            return -EINVAL;
        }
        if (!ble_conn || !ble_subscribed) {
            shell_print(sh, "ERROR: BLE not connected or not subscribed");
            shell_print(sh, "Connect host and subscribe to audio characteristic first");
            return -ENOTCONN;
        }
        dispatch(do_capture_to_ble, seconds);
        int expected = seconds * 50; /* 50 frames/sec at 16kHz/320 */
        int pct = capture_result.frames * 100 / (expected ? expected : 1);
        const char *v = (pct >= 95 && capture_result.send_err == 0) ? "P" : "F";
        shell_print(sh, "RESULT|acoustic_capture|%s|%d|%d|%d|frames|%u|"
                    "sent=%d_err=%d_pct=%d",
                    v, capture_result.frames, (int)(expected * 0.95), expected,
                    capture_result.elapsed_ms,
                    capture_result.send_ok, capture_result.send_err, pct);
        return 0;
    }

    if (strcmp(argv[1], "noisefloor") == 0) {
        return do_noisefloor(sh);
    }

    if (strcmp(argv[1], "tone") == 0) {
        int freq = (argc > 2) ? atoi(argv[2]) : 1000;
        return do_tone_test(sh, freq);
    }

    if (strcmp(argv[1], "rms") == 0) {
        return do_rms_test(sh);
    }

    shell_print(sh, "Unknown: %s (use capture|noisefloor|tone|rms)", argv[1]);
    return -EINVAL;
}

SHELL_CMD_REGISTER(acoustic, NULL,
    "Acoustic test [capture <s>|noisefloor|tone <hz>|rms]", cmd_acoustic);

/*
 * gauge_input.c - where the value of the gauge comes from (see gauge_input.h)
 * ===========================================================================
 *
 * Sensor source
 *   Nothing is computed here: value and fault come from adc_sensor, and the
 *   ends of the ring are the lowest and highest value of its calibration table.
 *
 * CAN source
 *   gauge_input_on_frame() is called by the CAN task for every frame. When
 *   the ID matches, the raw number is taken from the data bytes (decode_raw),
 *   converted with factor and offset, and stored with the time it arrived.
 *   gauge_input_read() then reports GAUGE_IN_NO_SIGNAL if that time is older
 *   than the timeout.
 *
 * Bit numbering (the one of the DBC files)
 *   Bit n is bit (n % 8) of data byte (n / 8): bit 0 is the least significant
 *   bit of byte 0, bit 7 its most significant bit, bit 8 the least
 *   significant bit of byte 1, and so on.
 *     Intel     the start bit is the least significant bit of the signal; the
 *               following bits go up: 0, 1, 2 ... 7, 8, 9 ...
 *     Motorola  the start bit is the most significant bit of the signal; the
 *               following bits go down inside a byte and then continue from
 *               the most significant bit of the next byte: 7 ... 0, 15 ... 8.
 *   Example, a 16-bit value in bytes 4 and 5:
 *     Intel     start bit 32 (byte 4 is the low byte)
 *     Motorola  start bit 39 (byte 4 is the high byte)
 *
 * Saved settings (NVS namespace "input")
 *   "src" source, "id" CAN ID, "ext" extended flag, "lay" layout (start bit,
 *   length, flags in one 32-bit word), "fac" / "off" factor and offset (bits
 *   of the float, NVS has no float type), "tmo" timeout, "rmin" / "rmax" ring.
 */

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "adc_sensor.h"
#include "gauge_input.h"

static const char *TAG = "gauge_input";

#define NVS_NS        "input"
#define ID_STD_MAX    0x7FFu          // highest 11-bit identifier
#define ID_EXT_MAX    0x1FFFFFFFu     // highest 29-bit identifier

/* ---------- State ---------- */

// Every value below is shared between the CAN task and the LVGL task:
// each access goes through s_mux.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// Settings
static gauge_src_t        s_source     = GAUGE_IN_DEF_SOURCE;
static uint32_t           s_can_id     = 0;
static bool               s_can_ext    = false;
static gauge_can_layout_t s_layout     = { .start_bit = 0, .length = 8, .motorola = false, .is_signed = false };
static float              s_factor     = GAUGE_IN_DEF_FACTOR;
static float              s_offset     = GAUGE_IN_DEF_OFFSET;
static int                s_timeout_ms = GAUGE_IN_DEF_TIMEOUT_MS;
static int                s_ring_min   = GAUGE_IN_DEF_RING_MIN;
static int                s_ring_max   = GAUGE_IN_DEF_RING_MAX;

// Last value received on the CAN bus
static bool    s_can_have    = false;  // a frame with the chosen ID has arrived
static int     s_can_value   = 0;      // its value, tenths of the unit
static int64_t s_can_time_ms = 0;      // when it arrived; at start-up, when the wait began

// Peaks since power on
static bool s_peak_have = false;
static int  s_peak_min  = 0;
static int  s_peak_max  = 0;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// Starts a new wait for the CAN signal: the timeout counts from now, so after
// a change of ID the gauge waits before showing "no signal".
static void restart_wait(void)
{
    s_can_have    = false;
    s_can_time_ms = now_ms();
}

/* ---------- Decoding of the CAN signal ---------- */

// Takes the raw number of the signal from the data bytes, following the DBC
// bit numbering (see the top of this file). Returns false if the signal does
// not fit in the bytes of this frame (frame shorter than expected).
static bool decode_raw(const uint8_t *data, int dlc, gauge_can_layout_t l, uint32_t *raw)
{
    const int bits = dlc * 8;          // bits really present in the frame
    uint32_t  r    = 0;
    int       bit  = l.start_bit;

    for (int i = 0; i < l.length; i++) {
        if (bit < 0 || bit >= bits)
            return false;
        uint32_t b = (data[bit / 8] >> (bit % 8)) & 1u;

        if (l.motorola) {
            // From the most significant bit down: shift left, add the new bit.
            r = (r << 1) | b;
            // Next bit: one lower in the same byte, or the top bit of the next byte.
            bit = (bit % 8 == 0) ? bit + 15 : bit - 1;
        } else {
            // From the least significant bit up: the new bit goes to position i.
            r |= b << i;
            bit++;
        }
    }
    *raw = r;
    return true;
}

// Raw number to value in tenths of the unit: raw x factor + offset, rounded.
// A signed raw number is first extended to 32 bits (two's complement).
static int raw_to_x10(uint32_t raw, gauge_can_layout_t l, float factor, float offset)
{
    float x;
    if (l.is_signed) {
        int32_t v = (int32_t)raw;
        if (l.length < 32 && (raw & (1u << (l.length - 1))))
            v = (int32_t)(raw | ~((1u << l.length) - 1u));   // negative: fill the high bits with 1
        x = (float)v;
    } else {
        x = (float)raw;
    }

    float v10 = (x * factor + offset) * 10.0f;
    if (v10 >  2000000000.0f) v10 =  2000000000.0f;         // keeps the int conversion safe
    if (v10 < -2000000000.0f) v10 = -2000000000.0f;
    return (int)lroundf(v10);
}

// See gauge_input.h. Called for every frame of the bus, so the common case
// (not our frame) returns after a couple of comparisons.
void gauge_input_on_frame(const twai_message_t *m)
{
    if (s_source != GAUGE_SRC_CAN || m->rtr)
        return;

    portENTER_CRITICAL(&s_mux);
    bool               match = (m->identifier == s_can_id) && ((bool)m->extd == s_can_ext);
    gauge_can_layout_t l     = s_layout;
    float              f     = s_factor;
    float              o     = s_offset;
    portEXIT_CRITICAL(&s_mux);
    if (!match)
        return;

    uint32_t raw;
    if (!decode_raw(m->data, m->data_length_code, l, &raw))
        return;                        // frame too short for the signal: ignored
    int v = raw_to_x10(raw, l, f, o);

    portENTER_CRITICAL(&s_mux);
    s_can_value   = v;
    s_can_have    = true;
    s_can_time_ms = now_ms();
    portEXIT_CRITICAL(&s_mux);
}

/* ---------- Value ---------- */

// See gauge_input.h.
gauge_in_state_t gauge_input_read(int *value_x10)
{
    if (s_source == GAUGE_SRC_SENSOR) {
        if (adc_sensor_get_fault() != ADC_FAULT_NONE)
            return GAUGE_IN_SENSOR_FAULT;
        int v = adc_sensor_get_value_x10();           // -1 until the first valid reading
        if (v < 0)
            return GAUGE_IN_WAIT;
        if (value_x10) *value_x10 = v;
        return GAUGE_IN_OK;
    }

    portENTER_CRITICAL(&s_mux);
    bool    have = s_can_have;
    int     v    = s_can_value;
    int64_t age  = now_ms() - s_can_time_ms;
    int     tmo  = s_timeout_ms;
    portEXIT_CRITICAL(&s_mux);

    if (age > tmo)
        return GAUGE_IN_NO_SIGNAL;                    // nothing for too long (or never)
    if (!have)
        return GAUGE_IN_WAIT;                         // still inside the first wait
    if (value_x10) *value_x10 = v;
    return GAUGE_IN_OK;
}

// Lowest and highest value of the calibration table: the ends of the ring
// for the sensor source.
static void table_range(int *lo, int *hi)
{
    int n = adc_sensor_get_table_n();

    *lo = 0;
    *hi = 0;
    for (int i = 0; i < n; i++) {
        int mv, v;
        if (!adc_sensor_get_point(i, &mv, &v))
            continue;
        if (i == 0 || v < *lo) *lo = v;
        if (i == 0 || v > *hi) *hi = v;
    }
}

// See gauge_input.h.
void gauge_input_get_range(int *lo_x10, int *hi_x10)
{
    if (s_source == GAUGE_SRC_SENSOR) {
        table_range(lo_x10, hi_x10);
        return;
    }
    gauge_input_get_ring(lo_x10, hi_x10);
}

/* ---------- Peaks ---------- */

void gauge_input_track_peaks(void)
{
    int v;
    if (gauge_input_read(&v) != GAUGE_IN_OK)
        return;                                       // a fault never becomes a peak

    portENTER_CRITICAL(&s_mux);
    if (!s_peak_have) {
        s_peak_min  = v;
        s_peak_max  = v;
        s_peak_have = true;
    } else {
        if (v < s_peak_min) s_peak_min = v;
        if (v > s_peak_max) s_peak_max = v;
    }
    portEXIT_CRITICAL(&s_mux);
}

bool gauge_input_get_peaks(int *min_x10, int *max_x10)
{
    portENTER_CRITICAL(&s_mux);
    bool have = s_peak_have;
    if (min_x10) *min_x10 = s_peak_min;
    if (max_x10) *max_x10 = s_peak_max;
    portEXIT_CRITICAL(&s_mux);
    return have;
}

void gauge_input_reset_peaks(void)
{
    portENTER_CRITICAL(&s_mux);
    s_peak_have = false;
    portEXIT_CRITICAL(&s_mux);
}

/* ---------- Settings ---------- */

// Every set function checks the value first: a value out of range is refused
// with ESP_ERR_INVALID_ARG and the value in use does not change.

gauge_src_t gauge_input_get_source(void) { return s_source; }

// Changing the source also forgets the peaks: they belong to the old value.
esp_err_t gauge_input_set_source(int src)
{
    if (src != GAUGE_SRC_SENSOR && src != GAUGE_SRC_CAN)
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    if ((gauge_src_t)src != s_source) {
        s_source    = (gauge_src_t)src;
        s_peak_have = false;
        restart_wait();
    }
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

void gauge_input_get_can_id(uint32_t *id, bool *extended)
{
    portENTER_CRITICAL(&s_mux);
    if (id)       *id       = s_can_id;
    if (extended) *extended = s_can_ext;
    portEXIT_CRITICAL(&s_mux);
}

// 11-bit IDs go up to 0x7FF, 29-bit IDs up to 0x1FFFFFFF.
esp_err_t gauge_input_set_can_id(uint32_t id, bool extended)
{
    if (id > (extended ? ID_EXT_MAX : ID_STD_MAX))
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    if (id != s_can_id || extended != s_can_ext) {
        s_can_id    = id;
        s_can_ext   = extended;
        s_peak_have = false;
        restart_wait();
    }
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

gauge_can_layout_t gauge_input_get_layout(void)
{
    portENTER_CRITICAL(&s_mux);
    gauge_can_layout_t l = s_layout;
    portEXIT_CRITICAL(&s_mux);
    return l;
}

// Start bit 0..63 and length 1..32. Whether the signal really fits in the
// frame depends on its byte order and on the length of the frame, so it is
// checked when a frame arrives (decode_raw), not here.
esp_err_t gauge_input_set_layout(gauge_can_layout_t l)
{
    if (l.start_bit > 63 || l.length < 1 || l.length > 32)
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    s_layout = l;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

float gauge_input_get_factor(void)
{
    portENTER_CRITICAL(&s_mux);
    float f = s_factor;
    portEXIT_CRITICAL(&s_mux);
    return f;
}

esp_err_t gauge_input_set_factor(float f)
{
    if (!isfinite(f) || f == 0.0f)
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    s_factor = f;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

float gauge_input_get_offset(void)
{
    portENTER_CRITICAL(&s_mux);
    float o = s_offset;
    portEXIT_CRITICAL(&s_mux);
    return o;
}

esp_err_t gauge_input_set_offset(float o)
{
    if (!isfinite(o))
        return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_mux);
    s_offset = o;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

int gauge_input_get_timeout_ms(void) { return s_timeout_ms; }

esp_err_t gauge_input_set_timeout_ms(int ms)
{
    if (ms < GAUGE_IN_TIMEOUT_MIN_MS || ms > GAUGE_IN_TIMEOUT_MAX_MS)
        return ESP_ERR_INVALID_ARG;
    s_timeout_ms = ms;
    return ESP_OK;
}

void gauge_input_get_ring(int *min_x10, int *max_x10)
{
    portENTER_CRITICAL(&s_mux);
    if (min_x10) *min_x10 = s_ring_min;
    if (max_x10) *max_x10 = s_ring_max;
    portEXIT_CRITICAL(&s_mux);
}

void gauge_input_set_ring_min(int min_x10)
{
    portENTER_CRITICAL(&s_mux);
    s_ring_min = min_x10;
    portEXIT_CRITICAL(&s_mux);
}

void gauge_input_set_ring_max(int max_x10)
{
    portENTER_CRITICAL(&s_mux);
    s_ring_max = max_x10;
    portEXIT_CRITICAL(&s_mux);
}

/* ---------- Permanent memory (NVS) ---------- */

// Layout in one 32-bit word: start bit, length, flags (bit 0 Motorola, bit 1 signed).
static uint32_t pack_layout(gauge_can_layout_t l)
{
    return (uint32_t)l.start_bit | ((uint32_t)l.length << 8) |
           ((uint32_t)(l.motorola ? 1 : 0) << 16) | ((uint32_t)(l.is_signed ? 1 : 0) << 17);
}

static gauge_can_layout_t unpack_layout(uint32_t w)
{
    gauge_can_layout_t l = {
        .start_bit = (uint8_t)(w & 0xFF),
        .length    = (uint8_t)((w >> 8) & 0xFF),
        .motorola  = (w >> 16) & 1u,
        .is_signed = (w >> 17) & 1u,
    };
    return l;
}

// The bits of a float in a 32-bit word, and back (NVS has no float type).
static uint32_t float_bits(float f)   { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static float    bits_float(uint32_t u) { float f;   memcpy(&f, &u, sizeof f); return f; }

// Reads the saved values. Anything missing or not valid leaves the default.
static void load_settings(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK)
        return;                                   // nothing saved yet: defaults

    uint8_t  u8  = 0;
    uint32_t u32 = 0;
    int32_t  i32 = 0;

    if (nvs_get_u8(h, "src", &u8) == ESP_OK)
        gauge_input_set_source(u8);
    if (nvs_get_u32(h, "id", &u32) == ESP_OK) {
        uint8_t ext = 0;
        nvs_get_u8(h, "ext", &ext);
        gauge_input_set_can_id(u32, ext != 0);
    }
    if (nvs_get_u32(h, "lay", &u32) == ESP_OK)
        gauge_input_set_layout(unpack_layout(u32));
    if (nvs_get_u32(h, "fac", &u32) == ESP_OK)
        gauge_input_set_factor(bits_float(u32));
    if (nvs_get_u32(h, "off", &u32) == ESP_OK)
        gauge_input_set_offset(bits_float(u32));
    if (nvs_get_i32(h, "tmo", &i32) == ESP_OK)
        gauge_input_set_timeout_ms(i32);
    if (nvs_get_i32(h, "rmin", &i32) == ESP_OK)
        gauge_input_set_ring_min(i32);
    if (nvs_get_i32(h, "rmax", &i32) == ESP_OK)
        gauge_input_set_ring_max(i32);
    nvs_close(h);

    ESP_LOGI(TAG, "Loaded: source %s, ID 0x%lX%s, start bit %u, %u bits, %s, %s",
             s_source == GAUGE_SRC_CAN ? "CAN" : "sensor",
             (unsigned long)s_can_id, s_can_ext ? " (29-bit)" : "",
             s_layout.start_bit, s_layout.length,
             s_layout.motorola ? "Motorola" : "Intel",
             s_layout.is_signed ? "signed" : "unsigned");
}

// Starts the NVS (if not started yet) and loads the saved values.
esp_err_t gauge_input_start(void)
{
    // The NVS may be already started by another module: calling it twice is harmless.
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        e = nvs_flash_init();
    }
    if (e != ESP_OK)
        return e;
    restart_wait();
    load_settings();
    return ESP_OK;
}

// Writes all the settings in use in the permanent memory (PARAM_SAVE).
esp_err_t gauge_input_save(void)
{
    // Copy first, so the NVS is written outside the critical section.
    portENTER_CRITICAL(&s_mux);
    uint8_t  src  = (uint8_t)s_source;
    uint32_t id   = s_can_id;
    uint8_t  ext  = s_can_ext ? 1 : 0;
    uint32_t lay  = pack_layout(s_layout);
    uint32_t fac  = float_bits(s_factor);
    uint32_t off  = float_bits(s_offset);
    int32_t  tmo  = s_timeout_ms;
    int32_t  rmin = s_ring_min;
    int32_t  rmax = s_ring_max;
    portEXIT_CRITICAL(&s_mux);

    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (e != ESP_OK)
        return e;
    e = nvs_set_u8(h, "src", src);
    if (e == ESP_OK) e = nvs_set_u32(h, "id", id);
    if (e == ESP_OK) e = nvs_set_u8(h, "ext", ext);
    if (e == ESP_OK) e = nvs_set_u32(h, "lay", lay);
    if (e == ESP_OK) e = nvs_set_u32(h, "fac", fac);
    if (e == ESP_OK) e = nvs_set_u32(h, "off", off);
    if (e == ESP_OK) e = nvs_set_i32(h, "tmo", tmo);
    if (e == ESP_OK) e = nvs_set_i32(h, "rmin", rmin);
    if (e == ESP_OK) e = nvs_set_i32(h, "rmax", rmax);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}

// Factory values (PARAM_RESET): back to the 0-5 V sensor, and everything
// saved in this namespace is erased.
esp_err_t gauge_input_reset_defaults(void)
{
    gauge_can_layout_t l = { .start_bit = 0, .length = 8, .motorola = false, .is_signed = false };

    gauge_input_set_source(GAUGE_IN_DEF_SOURCE);
    gauge_input_set_can_id(0, false);
    gauge_input_set_layout(l);
    gauge_input_set_factor(GAUGE_IN_DEF_FACTOR);
    gauge_input_set_offset(GAUGE_IN_DEF_OFFSET);
    gauge_input_set_timeout_ms(GAUGE_IN_DEF_TIMEOUT_MS);
    gauge_input_set_ring_min(GAUGE_IN_DEF_RING_MIN);
    gauge_input_set_ring_max(GAUGE_IN_DEF_RING_MAX);
    gauge_input_reset_peaks();

    nvs_handle_t h;
    esp_err_t e = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (e != ESP_OK)
        return e;
    e = nvs_erase_all(h);                         // only this namespace
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}
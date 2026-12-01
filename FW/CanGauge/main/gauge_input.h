#pragma once
/*
 * gauge_input.h - where the value of the gauge comes from
 * =======================================================
 *
 * The gauge can take its value from two sources, chosen from BusWrench:
 *
 *   GAUGE_SRC_SENSOR   the 0-5 V input of the board, converted by the
 *                      calibration table of adc_sensor (the default)
 *   GAUGE_SRC_CAN      a signal inside a CAN frame sent by another device
 *                      (an ECU, a PDM, another gauge ...)
 *
 * The rest of the firmware (display, alarms, sensor frame) does not care about
 * the source: it calls gauge_input_read() and gets a value in tenths of the
 * unit, plus a state that tells if the value can be trusted.
 *
 * CAN signal
 *   The signal is described like in a DBC file, so the numbers can be copied
 *   from the DBC or from the manual of the device that sends it:
 *
 *     ID          11-bit (standard) or 29-bit (extended) identifier
 *     start bit   0..63, bit numbering of the DBC:
 *                   Intel    = position of the least significant bit
 *                   Motorola = position of the most significant bit
 *     length      1..32 bits
 *     byte order  Intel (little endian) or Motorola (big endian)
 *     signed      the raw number is two's complement
 *     factor      value = raw x factor + offset
 *     offset
 *
 *   If no frame with that ID arrives for "timeout" ms the state becomes
 *   GAUGE_IN_NO_SIGNAL and the display shows it like a sensor fault.
 *
 * Scale of the ring
 *   With the sensor source the 0 % and the 100 % of the ring are the lowest
 *   and highest value of the calibration table. A CAN signal has no table, so
 *   the two ends of the ring are set from BusWrench (ring min / ring max).
 *
 * Peak memory
 *   The lowest and highest valid value since power on are kept in RAM (they
 *   are not saved). gauge_input_track_peaks() updates them; BusWrench reads
 *   and resets them, the display can show one of the two (see gauge_cfg.h).
 *
 * Threads
 *   gauge_input_on_frame() runs in the CAN task, gauge_input_read() in the
 *   CAN task and in the LVGL task: all the shared values are protected by a
 *   short critical section.
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/twai.h"

typedef enum {
    GAUGE_SRC_SENSOR = 0,           // 0-5 V input with the calibration table
    GAUGE_SRC_CAN    = 1,           // signal inside a CAN frame
} gauge_src_t;

typedef enum {
    GAUGE_IN_OK = 0,                // valid value
    GAUGE_IN_WAIT,                  // no value yet after power on
    GAUGE_IN_SENSOR_FAULT,          // 0-5 V input out of its limits (wire cut, short)
    GAUGE_IN_NO_SIGNAL,             // CAN frame not received within the timeout
} gauge_in_state_t;

/* Layout of the CAN signal: how the raw number is taken from the 8 data bytes. */
typedef struct {
    uint8_t start_bit;              // 0..63, DBC numbering (see above)
    uint8_t length;                 // 1..32 bits
    bool    motorola;               // true = big endian, false = Intel / little endian
    bool    is_signed;              // true = two's complement
} gauge_can_layout_t;

/* Factory values */
#define GAUGE_IN_DEF_SOURCE      GAUGE_SRC_SENSOR
#define GAUGE_IN_DEF_TIMEOUT_MS  500
#define GAUGE_IN_TIMEOUT_MIN_MS  50
#define GAUGE_IN_TIMEOUT_MAX_MS  10000
#define GAUGE_IN_DEF_RING_MIN    0         // tenths of the unit
#define GAUGE_IN_DEF_RING_MAX    1000      // tenths of the unit (100.0)
#define GAUGE_IN_DEF_FACTOR      1.0f
#define GAUGE_IN_DEF_OFFSET      0.0f

// Loads the saved settings (the factory values stay if nothing is saved).
esp_err_t gauge_input_start(void);

/* ---- Value ---- */

// Current value in tenths of the unit, written in *value_x10 only when the
// state is GAUGE_IN_OK. The value may be negative (e.g. -20.0 °C).
gauge_in_state_t gauge_input_read(int *value_x10);

// Values of the 0 % and of the 100 % of the ring, tenths of the unit.
void gauge_input_get_range(int *lo_x10, int *hi_x10);

// Called by the CAN task for every frame received: if it is the frame of the
// chosen signal, the value is decoded and stored. Very cheap for the others.
void gauge_input_on_frame(const twai_message_t *m);

/* ---- Peak memory (since power on, not saved) ---- */

// Updates the lowest and highest value with the current value, if valid.
// Called by the CAN task at every sensor frame.
void gauge_input_track_peaks(void);

// Lowest and highest value since power on (or since the last reset).
// false if there is no valid value yet.
bool gauge_input_get_peaks(int *min_x10, int *max_x10);

// Forgets the peaks: they start again from the next valid value.
void gauge_input_reset_peaks(void);

/* ---- Settings: they take effect at once, but they are NOT saved ---- */

gauge_src_t gauge_input_get_source(void);
esp_err_t   gauge_input_set_source(int src);

// CAN ID; "extended" = 29-bit identifier.
void      gauge_input_get_can_id(uint32_t *id, bool *extended);
esp_err_t gauge_input_set_can_id(uint32_t id, bool extended);

gauge_can_layout_t gauge_input_get_layout(void);
esp_err_t          gauge_input_set_layout(gauge_can_layout_t l);

float     gauge_input_get_factor(void);
esp_err_t gauge_input_set_factor(float f);      // refused if 0, NaN or infinite
float     gauge_input_get_offset(void);
esp_err_t gauge_input_set_offset(float o);      // refused if NaN or infinite

int       gauge_input_get_timeout_ms(void);
esp_err_t gauge_input_set_timeout_ms(int ms);   // GAUGE_IN_TIMEOUT_MIN_MS..MAX_MS

// Ends of the ring for the CAN source, tenths of the unit: "min" is the value
// of the empty ring, "max" the value of the full ring. They are set one at a
// time and are not checked against each other: if max is below min the ring
// simply fills the other way (useful e.g. for a vacuum gauge); if they are
// equal the ring stays empty.
void gauge_input_get_ring(int *min_x10, int *max_x10);
void gauge_input_set_ring_min(int min_x10);
void gauge_input_set_ring_max(int max_x10);

/* ---- Permanent memory (NVS) ---- */

esp_err_t gauge_input_save(void);               // writes the settings in use (PARAM_SAVE)
esp_err_t gauge_input_reset_defaults(void);     // factory values, erases the saved ones (PARAM_RESET)
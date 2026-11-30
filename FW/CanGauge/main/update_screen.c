/*
 * update_screen.c - firmware update shown on the display (see update_screen.h)
 * ============================================================================
 *
 * Layout (round panel 360 x 360, everything centered)
 *   arc            progress, along the border like the ring of the gauge
 *   title          UPDATING / VERIFYING / UPDATE OK / UPDATE FAILED
 *   info           node and running firmware version
 *   big number     percentage of the file written to flash
 *   line 1         KB received of the total, or the reason of a failure
 *   line 2         speed and time left, or what happens next
 *   footer         partition being written
 *
 * Backlight
 *   While the layer is visible the backlight is at UPD_BRIGHTNESS, so the
 *   update is easy to follow whatever brightness the user has chosen. When the
 *   layer is hidden again (after a failure) the brightness of gauge_cfg comes
 *   back. Changing the brightness from BusWrench is refused during an update
 *   (parameters answer BUSY), so nothing else moves the backlight meanwhile.
 *
 * Threads
 *   screen_tick() runs in an LVGL timer, inside the LVGL task, so it may change
 *   LVGL objects without taking the LVGL lock. It reads the state of the update
 *   with can_node_get_update(), which is safe from any task.
 */

#include <stdio.h>
#include <string.h>
#include "lvgl.h"
#include "esp_timer.h"
#include "esp_app_desc.h"       // version of the running firmware
#include "ST77916.h"            // Set_Backlight()
#include "gauge_cfg.h"          // brightness chosen by the user
#include "can_node.h"
#include "update_screen.h"

/* ---------- Look ---------- */

#define TICK_MS        100        // refresh period of the screen
#define FAIL_SHOW_MS   4000       // time the failure stays on the screen
#define UPD_BRIGHTNESS 100        // backlight during the update, percent

#define ARC_SIZE       336        // outer diameter of the arc, px (same as the gauge ring)
#define ARC_WIDTH      16         // thickness of the arc, px
#define ARC_RANGE      1000       // arc value for 100 % (0.1 % steps, smooth movement)

#define COL_BG         0x000000   // background of the layer
#define COL_TRACK      0x1E262B   // part of the arc not filled yet
#define COL_BLUE       0x1E7BFF   // receiving, verifying
#define COL_GREEN      0x2EE08A   // update accepted
#define COL_RED        0xFF4D4D   // update failed
#define COL_TEXT       0xFFFFFF   // big number
#define COL_TEXT_2     0xC9D3D8   // lines under the number
#define COL_TEXT_3     0x7E8C99   // info and footer
#define BIG_WIDTH      200        // width of the percentage label, px ("100%" fits)
/* ---------- Objects ---------- */

static lv_obj_t *s_layer;         // full screen layer above the gauge
static lv_obj_t *s_arc;
static lv_obj_t *s_title;
static lv_obj_t *s_info;
static lv_obj_t *s_big;
static lv_obj_t *s_line1;
static lv_obj_t *s_line2;
static lv_obj_t *s_footer;
static bool      s_visible = false;

/* ---------- Helpers ---------- */

// Milliseconds since boot (same clock as can_node.c).
static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// Sets a text only when it changes, so LVGL redraws only what is new.
static void set_text(lv_obj_t *lbl, const char *txt)
{
    if (strcmp(lv_label_get_text(lbl), txt) != 0)
        lv_label_set_text(lbl, txt);
}

// Creates a centered label with a font and a color, "dy" pixels from the center.
static lv_obj_t *make_label(const lv_font_t *font, uint32_t color, int dy)
{
    lv_obj_t *l = lv_label_create(s_layer);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(l, "");
    lv_obj_align(l, LV_ALIGN_CENTER, 0, dy);
    return l;
}

// Color of the filled part of the arc and of the title.
static void set_accent(uint32_t color)
{
    lv_obj_set_style_arc_color(s_arc, lv_color_hex(color), LV_PART_INDICATOR);
    lv_obj_set_style_text_color(s_title, lv_color_hex(color), 0);
}

// Text of the reason of a failure.
static const char *error_text(can_upd_error_t e)
{
    switch (e) {
    case CAN_UPD_ERR_CANCELLED: return "CANCELLED BY PC";
    case CAN_UPD_ERR_TIMEOUT:   return "NO DATA FROM PC";
    case CAN_UPD_ERR_CHECK:     return "FILE NOT VALID";
    case CAN_UPD_ERR_FLASH:     return "FLASH ERROR";
    default:                    return "STOPPED";
    }
}

/* ---------- Refresh ---------- */

// Called every TICK_MS by the LVGL timer: shows, updates or hides the layer.
static void screen_tick(lv_timer_t *t)
{
    (void)t;
    can_upd_status_t st;
    can_node_get_update(&st);

    // The layer is visible during the update, and for FAIL_SHOW_MS after a failure.
    bool show = st.phase == CAN_UPD_RECEIVING || st.phase == CAN_UPD_VERIFYING
             || st.phase == CAN_UPD_DONE
             || (st.phase == CAN_UPD_FAILED && now_ms() - st.end_ms < FAIL_SHOW_MS);

    if (!show) {
        if (s_visible) {
            lv_obj_add_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
            Set_Backlight((uint8_t)gauge_cfg_get_brightness());   // back to the user value
            s_visible = false;
        }
        return;
    }
    if (!s_visible) {
        lv_obj_move_foreground(s_layer);                    // above the identify layer too
        lv_obj_remove_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
        Set_Backlight(UPD_BRIGHTNESS);                      // full brightness during the update
        s_visible = true;
    }

    // Progress: 0..ARC_RANGE for the arc, 0..100 for the text.
    uint32_t prog = st.total ? (uint32_t)((uint64_t)st.done * ARC_RANGE / st.total) : 0;
    if (prog > ARC_RANGE)
        prog = ARC_RANGE;
    lv_arc_set_value(s_arc, (int32_t)prog);

    // Room for the longest line: the version of the firmware alone may be up to
    // 31 characters (esp_app_desc_t), the compiler checks it.
    char buf[64];
    snprintf(buf, sizeof buf, "%lu%%", (unsigned long)(prog / 10));
    set_text(s_big, buf);

    // Node and running version, and the partition being written.
    snprintf(buf, sizeof buf, "NODE 0x%02X   v%s", st.node_id, esp_app_get_description()->version);
    set_text(s_info, buf);
    snprintf(buf, sizeof buf, "TO %s", st.part);
    set_text(s_footer, buf);

    // Speed from the start of the transfer: bytes per second.
    int64_t  end     = (st.phase == CAN_UPD_RECEIVING || st.phase == CAN_UPD_VERIFYING) ? now_ms() : st.end_ms;
    int64_t  elapsed = end - st.start_ms;
    uint32_t bps     = (elapsed > 500) ? (uint32_t)((uint64_t)st.done * 1000 / elapsed) : 0;

    switch (st.phase) {
    case CAN_UPD_RECEIVING:
        set_accent(COL_BLUE);
        set_text(s_title, "UPDATING");
        snprintf(buf, sizeof buf, "%lu / %lu KB",
                 (unsigned long)(st.done / 1024), (unsigned long)(st.total / 1024));
        set_text(s_line1, buf);
        if (bps > 0) {
            uint32_t left_s = (st.total - st.done) / bps;
            snprintf(buf, sizeof buf, "%lu.%lu KB/s   %lu s left",
                     (unsigned long)(bps / 1024), (unsigned long)(bps % 1024 * 10 / 1024),
                     (unsigned long)left_s);
            set_text(s_line2, buf);
        } else {
            set_text(s_line2, "starting...");
        }
        break;

    case CAN_UPD_VERIFYING:
        set_accent(COL_BLUE);
        set_text(s_title, "VERIFYING");
        snprintf(buf, sizeof buf, "%lu KB received", (unsigned long)(st.total / 1024));
        set_text(s_line1, buf);
        set_text(s_line2, "checking image...");
        break;

    case CAN_UPD_DONE:
        set_accent(COL_GREEN);
        set_text(s_title, "UPDATE OK");
        snprintf(buf, sizeof buf, "%lu KB in %lu s",
                 (unsigned long)(st.total / 1024), (unsigned long)(elapsed / 1000));
        set_text(s_line1, buf);
        set_text(s_line2, "restarting...");
        break;

    default:                                                // CAN_UPD_FAILED
        set_accent(COL_RED);
        set_text(s_title, "UPDATE FAILED");
        set_text(s_line1, error_text(st.error));
        set_text(s_line2, "old firmware kept");
        break;
    }
}

/* ---------- Start ---------- */

void update_screen_start(void)
{
    // Layer on lv_layer_top(): it is drawn above every screen and covers the
    // gauge completely, without changing it.
    s_layer = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_layer);
    lv_obj_set_size(s_layer, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_layer, lv_color_hex(COL_BG), 0);
    lv_obj_set_style_bg_opa(s_layer, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_layer, LV_OBJ_FLAG_HIDDEN);

    // Progress arc: a full circle starting at the top, no knob, not clickable.
    s_arc = lv_arc_create(s_layer);
    lv_obj_set_size(s_arc, ARC_SIZE, ARC_SIZE);
    lv_obj_center(s_arc);
    lv_arc_set_rotation(s_arc, 270);                        // 0 degrees at the top
    lv_arc_set_bg_angles(s_arc, 0, 360);
    lv_arc_set_range(s_arc, 0, ARC_RANGE);
    lv_arc_set_value(s_arc, 0);
    lv_obj_remove_style(s_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_arc, ARC_WIDTH, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_arc, ARC_WIDTH, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_arc, lv_color_hex(COL_TRACK), LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_arc, lv_color_hex(COL_BLUE), LV_PART_INDICATOR);

    // Texts, from the top to the bottom.
    s_title  = make_label(&lv_font_montserrat_26, COL_BLUE,   -100);
    s_info   = make_label(&lv_font_montserrat_18, COL_TEXT_3,  -66);
    s_big    = make_label(&lv_font_montserrat_48, COL_TEXT,    -12);
    // Fixed width: the digits of Montserrat have different widths, with an
    // automatic width the label would change size (and area to redraw) at
    // every new percentage. Fixed, it is always the same rectangle.
    lv_obj_set_width(s_big, BIG_WIDTH);
    lv_obj_align(s_big, LV_ALIGN_CENTER, 0, -12);
    s_line1  = make_label(&lv_font_montserrat_18, COL_TEXT_2,   38);
    s_line2  = make_label(&lv_font_montserrat_18, COL_TEXT_2,   66);
    s_footer = make_label(&lv_font_montserrat_18, COL_TEXT_3,  104);

    lv_timer_create(screen_tick, TICK_MS, NULL);
}
#pragma once

/*
 * splash_screen.h - start-up screen with the logo
 * ===============================================
 *
 * At power on a full screen layer covers the gauge: the team logo and, at the
 * bottom, firmware version, node ID and bus speed. The backlight fades in on
 * it, it stays for a moment, then it fades out and uncovers the gauge, which
 * starts with the sweep of the ring.
 *
 * The logo is an RGB565 image built into the firmware (splash_logo.c, generated
 * from IA).
 *
 * Both functions create or change LVGL objects: call them with the LVGL lock
 * taken (lvgl_port_lock).
 */

// Fade-out time of splash_screen_hide(), ms: wait this long before the sweep.
#define SPLASH_FADE_MS   400

// Creates the start-up layer, visible, above the gauge.
// Call it once, after ui_init(), before the backlight is switched on.
void splash_screen_start(void);

// Starts the fade-out of the start-up layer; the layer deletes itself at the
// end, after SPLASH_FADE_MS.
void splash_screen_hide(void);
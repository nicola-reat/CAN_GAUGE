#pragma once

/*
 * gauge_icons.h - icons the gauge can show above its name
 * ========================================================
 *
 * The icons are built into the firmware (gauge_icons.c, generated from the
 * PNG files in FW/CanGauge/icons by tools/make_gauge_icons.py). BusWrench
 * chooses one with the ICON parameter (0x0C): the value is the ID below.
 *
 *   0  fuel           5  pressure
 *   1  oil            6  battery
 *   2  coolant temp   7  turbo
 *   3  oil temp       8  brake temp
 *   4  temperature    9  engine
 *
 * They are white with transparency (ARGB8888, 64 x 64); the display paints
 * them with the alarm color through the image recolor style.
 * Icons: Material Design Icons by Pictogrammers, Apache 2.0 license.
 */

#include "lvgl.h"

#define GAUGE_ICON_COUNT  10      // keep equal to the number of PNG files in icons/

// Image of an icon. An ID out of range returns icon 0 (fuel).
const lv_image_dsc_t *gauge_icon_image(int id);
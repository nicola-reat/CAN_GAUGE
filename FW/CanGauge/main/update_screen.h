#pragma once

/*
 * update_screen.h - firmware update shown on the display
 * ======================================================
 *
 * While BusWrench sends a new firmware over CAN, a full screen layer covers
 * the gauge and shows how the update is going:
 *
 *   UPDATING       blue arc filling with the progress, percentage, bytes
 *                  received, speed and time left, node, version, partition
 *   VERIFYING      file complete, CRC and firmware image being checked
 *   UPDATE OK      green arc: the board restarts into the new firmware
 *   UPDATE FAILED  red arc and the reason (cancelled, timeout, check, flash);
 *                  after a few seconds the gauge comes back, the running
 *                  firmware is unchanged
 *
 * During the update the backlight is at full brightness; afterwards the
 * brightness set from BusWrench comes back.
 *
 * The CAN task only stores the state of the update (can_node_get_update());
 * an LVGL timer of this module reads it and redraws the screen, so the
 * update is never slowed down by the display.
 */

// Creates the update layer (hidden) and its refresh timer.
// Call it once, after ui_init(), with the LVGL lock taken (lvgl_port_lock).
void update_screen_start(void);
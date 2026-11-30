#pragma once

/*
 * can_node.h - CAN node of the CAN_GAUGE board (see can_node.c)
 */

#include <stdbool.h>
#include <stdint.h>

// Starts the CAN node: loads the node ID and the settings from the NVS,
// starts the CAN controller and creates the CAN task.
void can_node_start(void);

// True when the CAN controller is running (not bus-off) and at least one
// frame has been received since start-up. Receiving a frame also means the
// board acknowledged it on the bus, so the bus works in both directions.
bool can_node_bus_ok(void);

// Node ID and bus speed (kbit/s) in use since start-up. Valid after can_node_start().
uint8_t  can_node_get_id(void);
uint16_t can_node_get_kbps(void);

// Firmware update over CAN, as seen by the display. The CAN task only stores
// these values; the display reads them with can_node_get_update() whenever it
// wants, so drawing never slows the update down.
typedef enum {
    CAN_UPD_IDLE = 0,       // no update since start-up
    CAN_UPD_RECEIVING,      // blocks of the file are arriving
    CAN_UPD_VERIFYING,      // file complete: CRC and image are being checked
    CAN_UPD_DONE,           // new firmware accepted, the board is restarting
    CAN_UPD_FAILED          // update stopped, the running firmware is unchanged
} can_upd_phase_t;

typedef enum {
    CAN_UPD_ERR_NONE = 0,
    CAN_UPD_ERR_CANCELLED,  // stopped by the PC (ABORT, ENTER_BOOT)
    CAN_UPD_ERR_TIMEOUT,    // no frame from the PC for 10 seconds
    CAN_UPD_ERR_CHECK,      // size, CRC or firmware image not valid
    CAN_UPD_ERR_FLASH       // writing the flash failed
} can_upd_error_t;

typedef struct {
    can_upd_phase_t phase;
    can_upd_error_t error;      // reason of CAN_UPD_FAILED
    uint32_t done;              // bytes written to flash
    uint32_t total;             // size of the file announced by the PC
    int64_t  start_ms;          // time of the start of the transfer (ms since boot)
    int64_t  end_ms;            // time of the end (DONE or FAILED)
    uint8_t  node_id;           // node ID of this board
    char     part[8];           // flash partition being written ("ota_0", "ota_1")
} can_upd_status_t;

// Copies the state of the last update in "out". Safe from any task.
void can_node_get_update(can_upd_status_t *out);
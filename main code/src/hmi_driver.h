/*
 * hmi_driver.h
 * TJC/Nextion-style serial screen touch event parser.
 */

#ifndef HMI_DRIVER_H
#define HMI_DRIVER_H

#include "hal_data.h"

#define TJC_FRAME_HEADER 0x65

typedef enum {
    TJC_WAIT_HEADER,
    TJC_WAIT_PAGE,
    TJC_WAIT_ID,
    TJC_WAIT_EVENT,
    TJC_WAIT_FF1,
    TJC_WAIT_FF2,
    TJC_WAIT_FF3
} hmi_rx_state_t;

typedef struct {
    uint8_t page_id;
    uint8_t component_id;
    uint8_t event_type;  /* 0x01: press, 0x00: release */
} hmi_event_t;

void hmi_driver_init(void);
void hmi_process_byte(uint8_t byte);
void hmi_send_command(const char *cmd);

#endif /* HMI_DRIVER_H */

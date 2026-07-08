/*
 * hmi_driver.c
 * TJC/Nextion-style serial screen touch event parser on SCI0.
 */

#include "hmi_driver.h"
#include <string.h>

static hmi_rx_state_t s_hmi_state = TJC_WAIT_HEADER;
static hmi_event_t s_hmi_event = {0};

void hmi_driver_init(void) {
    s_hmi_state = TJC_WAIT_HEADER;
    memset(&s_hmi_event, 0, sizeof(s_hmi_event));
}

void hmi_send_command(const char *cmd) {
    if (cmd == NULL) {
        return;
    }

    R_SCI_UART_Write(&g_uart_openmv_ctrl, (uint8_t *)cmd, strlen(cmd));

    uint8_t terminator[] = {0xFF, 0xFF, 0xFF};
    R_SCI_UART_Write(&g_uart_openmv_ctrl, terminator, sizeof(terminator));
}

void hmi_process_byte(uint8_t byte) {
    switch (s_hmi_state) {
        case TJC_WAIT_HEADER:
            if (byte == TJC_FRAME_HEADER) {
                s_hmi_state = TJC_WAIT_PAGE;
            }
            break;

        case TJC_WAIT_PAGE:
            s_hmi_event.page_id = byte;
            s_hmi_state = TJC_WAIT_ID;
            break;

        case TJC_WAIT_ID:
            s_hmi_event.component_id = byte;
            s_hmi_state = TJC_WAIT_EVENT;
            break;

        case TJC_WAIT_EVENT:
            s_hmi_event.event_type = byte;
            s_hmi_state = TJC_WAIT_FF1;
            break;

        case TJC_WAIT_FF1:
            s_hmi_state = (byte == 0xFF) ? TJC_WAIT_FF2 : TJC_WAIT_HEADER;
            break;

        case TJC_WAIT_FF2:
            s_hmi_state = (byte == 0xFF) ? TJC_WAIT_FF3 : TJC_WAIT_HEADER;
            break;

        case TJC_WAIT_FF3:
            if (byte == 0xFF) {
                extern void hmi_event_callback(hmi_event_t *event);
                hmi_event_callback(&s_hmi_event);
            }
            s_hmi_state = TJC_WAIT_HEADER;
            break;

        default:
            s_hmi_state = TJC_WAIT_HEADER;
            break;
    }
}

/*
 * protocol.c
 * Pose keypoint UART protocol parser.
 * Compatible with PC MediaPipe sender and K230 AI pose sender.
 */
#include "protocol.h"
#include "laser_control.h"
#include <string.h>

#define POSE_HEADER1 0x5A
#define POSE_HEADER2 0xA5
#define POSE_TAIL    0x5B
#define POSE_DATA_LEN 52

_Static_assert(sizeof(body_pose_t) == POSE_DATA_LEN, "body_pose_t size must match protocol payload size");

typedef enum {
    RX_STATE_WAIT_H1,
    RX_STATE_WAIT_H2,
    RX_STATE_DATA,
    RX_STATE_CHECK,
    RX_STATE_TAIL
} rx_state_t;

static rx_state_t s_rx_state = RX_STATE_WAIT_H1;
static uint8_t s_rx_buffer[POSE_DATA_LEN];
static uint8_t s_rx_index = 0;
static uint8_t s_rx_checksum = 0;

void protocol_init(void) {
    s_rx_state = RX_STATE_WAIT_H1;
    memset((void *)&g_pose_data, 0, sizeof(g_pose_data));
    g_pose_seq = 0;
    g_pose_updated = false;
}

void protocol_process_byte(uint8_t byte) {
    switch (s_rx_state) {
        case RX_STATE_WAIT_H1:
            if (byte == POSE_HEADER1) {
                s_rx_state = RX_STATE_WAIT_H2;
            }
            break;

        case RX_STATE_WAIT_H2:
            if (byte == POSE_HEADER2) {
                s_rx_state = RX_STATE_DATA;
                s_rx_index = 0;
                s_rx_checksum = 0;
            } else {
                s_rx_state = RX_STATE_WAIT_H1;
            }
            break;

        case RX_STATE_DATA:
            s_rx_buffer[s_rx_index++] = byte;
            s_rx_checksum += byte;
            if (s_rx_index >= POSE_DATA_LEN) {
                s_rx_state = RX_STATE_CHECK;
            }
            break;

        case RX_STATE_CHECK:
            s_rx_state = (byte == s_rx_checksum) ? RX_STATE_TAIL : RX_STATE_WAIT_H1;
            break;

        case RX_STATE_TAIL:
            if (byte == POSE_TAIL) {
                g_pose_seq++;
                memcpy((void *)&g_pose_data, s_rx_buffer, POSE_DATA_LEN);
                g_pose_seq++;
                g_pose_updated = true;

                static bsp_io_level_t lvl = BSP_IO_LEVEL_LOW;
                lvl = (lvl == BSP_IO_LEVEL_LOW) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW;
                R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_07, lvl);
            }
            s_rx_state = RX_STATE_WAIT_H1;
            break;

        default:
            s_rx_state = RX_STATE_WAIT_H1;
            break;
    }
}

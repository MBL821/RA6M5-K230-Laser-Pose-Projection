/*
 * Laser projection control (EK-RA6M5 / RA6M5)
 * - Receives pose keypoints from K230/PC vision module (UART) and draws with DAC-driven galvos
 * - Supports modes: standby / pose tracking / circle / triangle / heart
 * - TJC HMI screen buttons control mode and color
 */

#include "hal_data.h"
#include "hmi_driver.h"
#include "laser_control.h"
#include "protocol.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

typedef enum {
    MODE_STANDBY = 0,
    MODE_POSE_TRACKING,
    MODE_POSE_PLAYBACK,
    MODE_DRAW_CIRCLE,
    MODE_DRAW_TRIANGLE,
    MODE_DRAW_STAR,
    MODE_DRAW_HEART,
    MODE_DRAW_BEE,
    MODE_FX_BURST,
    MODE_FX_WAVE_LEFT,
    MODE_FX_WAVE_RIGHT,
    MODE_FX_HEART_PULSE,
    MODE_FX_FULL_HEARTS
} system_mode_t;

typedef enum {
    PC_CMD_NONE = 0,
    PC_CMD_START,
    PC_CMD_STOP,
    PC_CMD_RECORD_TOGGLE,
    PC_CMD_PLAYBACK,
    PC_CMD_STATE_STANDBY,
    PC_CMD_STATE_REALTIME,
    PC_CMD_STATE_RECORD,
    PC_CMD_STATE_PLAYBACK,
    PC_CMD_STATE_EFFECT
} pc_command_t;

volatile system_mode_t g_system_mode = MODE_STANDBY;
volatile bool g_uart_pc_tx_complete = false;
volatile bool g_uart_openmv_tx_complete = false;
volatile pc_command_t g_pending_pc_command = PC_CMD_NONE;
volatile uint32_t g_main_loop_ticks = 0;
volatile bool g_pose_effects_enabled = false;
volatile bool g_pose_recording = false;
volatile uint16_t g_vision_start_retry = 0U;
volatile uint8_t g_state_report_retry = 0U;
volatile pc_command_t g_state_report_cmd = PC_CMD_NONE;

#define HMI_PAGE_STATIC       (1U)
#define HMI_PAGE_DYNAMIC      (2U)
#define HMI_PAGE_POSE         (3U)

#define HMI_ID_STATIC_STAR    (1U)
#define HMI_ID_STATIC_HEART   (2U)
#define HMI_ID_STATIC_BEE     (3U)
#define HMI_ID_STATIC_COLOR   (5U)

#define HMI_ID_DYNAMIC_BURST  (1U)
#define HMI_ID_DYNAMIC_HEART  (2U)
#define HMI_ID_DYNAMIC_FULL   (3U)

#define HMI_ID_POSE_START     (1U)
#define HMI_ID_POSE_RECORD    (2U)
#define HMI_ID_POSE_PLAYBACK  (3U)
#define HMI_ID_POSE_COLOR     (5U)
#define HMI_ID_POSE_EFFECTS   (4U)
#define HMI_ID_POSE_EFFECTS_OLD (6U)

#define POSE_RECORD_MAX_FRAMES (180U)

static body_pose_t s_pose_record_buffer[POSE_RECORD_MAX_FRAMES];
static uint16_t s_pose_record_count = 0U;
static uint16_t s_pose_playback_index = 0U;
static bool s_record_button_active = false;

static void apply_pc_mode_command(const char *cmd) {
    if ((0 == strcmp(cmd, "@POSE")) || (0 == strncmp(cmd, "@FX,", 4U))) {
        return;
    }

    if (0 == strcmp(cmd, "@CIRCLE")) {
        g_system_mode = MODE_DRAW_CIRCLE;
    } else if (0 == strcmp(cmd, "@TRIANGLE")) {
        g_system_mode = MODE_DRAW_TRIANGLE;
    } else if (0 == strcmp(cmd, "@STAR")) {
        g_system_mode = MODE_DRAW_STAR;
    } else if (0 == strcmp(cmd, "@HEART")) {
        g_system_mode = MODE_DRAW_HEART;
    } else if (0 == strcmp(cmd, "@BEE")) {
        g_system_mode = MODE_DRAW_BEE;
    } else if (0 == strcmp(cmd, "@STANDBY")) {
        g_pose_effects_enabled = false;
        g_pose_recording = false;
        g_system_mode = MODE_STANDBY;
    } else {
        return;
    }
    set_laser_color(LASER_OFF);
}

static void process_pc_mode_command_byte(uint8_t byte) {
    static char s_cmd[24];
    static uint8_t s_index = 0;
    static bool s_collecting = false;

    if (byte == '@') {
        s_collecting = true;
        s_index = 0;
        s_cmd[s_index++] = (char)byte;
        return;
    }

    if (!s_collecting) {
        return;
    }

    if (byte == '\n' || byte == '\r') {
        s_cmd[s_index] = '\0';
        apply_pc_mode_command(s_cmd);
        s_collecting = false;
        s_index = 0;
        return;
    }

    if (s_index >= (sizeof(s_cmd) - 1U)) {
        s_collecting = false;
        s_index = 0;
        return;
    }

    s_cmd[s_index++] = (char)byte;
}

static void queue_pc_command(pc_command_t cmd) {
    g_pending_pc_command = cmd;
}

static void queue_state_command(pc_command_t cmd) {
    g_state_report_cmd = cmd;
    g_state_report_retry = 8U;
    g_pending_pc_command = cmd;
}

static void request_vision_start(void) {
    g_vision_start_retry = 0U;
}

static void copy_current_pose(body_pose_t *pose) {
    uint32_t seq1 = 0U;
    uint32_t seq2 = 0U;
    do {
        seq1 = g_pose_seq;
        memcpy(pose, (const void *)&g_pose_data, sizeof(*pose));
        seq2 = g_pose_seq;
    } while ((seq1 != seq2) || (seq1 & 1U));
}

static void publish_pose(const body_pose_t *pose) {
    g_pose_seq++;
    memcpy((void *)&g_pose_data, pose, sizeof(*pose));
    g_pose_seq++;
    g_pose_updated = false;
}

static void pose_record_start(void) {
    s_pose_record_count = 0U;
    s_pose_playback_index = 0U;
    s_record_button_active = true;
    g_pose_recording = true;
}

static void pose_record_stop(void) {
    s_record_button_active = false;
    g_pose_recording = false;
}

static void pose_record_current_frame(void) {
    body_pose_t pose;

    if (!g_pose_recording || (s_pose_record_count >= POSE_RECORD_MAX_FRAMES)) {
        return;
    }

    copy_current_pose(&pose);
    if ((pose.head.x == 0) || (pose.head.y == 0)) {
        return;
    }

    s_pose_record_buffer[s_pose_record_count++] = pose;
}

static bool pose_playback_next_frame(void) {
    if (s_pose_record_count == 0U) {
        return false;
    }

    if (s_pose_playback_index >= s_pose_record_count) {
        s_pose_playback_index = 0U;
    }

    publish_pose(&s_pose_record_buffer[s_pose_playback_index++]);
    return true;
}

static void enter_display_mode(system_mode_t mode, bool start_vision) {
    g_system_mode = mode;
    if (start_vision) {
        request_vision_start();
    }
    set_laser_color(LASER_OFF);
}

static void enter_standby_mode(bool stop_vision) {
    g_system_mode = MODE_STANDBY;
    g_pose_effects_enabled = false;
    g_vision_start_retry = 0U;
    pose_record_stop();
    g_state_report_retry = 0U;
    g_state_report_cmd = PC_CMD_NONE;
    if (stop_vision) {
        queue_pc_command(PC_CMD_STOP);
    } else {
        queue_state_command(PC_CMD_STATE_STANDBY);
    }
    set_laser_color(LASER_OFF);
}

static void toggle_pose_effect_mode(void) {
    pose_record_stop();
    if (g_pose_effects_enabled) {
        g_pose_effects_enabled = false;
        enter_display_mode(MODE_POSE_TRACKING, true);
        queue_state_command(PC_CMD_STATE_REALTIME);
    } else {
        g_pose_effects_enabled = true;
        enter_display_mode(MODE_FX_BURST, true);
        queue_state_command(PC_CMD_STATE_EFFECT);
    }
}

static bool is_pose_projection_mode(system_mode_t mode) {
    return (mode == MODE_POSE_TRACKING) ||
           (mode == MODE_POSE_PLAYBACK) ||
           (mode == MODE_FX_BURST) ||
           (mode == MODE_FX_WAVE_LEFT) ||
           (mode == MODE_FX_WAVE_RIGHT) ||
           (mode == MODE_FX_HEART_PULSE) ||
           (mode == MODE_FX_FULL_HEARTS);
}

static bool pose_point_valid(point_t point) {
    return (point.x > 0) && (point.y > 0);
}

static bool classify_pose_effect_mode(system_mode_t *mode) {
    body_pose_t pose;
    int32_t shoulder_y = 0;
    int32_t hip_y = 0;
    uint8_t shoulder_count = 0U;
    uint8_t hip_count = 0U;

    copy_current_pose(&pose);

    if (pose_point_valid(pose.shoulder_l)) {
        shoulder_y += pose.shoulder_l.y;
        shoulder_count++;
    }
    if (pose_point_valid(pose.shoulder_r)) {
        shoulder_y += pose.shoulder_r.y;
        shoulder_count++;
    }
    if (shoulder_count == 0U) {
        return false;
    }
    shoulder_y /= shoulder_count;

    if (pose_point_valid(pose.hip_l)) {
        hip_y += pose.hip_l.y;
        hip_count++;
    }
    if (pose_point_valid(pose.hip_r)) {
        hip_y += pose.hip_r.y;
        hip_count++;
    }
    if (hip_count > 0U) {
        hip_y /= hip_count;
    } else {
        hip_y = shoulder_y + 65;
    }

    bool left_up = pose_point_valid(pose.hand_l) &&
                   (pose.hand_l.y < (shoulder_y - 12));
    bool right_up = pose_point_valid(pose.hand_r) &&
                    (pose.hand_r.y < (shoulder_y - 12));
    bool hands_close = pose_point_valid(pose.hand_l) &&
                       pose_point_valid(pose.hand_r) &&
                       (abs((int)pose.hand_l.x - (int)pose.hand_r.x) < 32) &&
                       (abs((int)pose.hand_l.y - (int)pose.hand_r.y) < 24) &&
                       (pose.hand_l.y < hip_y) &&
                       (pose.hand_r.y < hip_y);

    if (hands_close) {
        *mode = MODE_FX_HEART_PULSE;
        return true;
    }
    if (left_up && right_up) {
        *mode = MODE_FX_BURST;
        return true;
    }
    if (left_up && !right_up) {
        *mode = MODE_FX_FULL_HEARTS;
        return true;
    }
    if (right_up && !left_up) {
        *mode = MODE_FX_WAVE_RIGHT;
        return true;
    }

    return false;
}

static void update_pose_effect_mode(void) {
    static uint32_t s_last_pose_seq = 0U;
    static system_mode_t s_candidate_mode = MODE_POSE_TRACKING;
    static uint8_t s_candidate_count = 0U;
    static uint8_t s_no_gesture_count = 0U;
    uint32_t seq = g_pose_seq;
    system_mode_t detected_mode = MODE_POSE_TRACKING;

    if (!g_pose_effects_enabled) {
        s_candidate_mode = MODE_POSE_TRACKING;
        s_candidate_count = 0U;
        s_no_gesture_count = 0U;
        s_last_pose_seq = seq;
        return;
    }

    if ((seq == s_last_pose_seq) || (seq & 1U)) {
        return;
    }
    s_last_pose_seq = seq;

    if (!classify_pose_effect_mode(&detected_mode)) {
        s_candidate_mode = MODE_POSE_TRACKING;
        s_candidate_count = 0U;
        if (s_no_gesture_count < 18U) {
            s_no_gesture_count++;
            return;
        }
        if (g_system_mode != MODE_POSE_TRACKING) {
            g_system_mode = MODE_POSE_TRACKING;
            set_laser_color(LASER_OFF);
        }
        return;
    }

    s_no_gesture_count = 0U;

    if (detected_mode != s_candidate_mode) {
        s_candidate_mode = detected_mode;
        s_candidate_count = 0U;
    } else if (s_candidate_count < 2U) {
        s_candidate_count++;
    }

    if ((s_candidate_count >= 1U) && (g_system_mode != detected_mode)) {
        g_system_mode = detected_mode;
        set_laser_color(LASER_OFF);
    }
}

static bool hmi_should_handle_event(hmi_event_t *event) {
    static uint8_t s_pressed_page = 0xFF;
    static uint8_t s_pressed_component = 0xFF;

    if (event->event_type == 0x01U) {
        s_pressed_page = event->page_id;
        s_pressed_component = event->component_id;
        return true;
    }

    if (event->event_type == 0x00U) {
        if ((s_pressed_page == event->page_id) &&
            (s_pressed_component == event->component_id)) {
            s_pressed_page = 0xFF;
            s_pressed_component = 0xFF;
            return false;
        }
        return true;
    }

    return false;
}

static bool hmi_handle_static_page(uint8_t component_id) {
    switch (component_id) {
        case HMI_ID_STATIC_STAR:
            if (g_system_mode == MODE_DRAW_STAR) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_DRAW_STAR, false);
            }
            return true;
        case HMI_ID_STATIC_HEART:
            if (g_system_mode == MODE_DRAW_HEART) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_DRAW_HEART, false);
            }
            return true;
        case HMI_ID_STATIC_BEE:
            if (g_system_mode == MODE_DRAW_BEE) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_DRAW_BEE, false);
            }
            return true;
        case HMI_ID_STATIC_COLOR:
            laser_cycle_draw_color();
            return true;
        default:
            return false;
    }
}

static bool hmi_handle_dynamic_page(uint8_t component_id) {
    g_pose_effects_enabled = false;
    pose_record_stop();

    switch (component_id) {
        case HMI_ID_DYNAMIC_BURST:
            if (g_system_mode == MODE_FX_BURST) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_FX_BURST, false);
            }
            return true;
        case HMI_ID_DYNAMIC_HEART:
            if (g_system_mode == MODE_FX_HEART_PULSE) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_FX_HEART_PULSE, false);
            }
            return true;
        case HMI_ID_DYNAMIC_FULL:
            if (g_system_mode == MODE_FX_FULL_HEARTS) {
                enter_standby_mode(false);
            } else {
                enter_display_mode(MODE_FX_FULL_HEARTS, false);
            }
            return true;
        default:
            return false;
    }
}

static bool hmi_handle_pose_page(uint8_t component_id) {
    switch (component_id) {
        case HMI_ID_POSE_START:
            if (is_pose_projection_mode(g_system_mode)) {
                enter_standby_mode(false);
            } else {
                g_pose_effects_enabled = false;
                pose_record_stop();
                enter_display_mode(MODE_POSE_TRACKING, true);
                queue_state_command(PC_CMD_STATE_REALTIME);
            }
            return true;
        case HMI_ID_POSE_RECORD:
            if (!s_record_button_active) {
                g_pose_effects_enabled = false;
                enter_display_mode(MODE_POSE_TRACKING, true);
                pose_record_start();
                queue_state_command(PC_CMD_STATE_RECORD);
            } else {
                enter_standby_mode(false);
            }
            return true;
        case HMI_ID_POSE_PLAYBACK:
            if (g_system_mode == MODE_POSE_PLAYBACK) {
                enter_standby_mode(false);
            } else if (s_pose_record_count > 0U) {
                g_pose_effects_enabled = false;
                pose_record_stop();
                s_pose_playback_index = 0U;
                enter_display_mode(MODE_POSE_PLAYBACK, false);
                queue_state_command(PC_CMD_STATE_PLAYBACK);
            }
            return true;
        case HMI_ID_POSE_COLOR:
            laser_cycle_draw_color();
            return true;
        case HMI_ID_POSE_EFFECTS:
            toggle_pose_effect_mode();
            return true;
        default:
            return false;
    }
}

static void process_pending_pc_command(void) {
    const uint8_t *cmd = NULL;
    uint32_t len = 0;
    pc_command_t pending = g_pending_pc_command;

    if ((pending == PC_CMD_NONE) || !g_uart_pc_tx_complete) {
        return;
    }

    switch (pending) {
        case PC_CMD_START:
            cmd = (const uint8_t *)"START\n";
            len = 6;
            break;
        case PC_CMD_STOP:
            cmd = (const uint8_t *)"STOP\n";
            len = 5;
            break;
        case PC_CMD_RECORD_TOGGLE:
            cmd = (const uint8_t *)"REC\n";
            len = 4;
            break;
        case PC_CMD_PLAYBACK:
            cmd = (const uint8_t *)"PLAY\n";
            len = 5;
            break;
        case PC_CMD_STATE_STANDBY:
            cmd = (const uint8_t *)"STATE:\n";
            len = 7;
            break;
        case PC_CMD_STATE_REALTIME:
            cmd = (const uint8_t *)"STATE:LIVE\n";
            len = 11;
            break;
        case PC_CMD_STATE_RECORD:
            cmd = (const uint8_t *)"STATE:RECORD\n";
            len = 13;
            break;
        case PC_CMD_STATE_PLAYBACK:
            cmd = (const uint8_t *)"STATE:PLAYBACK\n";
            len = 15;
            break;
        case PC_CMD_STATE_EFFECT:
            cmd = (const uint8_t *)"STATE:EFFECT\n";
            len = 13;
            break;
        default:
            g_pending_pc_command = PC_CMD_NONE;
            return;
    }

    g_uart_pc_tx_complete = false;
    if (FSP_SUCCESS == R_SCI_UART_Write(&g_uart_pc_ctrl, (uint8_t *)cmd, len)) {
        g_pending_pc_command = PC_CMD_NONE;
        g_uart_pc_tx_complete = true;
    } else {
        g_uart_pc_tx_complete = true;
    }
}

static void process_vision_start_retry(void) {
    static uint16_t s_retry_divider = 0U;

    if (g_vision_start_retry == 0U) {
        return;
    }

    if (++s_retry_divider < 35U) {
        return;
    }

    s_retry_divider = 0U;
    g_vision_start_retry--;
    queue_pc_command(PC_CMD_START);
}

static void process_state_report_retry(void) {
    static uint16_t s_state_divider = 0U;

    if ((g_state_report_retry == 0U) || (g_state_report_cmd == PC_CMD_NONE)) {
        return;
    }

    if (++s_state_divider < 25U) {
        return;
    }

    s_state_divider = 0U;
    g_state_report_retry--;
    queue_pc_command(g_state_report_cmd);
}

void hmi_event_callback(hmi_event_t *event) {
    if (!hmi_should_handle_event(event)) {
        return;
    }

    if ((event->page_id == HMI_PAGE_POSE) &&
        ((event->component_id == HMI_ID_POSE_EFFECTS) ||
         (event->component_id == HMI_ID_POSE_EFFECTS_OLD))) {
        toggle_pose_effect_mode();
        return;
    }

    if (event->page_id == HMI_PAGE_STATIC) {
        (void)hmi_handle_static_page(event->component_id);
        return;
    }

    if (event->page_id == HMI_PAGE_DYNAMIC) {
        (void)hmi_handle_dynamic_page(event->component_id);
        return;
    }

    if (event->page_id == HMI_PAGE_POSE) {
        (void)hmi_handle_pose_page(event->component_id);
        return;
    }

    (void)event;
}

void user_uart_callback(uart_callback_args_t *p_args) {
    if (p_args->channel == 0) { /* HMI (SCI0) */
        if (UART_EVENT_RX_CHAR == p_args->event) {
            hmi_process_byte((uint8_t)p_args->data);
        } else if (UART_EVENT_TX_COMPLETE == p_args->event) {
            g_uart_openmv_tx_complete = true;
        }
    } else if (p_args->channel == 9) { /* K230/PC pose stream (SCI9) */
        if (UART_EVENT_RX_CHAR == p_args->event) {
            process_pc_mode_command_byte((uint8_t)p_args->data);
            protocol_process_byte((uint8_t)p_args->data);
        } else if (UART_EVENT_TX_COMPLETE == p_args->event) {
            g_uart_pc_tx_complete = true;
        }
    }
}

void hal_entry(void) {
    R_BSP_PinAccessEnable();

    hmi_driver_init();
    protocol_init();
    laser_control_init();

    R_SCI_UART_Open(&g_uart_pc_ctrl, &g_uart_pc_cfg);
    R_SCI_UART_Open(&g_uart_openmv_ctrl, &g_uart_openmv_cfg);

    for (int i = 0; i < 6; i++) {
        R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_07,
                          (i % 2) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
        R_BSP_SoftwareDelay(100, BSP_DELAY_UNITS_MILLISECONDS);
    }

    for (uint16_t i = 0U; i < 80U; i++) {
        draw_startup_message();
    }

    g_uart_pc_tx_complete = true;
    uint32_t no_data_timeout = 0;

    while (1) {
        static system_mode_t s_prev_mode = (system_mode_t)0xFF;
        g_main_loop_ticks++;
        process_vision_start_retry();
        process_state_report_retry();
        process_pending_pc_command();
        update_pose_effect_mode();

        if (g_system_mode != s_prev_mode) {
            if (g_system_mode == MODE_STANDBY) {
                set_laser_color(LASER_OFF);
                laser_standby_pos();
            }
            s_prev_mode = g_system_mode;
        }

        switch (g_system_mode) {
            case MODE_STANDBY:
                set_laser_color(LASER_OFF);
                R_BSP_SoftwareDelay(100, BSP_DELAY_UNITS_MILLISECONDS);
                break;
            case MODE_POSE_TRACKING:
                draw_animated_person();
                if (g_pose_updated) {
                    pose_record_current_frame();
                    g_pose_updated = false;
                    no_data_timeout = 0;
                } else {
                    if (++no_data_timeout > 200) {
                        memset((void *)&g_pose_data, 0, sizeof(g_pose_data));
                        no_data_timeout = 200;
                    }
                }
                break;
            case MODE_POSE_PLAYBACK:
                if (pose_playback_next_frame()) {
                    draw_animated_person();
                } else {
                    g_system_mode = MODE_STANDBY;
                }
                break;
            case MODE_DRAW_CIRCLE:
                draw_mode_circle();
                break;
            case MODE_DRAW_TRIANGLE:
                draw_mode_triangle();
                break;
            case MODE_DRAW_STAR:
                draw_mode_star();
                break;
            case MODE_DRAW_HEART:
                draw_mode_heart();
                break;
            case MODE_DRAW_BEE:
                draw_mode_bee();
                break;
            case MODE_FX_BURST:
                draw_fx_burst();
                break;
            case MODE_FX_WAVE_LEFT:
                draw_fx_wave_left();
                break;
            case MODE_FX_WAVE_RIGHT:
                draw_fx_wave_right();
                break;
            case MODE_FX_HEART_PULSE:
                draw_fx_heart_pulse();
                break;
            case MODE_FX_FULL_HEARTS:
                draw_fx_full_hearts();
                break;
            default:
                g_system_mode = MODE_STANDBY;
                break;
        }
    }
}


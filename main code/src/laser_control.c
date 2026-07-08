/*
 * laser_control.c
 * 模块功能: 激光与振镜控制实现
 */
#include "laser_control.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#define LC_MIN(a, b) (((a) < (b)) ? (a) : (b))
#define LC_MAX(a, b) (((a) > (b)) ? (a) : (b))

static void smooth_update_point(point_t *state, point_t input, float alpha, bool have_pose);

// 从hal_entry.c迁移过来的全局变量
volatile body_pose_t g_pose_data;
volatile bool g_pose_updated = false;
volatile uint32_t g_pose_seq = 0;
static volatile laser_color_t s_draw_color = LASER_RED;
static const laser_color_t s_color_cycle[] = {
    LASER_RED,
    LASER_GREEN,
    LASER_BLUE,
    LASER_YELLOW,
    LASER_MAGENTA,
    LASER_CYAN,
    LASER_WHITE
};

/* Drawing and galvo parameters */
#define DAC_MAX_VAL 4095
#define CAM_W 320
#define CAM_H 240
#define DRAW_DELAY_US 1
#define STEP_SIZE 4
#define CORNER_DWELL_US 150
#define LASER_DRAW_COLOR (s_draw_color)
#define PRESET_SHAPE_CENTER_RAW 2048
#define PRESET_SHAPE_CIRCLE_RADIUS_RAW 1300
#define PRESET_SHAPE_TRIANGLE_RADIUS_RAW 1300
#define PRESET_SHAPE_HEART_SCALE 85.0f

// 激光管控制IO引脚定义 (R-G-B三色)
#define PIN_LASER_R  BSP_IO_PORT_02_PIN_05
#define PIN_LASER_G  BSP_IO_PORT_02_PIN_06
#define PIN_LASER_B  BSP_IO_PORT_02_PIN_07

/* 内部静态函数声�?*/
static void set_galvo_raw(uint16_t dac_x, uint16_t dac_y);
static void set_galvo_pos_atomic(uint16_t x, uint16_t y);
static void set_galvo_pos(int32_t x, int32_t y);
static void set_galvo_pos_atomic_color(uint16_t x, uint16_t y, laser_color_t color);
static void set_galvo_pos_color(int32_t x, int32_t y, laser_color_t color);
static void delay_us(uint32_t us);
static uint16_t clamp_dac(int32_t v);
static void draw_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2, laser_color_t color);
static void move_to(int16_t x, int16_t y);
static void draw_line_raw_timed(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, laser_color_t color, uint32_t point_delay_us);
static void draw_line_raw(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, laser_color_t color);
static void move_to_raw(uint16_t x, uint16_t y);
static void draw_head_outline(int16_t center_x, int16_t center_y, int16_t radius_x, int16_t radius_y);
static bool point_valid(point_t point);
static void invalidate_point(point_t *point);
static int32_t point_distance_sq(point_t a, point_t b);
static bool point_on_expected_side(point_t point, int16_t center_x, bool expect_left, int16_t tolerance);
static void sanitize_limb_chain(point_t anchor, point_t *joint, point_t *end, int16_t center_x, bool expect_left,
                                int16_t segment_max_len, int16_t chain_max_len, int16_t cross_tolerance);
static void draw_segment_if_valid(point_t start, point_t end, laser_color_t color, uint32_t dwell_us);
static void draw_chain3_if_valid(point_t p0, point_t p1, point_t p2, laser_color_t color, uint32_t joint_dwell_us);
static void draw_limb_chain_resilient(point_t p0, point_t p1, point_t p2, laser_color_t color, uint32_t joint_dwell_us);
static point_t extend_distal_endpoint(point_t anchor, point_t joint, point_t end, float length_scale, int16_t min_extra, int16_t max_extra);
static void highlight_joint(point_t joint, uint32_t dwell_us, uint32_t repeats);


void laser_control_init(void) {
    // 初始化DAC
    R_DAC_Open(&g_dac0_ctrl, &g_dac0_cfg);
    R_DAC_Open(&g_dac1_ctrl, &g_dac1_cfg);
    R_DAC_Start(&g_dac0_ctrl);
    R_DAC_Start(&g_dac1_ctrl);
    
    // 设置初始位置到中�?    laser_standby_pos();
    R_BSP_SoftwareDelay(100, BSP_DELAY_UNITS_MILLISECONDS);
}

void laser_standby_pos(void) {
    set_galvo_raw(2048, 2048);
}

void set_laser_color(laser_color_t color) {
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LASER_R, (color & LASER_RED) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LASER_G, (color & LASER_GREEN) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LASER_B, (color & LASER_BLUE) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

/* RGB beam alignment offsets (galvo raw units: 0..4095). Tune these if white shows color separation. */
#define LASER_ALIGN_R_X (0)
#define LASER_ALIGN_R_Y (0)
#define LASER_ALIGN_G_X (0)
#define LASER_ALIGN_G_Y (0)
#define LASER_ALIGN_B_X (0)
#define LASER_ALIGN_B_Y (0)
/* Mixed colors are more stable when emitted simultaneously instead of RGB time-multiplexing. */
#define MIXED_COLOR_SIMULTANEOUS (1)

void laser_set_draw_color(laser_color_t color) {
    if (color == LASER_OFF) {
        s_draw_color = LASER_RED;
        return;
    }
    s_draw_color = color;
}

laser_color_t laser_get_draw_color(void) {
    return (laser_color_t)s_draw_color;
}

void laser_cycle_draw_color(void) {
    size_t color_count = sizeof(s_color_cycle) / sizeof(s_color_cycle[0]);
    for (size_t i = 0; i < color_count; i++) {
        if (s_color_cycle[i] == s_draw_color) {
            s_draw_color = s_color_cycle[(i + 1U) % color_count];
            return;
        }
    }
    s_draw_color = s_color_cycle[0];
}

static void set_galvo_raw(uint16_t dac_x, uint16_t dac_y) {
    if(dac_x > 4095) dac_x = 4095;
    if(dac_y > 4095) dac_y = 4095;
    R_DAC_Write(&g_dac1_ctrl, dac_x);
    R_BSP_SoftwareDelay(10, BSP_DELAY_UNITS_MICROSECONDS);
    R_DAC_Write(&g_dac0_ctrl, dac_y);
}

static void set_galvo_pos_atomic(uint16_t x, uint16_t y) {
    set_galvo_raw(x, y);
}

static void set_galvo_pos(int32_t x, int32_t y) {
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > CAM_W) x = CAM_W;
    if (y > CAM_H) y = CAM_H;

    uint16_t dac_x = (uint16_t)((uint32_t)x * DAC_MAX_VAL / CAM_W);
    uint16_t dac_y = (uint16_t)((uint32_t)y * DAC_MAX_VAL / CAM_H);
    set_galvo_pos_atomic(dac_y, dac_x);
}

static void set_galvo_pos_atomic_color(uint16_t x, uint16_t y, laser_color_t color) {
    int32_t ix = (int32_t)x;
    int32_t iy = (int32_t)y;
    uint8_t bits = (uint8_t)color & (uint8_t)LASER_WHITE;
    if (bits == 0U) {
        set_laser_color(LASER_OFF);
        return;
    }

    /* For mixed colors (two or three channels), emit all selected channels together by default.
     * This avoids the visible discontinuity/flicker caused by RGB time-multiplexing during fast scans.
     */
    if ((bits & (uint8_t)(bits - 1U)) != 0U) {
#if MIXED_COLOR_SIMULTANEOUS
        int32_t sum_x = 0;
        int32_t sum_y = 0;
        int32_t count = 0;

        if (bits & LASER_RED) {
            sum_x += LASER_ALIGN_R_X;
            sum_y += LASER_ALIGN_R_Y;
            count++;
        }
        if (bits & LASER_GREEN) {
            sum_x += LASER_ALIGN_G_X;
            sum_y += LASER_ALIGN_G_Y;
            count++;
        }
        if (bits & LASER_BLUE) {
            sum_x += LASER_ALIGN_B_X;
            sum_y += LASER_ALIGN_B_Y;
            count++;
        }

        if (count <= 0) {
            set_laser_color(LASER_OFF);
            return;
        }

        set_laser_color((laser_color_t)bits);
        set_galvo_raw(clamp_dac(ix + (sum_x / count)), clamp_dac(iy + (sum_y / count)));
        return;
#else
        if (bits & LASER_RED) {
            set_laser_color(LASER_RED);
            set_galvo_raw(clamp_dac(ix + LASER_ALIGN_R_X), clamp_dac(iy + LASER_ALIGN_R_Y));
            delay_us(1);
        }
        if (bits & LASER_GREEN) {
            set_laser_color(LASER_GREEN);
            set_galvo_raw(clamp_dac(ix + LASER_ALIGN_G_X), clamp_dac(iy + LASER_ALIGN_G_Y));
            delay_us(1);
        }
        if (bits & LASER_BLUE) {
            set_laser_color(LASER_BLUE);
            set_galvo_raw(clamp_dac(ix + LASER_ALIGN_B_X), clamp_dac(iy + LASER_ALIGN_B_Y));
            delay_us(1);
        }
        set_laser_color(LASER_OFF);
        return;
#endif
    }

    int32_t ox = 0;
    int32_t oy = 0;
    if (bits == LASER_RED) {
        ox = LASER_ALIGN_R_X;
        oy = LASER_ALIGN_R_Y;
    } else if (bits == LASER_GREEN) {
        ox = LASER_ALIGN_G_X;
        oy = LASER_ALIGN_G_Y;
    } else if (bits == LASER_BLUE) {
        ox = LASER_ALIGN_B_X;
        oy = LASER_ALIGN_B_Y;
    }

    set_laser_color((laser_color_t)bits);
    set_galvo_raw(clamp_dac(ix + ox), clamp_dac(iy + oy));
}

static void set_galvo_pos_color(int32_t x, int32_t y, laser_color_t color) {
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > CAM_W) x = CAM_W;
    if (y > CAM_H) y = CAM_H;

    uint16_t dac_x = (uint16_t)((uint32_t)x * DAC_MAX_VAL / CAM_W);
    uint16_t dac_y = (uint16_t)((uint32_t)y * DAC_MAX_VAL / CAM_H);

    /* Keep the existing axis swap (wiring/galvo orientation). */
    set_galvo_pos_atomic_color(dac_y, dac_x, color);
}

static void delay_us(uint32_t us) {
    R_BSP_SoftwareDelay(us, BSP_DELAY_UNITS_MICROSECONDS);
}

static uint16_t clamp_dac(int32_t v) {
    if (v < 0) return 0;
    if (v > 4095) return 4095;
    return (uint16_t)v;
}

static void smooth_update_point(point_t *state, point_t input, float alpha, bool have_pose) {
    if (input.x == 0 || input.y == 0) {
        state->x = 0;
        state->y = 0;
        return;
    }

    if (!have_pose || (state->x == 0 && state->y == 0)) {
        *state = input;
        return;
    }

    state->x = (int16_t)lrintf((1.0f - alpha) * (float)state->x + alpha * (float)input.x);
    state->y = (int16_t)lrintf((1.0f - alpha) * (float)state->y + alpha * (float)input.y);
}

static void draw_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2, laser_color_t color) {
    if ((x1 == 0 && y1 == 0) || (x2 == 0 && y2 == 0)) return;
    int32_t dx_abs = abs(x2 - x1);
    int32_t dy_abs = abs(y2 - y1);
    int32_t dist = (dx_abs > dy_abs) ? dx_abs : dy_abs;
    int steps = dist / STEP_SIZE;
    if (steps < 2) steps = 2;
    float dx = (float)(x2 - x1) / (float)steps;
    float dy = (float)(y2 - y1) / (float)steps;
    for (int i = 0; i <= steps; i++) {
        set_galvo_pos_color((int32_t)(x1 + dx * (float)i), (int32_t)(y1 + dy * (float)i), color);
        delay_us(DRAW_DELAY_US);
    }
}

static void move_to(int16_t x, int16_t y) {
    set_laser_color(LASER_OFF);
    set_galvo_pos((int32_t)x, (int32_t)y);
    R_BSP_SoftwareDelay(500, BSP_DELAY_UNITS_MICROSECONDS);
}

static void move_to_raw(uint16_t x, uint16_t y) {
    set_laser_color(LASER_OFF);
    set_galvo_pos_atomic(x, y);
    R_BSP_SoftwareDelay(200, BSP_DELAY_UNITS_MICROSECONDS);
}

static void draw_line_raw_timed(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, laser_color_t color, uint32_t point_delay_us) {
    uint32_t dx = (uint32_t)abs((int)x2 - (int)x1);
    uint32_t dy = (uint32_t)abs((int)y2 - (int)y1);
    uint32_t dist = (dx > dy) ? dx : dy;
    uint32_t steps = dist / 24U;
    if (steps < 2U) steps = 2U;
    float fx1 = (float)x1, fy1 = (float)y1;
    float fdx = ((float)x2 - fx1) / (float)steps;
    float fdy = ((float)y2 - fy1) / (float)steps;
    for (uint32_t i = 0; i <= steps; i++) {
        uint16_t x = (uint16_t)(fx1 + fdx * (float)i);
        uint16_t y = (uint16_t)(fy1 + fdy * (float)i);
        set_galvo_pos_atomic_color(x, y, color);
        delay_us(point_delay_us);
    }
}

static void draw_line_raw(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, laser_color_t color) {
    draw_line_raw_timed(x1, y1, x2, y2, color, 40U);
}

static void draw_head_outline(int16_t center_x, int16_t center_y, int16_t radius_x, int16_t radius_y) {
    const int steps = 32;
    const float angle_step = 6.2831853f / steps;
    const float start_angle = 1.5707963f;
    const int16_t first_x = (int16_t)(center_x + radius_x * cosf(start_angle));
    const int16_t first_y = (int16_t)(center_y + radius_y * sinf(start_angle));
    int16_t prev_x = first_x;
    int16_t prev_y = first_y;
    move_to(first_x, first_y);
    set_laser_color(LASER_DRAW_COLOR);
    set_galvo_pos_color(first_x, first_y, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US / 2U);
    for (int i = 1; i < steps; i++) {
        float angle = start_angle + (float)i * angle_step;
        uint16_t x = (uint16_t)(center_x + radius_x * cosf(angle));
        uint16_t y = (uint16_t)(center_y + radius_y * sinf(angle));
        draw_line(prev_x, prev_y, (int16_t)x, (int16_t)y, LASER_DRAW_COLOR);
        prev_x = (int16_t)x;
        prev_y = (int16_t)y;
    }
    draw_line(prev_x, prev_y, first_x, first_y, LASER_DRAW_COLOR);
    set_galvo_pos_color(first_x, first_y, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US);
}

static bool point_valid(point_t point) {
    return (point.x > 0) && (point.y > 0);
}

static void invalidate_point(point_t *point) {
    if (point == NULL) {
        return;
    }

    point->x = 0;
    point->y = 0;
}

static int32_t point_distance_sq(point_t a, point_t b) {
    int32_t dx = (int32_t)a.x - (int32_t)b.x;
    int32_t dy = (int32_t)a.y - (int32_t)b.y;
    return dx * dx + dy * dy;
}

static bool point_on_expected_side(point_t point, int16_t center_x, bool expect_left, int16_t tolerance) {
    if (!point_valid(point)) {
        return false;
    }

    return expect_left ? (point.x <= (center_x + tolerance)) : (point.x >= (center_x - tolerance));
}

static void sanitize_limb_chain(point_t anchor, point_t *joint, point_t *end, int16_t center_x, bool expect_left,
                                int16_t segment_max_len, int16_t chain_max_len, int16_t cross_tolerance) {
    int32_t segment_max_sq = (int32_t)segment_max_len * (int32_t)segment_max_len;
    int32_t chain_max_sq = (int32_t)chain_max_len * (int32_t)chain_max_len;

    if (!point_valid(anchor)) {
        invalidate_point(joint);
        invalidate_point(end);
        return;
    }

    if (point_valid(*joint)) {
        if (!point_on_expected_side(*joint, center_x, expect_left, cross_tolerance) ||
            (point_distance_sq(anchor, *joint) > segment_max_sq)) {
            invalidate_point(joint);
        }
    }

    if (!point_valid(*joint)) {
        if (point_valid(*end)) {
            if (!point_on_expected_side(*end, center_x, expect_left, cross_tolerance) ||
                (point_distance_sq(anchor, *end) > chain_max_sq)) {
                invalidate_point(end);
            }
        }
        return;
    }

    if (point_valid(*end)) {
        if (!point_on_expected_side(*end, center_x, expect_left, cross_tolerance) ||
            (point_distance_sq(*joint, *end) > segment_max_sq) ||
            (point_distance_sq(anchor, *end) > chain_max_sq)) {
            invalidate_point(end);
        }
    }
}

static void draw_segment_if_valid(point_t start, point_t end, laser_color_t color, uint32_t dwell_us) {
    if (!point_valid(start) || !point_valid(end)) {
        return;
    }

    move_to(start.x, start.y);
    draw_line(start.x, start.y, end.x, end.y, color);
    if (dwell_us > 0U) {
        delay_us(dwell_us);
    }
}

static void draw_chain3_if_valid(point_t p0, point_t p1, point_t p2, laser_color_t color, uint32_t joint_dwell_us) {
    if (!point_valid(p0) || !point_valid(p1) || !point_valid(p2)) {
        return;
    }

    move_to(p0.x, p0.y);
    draw_line(p0.x, p0.y, p1.x, p1.y, color);
    if (joint_dwell_us > 0U) {
        delay_us(joint_dwell_us);
    }
    /* Keep the beam on through the joint to reduce visible gaps at elbows/knees. */
    draw_line(p1.x, p1.y, p2.x, p2.y, color);
    if (joint_dwell_us > 0U) {
        delay_us(joint_dwell_us);
    }
}

static void draw_limb_chain_resilient(point_t p0, point_t p1, point_t p2, laser_color_t color, uint32_t joint_dwell_us) {
    if (point_valid(p0) && point_valid(p1) && point_valid(p2)) {
        draw_chain3_if_valid(p0, p1, p2, color, joint_dwell_us);
        return;
    }

    draw_segment_if_valid(p0, p1, color, joint_dwell_us);
    draw_segment_if_valid(p1, p2, color, joint_dwell_us);
}

static point_t extend_distal_endpoint(point_t anchor, point_t joint, point_t end, float length_scale, int16_t min_extra, int16_t max_extra) {
    point_t adjusted = end;

    if (!point_valid(joint) || !point_valid(end)) {
        return adjusted;
    }

    float dx = (float)end.x - (float)joint.x;
    float dy = (float)end.y - (float)joint.y;
    float len = sqrtf(dx * dx + dy * dy);

    if (len < 1.0f) {
        return adjusted;
    }

    float straightness = 1.0f;
    if (point_valid(anchor)) {
        float ax = (float)anchor.x - (float)joint.x;
        float ay = (float)anchor.y - (float)joint.y;
        float anchor_len = sqrtf(ax * ax + ay * ay);
        if (anchor_len > 1.0f) {
            /* Straight limb -> cos ~ -1, bent limb -> cos rises toward 0/1. */
            float cos_theta = (ax * dx + ay * dy) / (anchor_len * len);
            straightness = (-cos_theta - 0.25f) / 0.75f;
            if (straightness < 0.0f) straightness = 0.0f;
            if (straightness > 1.0f) straightness = 1.0f;
        }
    }

    if (straightness <= 0.0f) {
        return adjusted;
    }

    float extra = len * (length_scale - 1.0f);
    if (extra < (float)min_extra) {
        extra = (float)min_extra;
    }
    if (extra > (float)max_extra) {
        extra = (float)max_extra;
    }
    extra *= straightness;

    if (extra < 0.5f) {
        return adjusted;
    }

    {
        float ux = dx / len;
        float uy = dy / len;
        int32_t x = (int32_t)lrintf((float)end.x + ux * extra);
        int32_t y = (int32_t)lrintf((float)end.y + uy * extra);

        if (x < 1) x = 1;
        if (y < 1) y = 1;
        if (x > CAM_W) x = CAM_W;
        if (y > CAM_H) y = CAM_H;

        adjusted.x = (int16_t)x;
        adjusted.y = (int16_t)y;
    }

    return adjusted;
}

static void highlight_joint(point_t joint, uint32_t dwell_us, uint32_t repeats) {
    if (!point_valid(joint)) {
        return;
    }

    move_to(joint.x, joint.y);
    for (uint32_t i = 0; i < repeats; i++) {
        set_galvo_pos_color(joint.x, joint.y, LASER_DRAW_COLOR);
        delay_us(dwell_us);
        if ((i + 1U) < repeats) {
            set_laser_color(LASER_OFF);
        }
    }
}

typedef struct st_startup_outline_segment {
    int16_t x1;
    int16_t y1;
    int16_t x2;
    int16_t y2;
} startup_outline_segment_t;

static const startup_outline_segment_t s_startup_line1_segments[] = {
    {51, 139, 44, 139},
    {44, 139, 42, 127},
    {42, 127, 33, 127},
    {33, 127, 30, 139},
    {30, 139, 24, 139},
    {24, 139, 35, 101},
    {35, 101, 40, 101},
    {40, 101, 51, 139},
    {40, 122, 37, 110},
    {37, 110, 38, 110},
    {38, 110, 34, 122},
    {34, 122, 40, 122},
    {68, 139, 62, 139},
    {62, 139, 62, 101},
    {62, 101, 68, 101},
    {68, 101, 68, 139},
    {103, 135, 103, 123},
    {103, 123, 103, 116},
    {103, 116, 108, 116},
    {108, 116, 108, 123},
    {108, 123, 108, 134},
    {108, 134, 109, 134},
    {109, 134, 109, 112},
    {109, 112, 101, 113},
    {101, 113, 101, 107},
    {101, 107, 107, 108},
    {107, 108, 118, 108},
    {118, 108, 118, 102},
    {118, 102, 118, 94},
    {118, 94, 123, 95},
    {123, 95, 123, 102},
    {123, 102, 123, 108},
    {123, 108, 131, 107},
    {131, 107, 131, 113},
    {131, 113, 123, 112},
    {123, 112, 123, 124},
    {123, 124, 125, 132},
    {125, 132, 126, 138},
    {126, 138, 127, 138},
    {127, 138, 128, 134},
    {128, 134, 133, 138},
    {133, 138, 131, 143},
    {131, 143, 129, 145},
    {129, 145, 124, 143},
    {124, 143, 120, 134},
    {120, 134, 118, 124},
    {118, 124, 118, 112},
    {118, 112, 114, 112},
    {114, 112, 114, 119},
    {114, 119, 118, 119},
    {118, 119, 118, 124},
    {118, 124, 114, 124},
    {114, 124, 114, 133},
    {114, 133, 118, 131},
    {118, 131, 118, 137},
    {118, 137, 109, 139},
    {109, 139, 101, 141},
    {101, 141, 100, 136},
    {100, 136, 103, 135},
    {100, 97, 100, 112},
    {100, 112, 100, 129},
    {100, 129, 95, 129},
    {95, 129, 95, 101},
    {95, 101, 87, 101},
    {87, 101, 87, 129},
    {87, 129, 82, 129},
    {82, 129, 82, 113},
    {82, 113, 82, 103},
    {82, 103, 82, 97},
    {82, 97, 100, 97},
    {94, 105, 94, 112},
    {94, 112, 93, 122},
    {93, 122, 91, 134},
    {91, 134, 84, 145},
    {84, 145, 80, 141},
    {80, 141, 85, 134},
    {85, 134, 88, 127},
    {88, 127, 89, 117},
    {89, 117, 89, 105},
    {89, 105, 94, 105},
    {116, 104, 110, 104},
    {110, 104, 103, 104},
    {103, 104, 103, 99},
    {103, 99, 110, 99},
    {110, 99, 116, 99},
    {116, 99, 116, 104},
    {101, 136, 97, 139},
    {97, 139, 91, 132},
    {91, 132, 95, 129},
    {95, 129, 101, 136},
    {127, 98, 131, 105},
    {131, 105, 126, 107},
    {126, 107, 123, 101},
    {123, 101, 127, 98},
    {151, 140, 155, 139},
    {155, 139, 155, 137},
    {155, 137, 155, 135},
    {155, 135, 145, 135},
    {145, 135, 145, 145},
    {145, 145, 140, 145},
    {140, 145, 140, 137},
    {140, 137, 140, 123},
    {140, 123, 140, 115},
    {140, 115, 161, 115},
    {161, 115, 160, 123},
    {160, 123, 160, 141},
    {160, 141, 158, 144},
    {158, 144, 152, 145},
    {152, 145, 151, 140},
    {184, 126, 179, 128},
    {179, 128, 169, 131},
    {169, 131, 169, 137},
    {169, 137, 171, 139},
    {171, 139, 179, 139},
    {179, 139, 180, 138},
    {180, 138, 181, 134},
    {181, 134, 186, 136},
    {186, 136, 184, 142},
    {184, 142, 181, 144},
    {181, 144, 169, 144},
    {169, 144, 164, 139},
    {164, 139, 164, 125},
    {164, 125, 164, 119},
    {164, 119, 170, 119},
    {170, 119, 169, 125},
    {169, 125, 169, 127},
    {169, 127, 174, 125},
    {174, 125, 180, 121},
    {180, 121, 184, 126},
    {169, 103, 174, 101},
    {174, 101, 180, 97},
    {180, 97, 184, 102},
    {184, 102, 178, 105},
    {178, 105, 169, 108},
    {169, 108, 169, 111},
    {169, 111, 172, 113},
    {172, 113, 178, 113},
    {178, 113, 179, 111},
    {179, 111, 180, 107},
    {180, 107, 186, 109},
    {186, 109, 184, 115},
    {184, 115, 180, 117},
    {180, 117, 170, 117},
    {170, 117, 166, 116},
    {166, 116, 164, 112},
    {164, 112, 164, 101},
    {164, 101, 164, 95},
    {164, 95, 170, 95},
    {170, 95, 169, 101},
    {169, 101, 169, 103},
    {159, 114, 158, 111},
    {158, 111, 146, 112},
    {146, 112, 138, 113},
    {138, 113, 137, 108},
    {137, 108, 142, 103},
    {142, 103, 147, 94},
    {147, 94, 150, 96},
    {150, 96, 153, 97},
    {153, 97, 149, 101},
    {149, 101, 143, 108},
    {143, 108, 151, 108},
    {151, 108, 156, 107},
    {156, 107, 152, 103},
    {152, 103, 156, 100},
    {156, 100, 160, 105},
    {160, 105, 164, 110},
    {164, 110, 159, 114},
    {155, 131, 155, 127},
    {155, 127, 145, 127},
    {145, 127, 145, 131},
    {145, 131, 155, 131},
    {155, 123, 155, 120},
    {155, 120, 145, 120},
    {145, 120, 145, 123},
    {145, 123, 155, 123},
    {207, 117, 216, 117},
    {216, 117, 236, 117},
    {236, 117, 232, 126},
    {232, 126, 226, 135},
    {226, 135, 242, 140},
    {242, 140, 239, 145},
    {239, 145, 222, 139},
    {222, 139, 216, 142},
    {216, 142, 207, 146},
    {207, 146, 203, 142},
    {203, 142, 212, 139},
    {212, 139, 219, 135},
    {219, 135, 211, 122},
    {211, 122, 207, 122},
    {207, 122, 207, 117},
    {230, 116, 225, 113},
    {225, 113, 225, 101},
    {225, 101, 217, 101},
    {217, 101, 216, 110},
    {216, 110, 209, 118},
    {209, 118, 205, 115},
    {205, 115, 211, 106},
    {211, 106, 212, 97},
    {212, 97, 231, 97},
    {231, 97, 231, 103},
    {231, 103, 231, 109},
    {231, 109, 232, 111},
    {232, 111, 235, 111},
    {235, 111, 240, 111},
    {240, 111, 240, 116},
    {240, 116, 230, 116},
    {203, 111, 203, 120},
    {203, 120, 203, 133},
    {203, 133, 207, 127},
    {207, 127, 210, 133},
    {210, 133, 204, 138},
    {204, 138, 200, 143},
    {200, 143, 196, 139},
    {196, 139, 198, 134},
    {198, 134, 198, 116},
    {198, 116, 190, 116},
    {190, 116, 190, 111},
    {190, 111, 197, 111},
    {197, 111, 203, 111},
    {222, 132, 228, 122},
    {228, 122, 216, 122},
    {216, 122, 222, 132},
    {197, 94, 206, 104},
    {206, 104, 202, 107},
    {202, 107, 194, 98},
    {194, 98, 197, 94},
    {276, 112, 276, 102},
    {276, 102, 276, 95},
    {276, 95, 282, 95},
    {282, 95, 282, 100},
    {282, 100, 282, 112},
    {282, 112, 290, 112},
    {290, 112, 296, 112},
    {296, 112, 296, 117},
    {296, 117, 290, 117},
    {290, 117, 282, 117},
    {282, 117, 282, 138},
    {282, 138, 282, 144},
    {282, 144, 276, 144},
    {276, 144, 276, 138},
    {276, 138, 276, 117},
    {276, 117, 269, 117},
    {269, 117, 262, 117},
    {262, 117, 262, 112},
    {262, 112, 268, 112},
    {268, 112, 276, 112},
    {259, 112, 259, 121},
    {259, 121, 259, 133},
    {259, 133, 264, 126},
    {264, 126, 268, 131},
    {268, 131, 262, 137},
    {262, 137, 256, 143},
    {256, 143, 253, 139},
    {253, 139, 254, 134},
    {254, 134, 254, 116},
    {254, 116, 245, 117},
    {245, 117, 245, 111},
    {245, 111, 250, 112},
    {250, 112, 259, 112},
    {253, 96, 263, 105},
    {263, 105, 258, 109},
    {258, 109, 250, 98},
    {250, 98, 253, 96}
};

static const startup_outline_segment_t s_startup_line2_segments[] = {
    {42, 117, 51, 118},
    {51, 118, 71, 118},
    {71, 118, 67, 127},
    {67, 127, 61, 137},
    {61, 137, 77, 141},
    {77, 141, 75, 147},
    {75, 147, 57, 140},
    {57, 140, 51, 144},
    {51, 144, 41, 147},
    {41, 147, 37, 143},
    {37, 143, 47, 140},
    {47, 140, 54, 137},
    {54, 137, 46, 123},
    {46, 123, 42, 123},
    {42, 123, 42, 117},
    {65, 117, 60, 113},
    {60, 113, 60, 101},
    {60, 101, 52, 101},
    {52, 101, 51, 110},
    {51, 110, 44, 118},
    {44, 118, 40, 115},
    {40, 115, 46, 106},
    {46, 106, 47, 97},
    {47, 97, 67, 97},
    {67, 97, 66, 103},
    {66, 103, 66, 110},
    {66, 110, 67, 111},
    {67, 111, 70, 111},
    {70, 111, 76, 111},
    {76, 111, 76, 117},
    {76, 117, 65, 117},
    {37, 111, 37, 121},
    {37, 121, 37, 134},
    {37, 134, 42, 128},
    {42, 128, 44, 134},
    {44, 134, 39, 139},
    {39, 139, 34, 145},
    {34, 145, 30, 140},
    {30, 140, 32, 135},
    {32, 135, 32, 117},
    {32, 117, 24, 117},
    {24, 117, 24, 111},
    {24, 111, 31, 111},
    {31, 111, 37, 111},
    {57, 133, 64, 123},
    {64, 123, 51, 123},
    {51, 123, 57, 133},
    {31, 94, 41, 104},
    {41, 104, 37, 107},
    {37, 107, 28, 97},
    {28, 97, 31, 94},
    {114, 113, 114, 102},
    {114, 102, 113, 95},
    {113, 95, 119, 95},
    {119, 95, 119, 100},
    {119, 100, 119, 113},
    {119, 113, 127, 113},
    {127, 113, 134, 112},
    {134, 112, 134, 118},
    {134, 118, 128, 117},
    {128, 117, 119, 117},
    {119, 117, 119, 139},
    {119, 139, 119, 146},
    {119, 146, 113, 146},
    {113, 146, 114, 139},
    {114, 139, 114, 117},
    {114, 117, 106, 117},
    {106, 117, 98, 118},
    {98, 118, 98, 112},
    {98, 112, 105, 113},
    {105, 113, 114, 113},
    {96, 112, 96, 121},
    {96, 121, 96, 134},
    {96, 134, 101, 127},
    {101, 127, 105, 132},
    {105, 132, 98, 138},
    {98, 138, 92, 144},
    {92, 144, 89, 140},
    {89, 140, 90, 135},
    {90, 135, 90, 117},
    {90, 117, 81, 117},
    {81, 117, 81, 112},
    {81, 112, 87, 112},
    {87, 112, 96, 112},
    {90, 95, 99, 105},
    {99, 105, 95, 109},
    {95, 109, 86, 98},
    {86, 98, 90, 95},
    {167, 94, 166, 101},
    {166, 101, 180, 101},
    {180, 101, 188, 101},
    {188, 101, 188, 107},
    {188, 107, 180, 106},
    {180, 106, 166, 106},
    {166, 106, 166, 111},
    {166, 111, 183, 111},
    {183, 111, 183, 121},
    {183, 121, 183, 131},
    {183, 131, 146, 131},
    {146, 131, 146, 121},
    {146, 121, 146, 111},
    {146, 111, 160, 111},
    {160, 111, 160, 100},
    {160, 100, 160, 94},
    {160, 94, 167, 94},
    {177, 126, 177, 117},
    {177, 117, 152, 117},
    {152, 117, 152, 126},
    {152, 126, 177, 126},
    {150, 133, 147, 142},
    {147, 142, 144, 147},
    {144, 147, 139, 144},
    {139, 144, 144, 132},
    {144, 132, 150, 133},
    {184, 133, 191, 144},
    {191, 144, 186, 147},
    {186, 147, 179, 135},
    {179, 135, 184, 133},
    {171, 147, 166, 135},
    {166, 135, 170, 133},
    {170, 133, 175, 140},
    {175, 140, 177, 144},
    {177, 144, 171, 147},
    {157, 147, 153, 136},
    {153, 136, 158, 133},
    {158, 133, 161, 140},
    {161, 140, 163, 144},
    {163, 144, 157, 147},
    {238, 107, 238, 112},
    {238, 112, 238, 118},
    {238, 118, 206, 118},
    {206, 118, 206, 112},
    {206, 112, 206, 107},
    {206, 107, 238, 107},
    {248, 138, 246, 144},
    {246, 144, 242, 146},
    {242, 146, 231, 146},
    {231, 146, 227, 144},
    {227, 144, 226, 141},
    {226, 141, 226, 133},
    {226, 133, 217, 133},
    {217, 133, 213, 142},
    {213, 142, 201, 147},
    {201, 147, 198, 142},
    {198, 142, 206, 140},
    {206, 140, 210, 137},
    {210, 137, 211, 128},
    {211, 128, 232, 128},
    {232, 128, 232, 139},
    {232, 139, 234, 141},
    {234, 141, 240, 141},
    {240, 141, 241, 140},
    {241, 140, 242, 135},
    {242, 135, 248, 138},
    {247, 120, 247, 125},
    {247, 125, 247, 130},
    {247, 130, 241, 130},
    {241, 130, 241, 125},
    {241, 125, 203, 125},
    {203, 125, 203, 130},
    {203, 130, 196, 130},
    {196, 130, 196, 125},
    {196, 125, 196, 120},
    {196, 120, 247, 120},
    {216, 94, 223, 93},
    {223, 93, 225, 99},
    {225, 99, 236, 99},
    {236, 99, 246, 98},
    {246, 98, 246, 103},
    {246, 103, 236, 103},
    {236, 103, 208, 103},
    {208, 103, 198, 103},
    {198, 103, 198, 98},
    {198, 98, 207, 99},
    {207, 99, 218, 99},
    {218, 99, 216, 94},
    {232, 113, 232, 110},
    {232, 110, 212, 110},
    {212, 110, 212, 113},
    {212, 113, 232, 113},
    {278, 140, 272, 140},
    {272, 140, 269, 128},
    {269, 128, 260, 128},
    {260, 128, 257, 140},
    {257, 140, 250, 140},
    {250, 140, 262, 100},
    {262, 100, 267, 100},
    {267, 100, 278, 140},
    {267, 123, 264, 110},
    {264, 110, 265, 110},
    {265, 110, 261, 123},
    {261, 123, 267, 123},
    {296, 140, 289, 140},
    {289, 140, 289, 101},
    {289, 101, 296, 101},
    {296, 101, 296, 140}
};

static void draw_startup_outline_line(int16_t x1, int16_t y1, int16_t x2, int16_t y2, laser_color_t color) {
    int32_t dx_abs = abs((int)x2 - (int)x1);
    int32_t dy_abs = abs((int)y2 - (int)y1);
    int32_t dist = (dx_abs > dy_abs) ? dx_abs : dy_abs;
    int steps = (int)(dist / 2);
    if (steps < 2) steps = 2;
    float dx = (float)(x2 - x1) / (float)steps;
    float dy = (float)(y2 - y1) / (float)steps;
    for (int i = 0; i <= steps; i++) {
        set_galvo_pos_color((int32_t)((float)x1 + dx * (float)i),
                            (int32_t)((float)y1 + dy * (float)i), color);
        delay_us(12U);
    }
}

static void draw_startup_outline_segments(const startup_outline_segment_t *segments, size_t count, laser_color_t color) {
    int16_t last_x = 0;
    int16_t last_y = 0;
    bool have_last = false;
    for (size_t i = 0U; i < count; i++) {
        if (!have_last || (segments[i].x1 != last_x) || (segments[i].y1 != last_y)) {
            move_to(segments[i].x1, segments[i].y1);
        }
        draw_startup_outline_line(segments[i].x1, segments[i].y1, segments[i].x2, segments[i].y2, color);
        last_x = segments[i].x2;
        last_y = segments[i].y2;
        have_last = true;
    }
}

void draw_startup_message(void) {
    static uint8_t s_startup_frame = 0U;

    if (s_startup_frame < 40U) {
        draw_startup_outline_segments(s_startup_line1_segments,
                                      sizeof(s_startup_line1_segments) / sizeof(s_startup_line1_segments[0]),
                                      LASER_CYAN);
    } else {
        draw_startup_outline_segments(s_startup_line2_segments,
                                      sizeof(s_startup_line2_segments) / sizeof(s_startup_line2_segments[0]),
                                      LASER_YELLOW);
    }

    s_startup_frame = (uint8_t)((s_startup_frame + 1U) % 80U);
    set_laser_color(LASER_OFF);
}
void draw_mode_circle(void) {
    const int center_x = PRESET_SHAPE_CENTER_RAW;
    const int center_y = PRESET_SHAPE_CENTER_RAW;
    const int radius = PRESET_SHAPE_CIRCLE_RADIUS_RAW;
    const int steps = 96;
    const float angle_step = 6.2831853f / steps;
    const int16_t first_x = (int16_t)(center_x + radius);
    const int16_t first_y = (int16_t)center_y;
    int16_t start_x = first_x;
    int16_t start_y = first_y;
    move_to_raw((uint16_t)start_x, (uint16_t)start_y);
    set_laser_color(LASER_DRAW_COLOR);
    set_galvo_pos_atomic_color((uint16_t)first_x, (uint16_t)first_y, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US);
    for (int i = 1; i < steps; i++) {
        float angle = (float)i * angle_step;
        uint16_t x = (uint16_t)(center_x + radius * cosf(angle));
        uint16_t y = (uint16_t)(center_y + radius * sinf(angle));
        draw_line_raw((uint16_t)start_x, (uint16_t)start_y, x, y, LASER_DRAW_COLOR);
        start_x = (int16_t)x;
        start_y = (int16_t)y;
    }
    draw_line_raw((uint16_t)start_x, (uint16_t)start_y, (uint16_t)first_x, (uint16_t)first_y, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US);
}

void draw_mode_triangle(void) {
    const float half_width_factor = 0.8660254f;
    const int center_x = PRESET_SHAPE_CENTER_RAW;
    const int center_y = PRESET_SHAPE_CENTER_RAW;
    const int radius = PRESET_SHAPE_TRIANGLE_RADIUS_RAW;
    const uint16_t x1 = (uint16_t)center_x;
    const uint16_t y1 = (uint16_t)(center_y + radius);
    const uint16_t x2 = (uint16_t)(center_x - (int)(radius * half_width_factor));
    const uint16_t y2 = (uint16_t)(center_y - radius / 2);
    const uint16_t x3 = (uint16_t)(center_x + (int)(radius * half_width_factor));
    const uint16_t y3 = y2;
    move_to_raw(x1, y1);
    set_laser_color(LASER_DRAW_COLOR);
    draw_line_raw(x1, y1, x2, y2, LASER_DRAW_COLOR);
    draw_line_raw(x2, y2, x3, y3, LASER_DRAW_COLOR);
    draw_line_raw(x3, y3, x1, y1, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US);
}


void draw_mode_star(void) {
    const int center_x = PRESET_SHAPE_CENTER_RAW;
    const int center_y = PRESET_SHAPE_CENTER_RAW;
    const int outer = 1380;
    const int inner = 560;
    const float full = 6.2831853f;
    uint16_t x[10];
    uint16_t y[10];

    for (int i = 0; i < 10; i++) {
        float a = -1.5707963f + (float)i * full / 10.0f;
        int r = (i & 1) ? inner : outer;
        x[i] = clamp_dac(center_x + (int32_t)((float)r * cosf(a)));
        y[i] = clamp_dac(center_y + (int32_t)((float)r * sinf(a)));
    }

    move_to_raw(x[0], y[0]);
    set_galvo_pos_atomic_color(x[0], y[0], LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US * 2U);

    for (int i = 0; i < 10; i++) {
        int next = (i + 1) % 10;
        draw_line_raw_timed(x[i], y[i], x[next], y[next], LASER_DRAW_COLOR, 18U);
        set_galvo_pos_atomic_color(x[next], y[next], LASER_DRAW_COLOR);
        delay_us(CORNER_DWELL_US);
    }

    /* Repeat the closing side and dwell on the first point so the seam closes visibly. */
    draw_line_raw_timed(x[9], y[9], x[0], y[0], LASER_DRAW_COLOR, 26U);
    draw_line_raw_timed(x[9], y[9], x[0], y[0], LASER_DRAW_COLOR, 26U);
    set_galvo_pos_atomic_color(x[0], y[0], LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US * 3U);
    set_laser_color(LASER_OFF);
}
void draw_mode_heart(void) {
    const int center_x = PRESET_SHAPE_CENTER_RAW;
    const int center_y = PRESET_SHAPE_CENTER_RAW;
    const int steps = 132;
    const float angle_step = 6.2831853f / steps;
    const float scale = PRESET_SHAPE_HEART_SCALE;
    const float t0 = 0.0f;
    const float s0 = sinf(t0);
    const float x_math0 = 16.0f * s0 * s0 * s0;
    const float y_math0 = 13.0f * cosf(t0) - 5.0f * cosf(2.0f * t0) - 2.0f * cosf(3.0f * t0) - cosf(4.0f * t0);
    const uint16_t first_x = (uint16_t)(center_x - y_math0 * scale);
    const uint16_t first_y = (uint16_t)(center_y + x_math0 * scale);
    uint16_t prev_x = first_x;
    uint16_t prev_y = first_y;

    set_laser_color(LASER_OFF);
    move_to_raw(first_x, first_y);
    set_galvo_pos_atomic_color(first_x, first_y, LASER_DRAW_COLOR);
    delay_us(CORNER_DWELL_US);
    for (int i = 1; i < steps; i++) {
        float t = (float)i * angle_step, s = sinf(t);
        float x_math = 16.0f * s * s * s;
        float y_math = 13.0f * cosf(t) - 5.0f * cosf(2.0f * t) - 2.0f * cosf(3.0f * t) - cosf(4.0f * t);
        uint16_t x = (uint16_t)(center_x - y_math * scale);
        uint16_t y = (uint16_t)(center_y + x_math * scale);
        draw_line_raw_timed(prev_x, prev_y, x, y, LASER_DRAW_COLOR, 10U);
        prev_x = x;
        prev_y = y;
    }
    draw_line_raw_timed(prev_x, prev_y, first_x, first_y, LASER_DRAW_COLOR, 10U);
    delay_us(CORNER_DWELL_US);
    set_laser_color(LASER_OFF);
}


void draw_mode_bee(void) {
    const int cx = PRESET_SHAPE_CENTER_RAW;
    const int cy = PRESET_SHAPE_CENTER_RAW;
    const float full = 6.2831853f;

    /*
     * The galvo projection makes the previous bee look like it is flying downward.
     * Draw in bee-local coordinates, then rotate local +X to raw -Y so the projected
     * bee reads as a horizontal flying bee.
     */
#define BEE_X(lx, ly) clamp_dac(cx + (int32_t)(ly))
#define BEE_Y(lx, ly) clamp_dac(cy - (int32_t)(lx))

    /* Main oval body. Local +X is the head direction. */
    {
        const int steps = 72;
        const int rx = 920;
        const int ry = 430;
        uint16_t first_x = BEE_X(rx, 0);
        uint16_t first_y = BEE_Y(rx, 0);
        uint16_t prev_x = first_x;
        uint16_t prev_y = first_y;

        move_to_raw(first_x, first_y);
        set_galvo_pos_atomic_color(first_x, first_y, LASER_YELLOW);
        for (int i = 1; i <= steps; i++) {
            float a = (float)i * full / (float)steps;
            int lx = (int)((float)rx * cosf(a));
            int ly = (int)((float)ry * sinf(a));
            uint16_t x = BEE_X(lx, ly);
            uint16_t y = BEE_Y(lx, ly);
            draw_line_raw_timed(prev_x, prev_y, x, y, LASER_YELLOW, 12U);
            prev_x = x;
            prev_y = y;
        }
    }

    /* Round head. */
    {
        const int hx = 850;
        const int hy = -40;
        const int r = 310;
        const int steps = 44;
        uint16_t first_x = BEE_X(hx + r, hy);
        uint16_t first_y = BEE_Y(hx + r, hy);
        uint16_t prev_x = first_x;
        uint16_t prev_y = first_y;

        move_to_raw(first_x, first_y);
        for (int i = 1; i <= steps; i++) {
            float a = (float)i * full / (float)steps;
            int lx = hx + (int)((float)r * cosf(a));
            int ly = hy + (int)((float)r * sinf(a));
            uint16_t x = BEE_X(lx, ly);
            uint16_t y = BEE_Y(lx, ly);
            draw_line_raw_timed(prev_x, prev_y, x, y, LASER_YELLOW, 12U);
            prev_x = x;
            prev_y = y;
        }
    }

    /* Two wings above the body in bee-local space. */
    for (int wing = 0; wing < 2; wing++) {
        const int steps = 42;
        int wx = (wing == 0) ? -360 : 250;
        int wy = -650;
        int rx = 360;
        int ry = 290;
        uint16_t first_x = BEE_X(wx + rx, wy);
        uint16_t first_y = BEE_Y(wx + rx, wy);
        uint16_t prev_x = first_x;
        uint16_t prev_y = first_y;

        move_to_raw(first_x, first_y);
        for (int i = 1; i <= steps; i++) {
            float a = (float)i * full / (float)steps;
            int lx = wx + (int)((float)rx * cosf(a));
            int ly = wy + (int)((float)ry * sinf(a));
            uint16_t x = BEE_X(lx, ly);
            uint16_t y = BEE_Y(lx, ly);
            draw_line_raw_timed(prev_x, prev_y, x, y, LASER_CYAN, 10U);
            prev_x = x;
            prev_y = y;
        }
    }

    /* Stripes. */
    draw_line_raw_timed(BEE_X(-460, -390), BEE_Y(-460, -390), BEE_X(-460, 390), BEE_Y(-460, 390), LASER_YELLOW, 18U);
    draw_line_raw_timed(BEE_X(-110, -430), BEE_Y(-110, -430), BEE_X(-110, 430), BEE_Y(-110, 430), LASER_YELLOW, 18U);
    draw_line_raw_timed(BEE_X(240, -390), BEE_Y(240, -390), BEE_X(240, 390), BEE_Y(240, 390), LASER_YELLOW, 18U);

    /* Antennae and eyes. */
    draw_line_raw_timed(BEE_X(1010, -250), BEE_Y(1010, -250), BEE_X(1260, -650), BEE_Y(1260, -650), LASER_YELLOW, 12U);
    draw_line_raw_timed(BEE_X(1110, -170), BEE_Y(1110, -170), BEE_X(1460, -520), BEE_Y(1460, -520), LASER_YELLOW, 12U);
    draw_line_raw_timed(BEE_X(1260, -650), BEE_Y(1260, -650), BEE_X(1330, -710), BEE_Y(1330, -710), LASER_YELLOW, 12U);
    draw_line_raw_timed(BEE_X(1460, -520), BEE_Y(1460, -520), BEE_X(1530, -580), BEE_Y(1530, -580), LASER_YELLOW, 12U);

    set_galvo_pos_atomic_color(BEE_X(1010, -90), BEE_Y(1010, -90), LASER_WHITE);
    delay_us(CORNER_DWELL_US * 2U);
    set_galvo_pos_atomic_color(BEE_X(1130, 55), BEE_Y(1130, 55), LASER_WHITE);
    delay_us(CORNER_DWELL_US * 2U);

    /* Tail stinger. */
    draw_line_raw_timed(BEE_X(-920, 0), BEE_Y(-920, 0), BEE_X(-1290, -170), BEE_Y(-1290, -170), LASER_YELLOW, 12U);
    draw_line_raw_timed(BEE_X(-1290, -170), BEE_Y(-1290, -170), BEE_X(-1290, 170), BEE_Y(-1290, 170), LASER_YELLOW, 12U);
    draw_line_raw_timed(BEE_X(-1290, 170), BEE_Y(-1290, 170), BEE_X(-920, 0), BEE_Y(-920, 0), LASER_YELLOW, 12U);

    /* Small legs. */
    draw_line_raw_timed(BEE_X(-500, 360), BEE_Y(-500, 360), BEE_X(-780, 720), BEE_Y(-780, 720), LASER_YELLOW, 10U);
    draw_line_raw_timed(BEE_X(-40, 430), BEE_Y(-40, 430), BEE_X(-190, 820), BEE_Y(-190, 820), LASER_YELLOW, 10U);
    draw_line_raw_timed(BEE_X(430, 340), BEE_Y(430, 340), BEE_X(620, 730), BEE_Y(620, 730), LASER_YELLOW, 10U);

#undef BEE_X
#undef BEE_Y
    set_laser_color(LASER_OFF);
}
void draw_fx_burst(void) {
    static uint16_t phase = 0U;
    const int32_t cx = PRESET_SHAPE_CENTER_RAW;
    const int32_t cy = PRESET_SHAPE_CENTER_RAW;
    const uint16_t cycle = 1680U;
    const int ring_steps = 56;
    const int rays = 14;
    const float full = 6.2831853f;
    laser_color_t ring_colors[3] = {LASER_WHITE, LASER_CYAN, LASER_YELLOW};

    phase = (uint16_t)((phase + 115U) % cycle);

    /* Bright center spark: gives the burst an obvious ignition point. */
    {
        uint16_t spark_radius = (uint16_t)(130U + ((phase / 115U) % 4U) * 45U);
        laser_color_t spark_color = ((phase / 230U) & 1U) ? LASER_WHITE : LASER_YELLOW;
        for (int i = 0; i < 6; i++) {
            float a = ((float)i * full / 6.0f) + ((float)phase * 0.013f);
            uint16_t x = clamp_dac(cx + (int32_t)((float)spark_radius * cosf(a)));
            uint16_t y = clamp_dac(cy + (int32_t)((float)spark_radius * sinf(a)));
            move_to_raw((uint16_t)cx, (uint16_t)cy);
            draw_line_raw_timed((uint16_t)cx, (uint16_t)cy, x, y, spark_color, 5U);
        }
    }

    /* Three expanding rings, staggered in phase, make the effect read as shockwaves. */
    for (int ring = 0; ring < 3; ring++) {
        uint16_t p = (uint16_t)((phase + (uint16_t)(ring * 560U)) % cycle);
        uint16_t radius = (uint16_t)(260U + p);
        laser_color_t color = ring_colors[ring];
        float angle_step = full / (float)ring_steps;
        uint16_t first_x = clamp_dac(cx + (int32_t)radius);
        uint16_t first_y = (uint16_t)cy;

        for (int pass = 0; pass < 2; pass++) {
            uint16_t prev_x = first_x;
            uint16_t prev_y = first_y;

            move_to_raw(first_x, first_y);
            set_galvo_pos_atomic_color(first_x, first_y, color);
            delay_us(CORNER_DWELL_US);

            for (int i = 1; i < ring_steps; i++) {
                float a = (float)i * angle_step;
                uint16_t x = clamp_dac(cx + (int32_t)((float)radius * cosf(a)));
                uint16_t y = clamp_dac(cy + (int32_t)((float)radius * sinf(a)));
                draw_line_raw_timed(prev_x, prev_y, x, y, color, 13U);
                prev_x = x;
                prev_y = y;
            }

            /* Close explicitly to the exact first point and dwell there so the seam is visible. */
            draw_line_raw_timed(prev_x, prev_y, first_x, first_y, color, 13U);
            set_galvo_pos_atomic_color(first_x, first_y, color);
            delay_us(CORNER_DWELL_US * 2U);
        }
    }

    /* Rotating long rays emphasize outward energy. */
    for (int i = 0; i < rays; i++) {
        float a = ((float)i * full / (float)rays) + ((float)phase * 0.010f);
        uint16_t inner_radius = (uint16_t)(300U + (phase % 260U));
        uint16_t outer_radius = (uint16_t)(1450U + (phase % 520U));
        uint16_t inner_x = clamp_dac(cx + (int32_t)((float)inner_radius * cosf(a)));
        uint16_t inner_y = clamp_dac(cy + (int32_t)((float)inner_radius * sinf(a)));
        uint16_t outer_x = clamp_dac(cx + (int32_t)((float)outer_radius * cosf(a)));
        uint16_t outer_y = clamp_dac(cy + (int32_t)((float)outer_radius * sinf(a)));
        laser_color_t color = (i & 1) ? LASER_CYAN : LASER_YELLOW;
        move_to_raw(inner_x, inner_y);
        draw_line_raw_timed(inner_x, inner_y, outer_x, outer_y, color, 6U);
    }

    set_laser_color(LASER_OFF);
}
static void draw_wave_common(bool follow_left_hand) {
    static uint16_t phase = 0U;
    static point_t s_left_heart = {160, 95};
    static point_t s_right_heart = {160, 95};
    point_t target = follow_left_hand ? g_pose_data.hand_l : g_pose_data.hand_r;
    point_t *state = follow_left_hand ? &s_left_heart : &s_right_heart;
    const int steps = 72;
    const float full = 6.2831853f;

    phase = (uint16_t)(phase + 1U);

    if (point_valid(target)) {
        target.x = (int16_t)(CAM_W - target.x);
        state->x = (int16_t)lrintf((float)state->x * 0.62f + (float)target.x * 0.38f);
        state->y = (int16_t)lrintf((float)state->y * 0.62f + (float)target.y * 0.38f);
    }

    int16_t cx = state->x;
    int16_t cy = state->y;
    if (cx < 42) cx = 42;
    if (cx > (CAM_W - 42)) cx = CAM_W - 42;
    if (cy < 42) cy = 42;
    if (cy > (CAM_H - 42)) cy = CAM_H - 42;

    float pulse = 1.0f + 0.16f * sinf((float)phase * 0.20f);
    float scale = 3.00f * pulse;
    laser_color_t color = follow_left_hand ? LASER_MAGENTA : LASER_RED;

    float t0 = 0.0f;
    float s0 = sinf(t0);
    float x_math0 = 16.0f * s0 * s0 * s0;
    float y_math0 = 13.0f * cosf(t0) - 5.0f * cosf(2.0f * t0) - 2.0f * cosf(3.0f * t0) - cosf(4.0f * t0);
    int16_t first_x = (int16_t)lrintf((float)cx + x_math0 * scale);
    int16_t first_y = (int16_t)lrintf((float)cy - y_math0 * scale);
    int16_t prev_x = first_x;
    int16_t prev_y = first_y;

    move_to(first_x, first_y);
    set_galvo_pos_color(first_x, first_y, color);
    delay_us(CORNER_DWELL_US);

    for (int i = 1; i <= steps; i++) {
        float t = (float)i * full / (float)steps;
        float s = sinf(t);
        float x_math = 16.0f * s * s * s;
        float y_math = 13.0f * cosf(t) - 5.0f * cosf(2.0f * t) - 2.0f * cosf(3.0f * t) - cosf(4.0f * t);
        int16_t x = (int16_t)lrintf((float)cx + x_math * scale);
        int16_t y = (int16_t)lrintf((float)cy - y_math * scale);
        draw_line(prev_x, prev_y, x, y, color);
        prev_x = x;
        prev_y = y;
    }

    draw_line(prev_x, prev_y, first_x, first_y, color);
    set_galvo_pos_color(first_x, first_y, color);
    delay_us(CORNER_DWELL_US);


    set_laser_color(LASER_OFF);
}
void draw_fx_wave_left(void) {
    draw_wave_common(true);
}

void draw_fx_wave_right(void) {
    draw_wave_common(false);
}

void draw_fx_heart_pulse(void) {
    static uint16_t phase = 0U;
    const int center_x = PRESET_SHAPE_CENTER_RAW;
    const int center_y = PRESET_SHAPE_CENTER_RAW;
    const int steps = 96;
    const float angle_step = 6.2831853f / (float)steps;
    float pulse = 1.0f + 0.24f * sinf((float)phase * 0.20f);
    float scale = PRESET_SHAPE_HEART_SCALE * pulse;
    laser_color_t color = (phase & 0x10U) ? LASER_MAGENTA : LASER_RED;
    phase = (uint16_t)(phase + 1U);

    float t0 = 0.0f;
    float s0 = sinf(t0);
    float x_math0 = 16.0f * s0 * s0 * s0;
    float y_math0 = 13.0f * cosf(t0) - 5.0f * cosf(2.0f * t0) - 2.0f * cosf(3.0f * t0) - cosf(4.0f * t0);
    uint16_t first_x = (uint16_t)(center_x - y_math0 * scale);
    uint16_t first_y = (uint16_t)(center_y + x_math0 * scale);
    uint16_t prev_x = first_x;
    uint16_t prev_y = first_y;

    move_to_raw(first_x, first_y);
    set_galvo_pos_atomic_color(first_x, first_y, color);
    for (int i = 1; i <= steps; i++) {
        float t = (float)i * angle_step;
        float s = sinf(t);
        float x_math = 16.0f * s * s * s;
        float y_math = 13.0f * cosf(t) - 5.0f * cosf(2.0f * t) - 2.0f * cosf(3.0f * t) - cosf(4.0f * t);
        uint16_t x = (uint16_t)(center_x - y_math * scale);
        uint16_t y = (uint16_t)(center_y + x_math * scale);
        draw_line_raw_timed(prev_x, prev_y, x, y, color, 9U);
        prev_x = x;
        prev_y = y;
    }
    set_laser_color(LASER_OFF);
}

void draw_fx_full_hearts(void) {
    static uint16_t phase = 0U;
    const int centers[][2] = {
        {900, 760}, {1550, 1160}, {2300, 760}, {3080, 1240},
        {1180, 2480}, {2050, 2040}, {2900, 2580}
    };
    const float base_scales[] = {32.0f, 45.0f, 30.0f, 38.0f, 34.0f, 50.0f, 36.0f};
    const int count = (int)(sizeof(centers) / sizeof(centers[0]));
    const int steps = 58;
    const float full = 6.2831853f;

    phase = (uint16_t)(phase + 1U);

    for (int h = 0; h < count; h++) {
        float pulse = 1.0f + 0.18f * sinf((float)phase * 0.16f + (float)h * 0.9f);
        float scale = base_scales[h] * pulse;
        int center_x = centers[h][0] + (int)(80.0f * sinf((float)phase * 0.035f + (float)h));
        int center_y = centers[h][1] + (int)(70.0f * cosf((float)phase * 0.041f + (float)h));
        laser_color_t color = (h & 1) ? LASER_MAGENTA : LASER_RED;

        float t0 = 0.0f;
        float s0 = sinf(t0);
        float x_math0 = 16.0f * s0 * s0 * s0;
        float y_math0 = 13.0f * cosf(t0) - 5.0f * cosf(2.0f * t0) - 2.0f * cosf(3.0f * t0) - cosf(4.0f * t0);
        uint16_t first_x = clamp_dac(center_x - (int32_t)(y_math0 * scale));
        uint16_t first_y = clamp_dac(center_y + (int32_t)(x_math0 * scale));
        uint16_t prev_x = first_x;
        uint16_t prev_y = first_y;

        move_to_raw(first_x, first_y);
        set_galvo_pos_atomic_color(first_x, first_y, color);

        for (int i = 1; i <= steps; i++) {
            float t = (float)i * full / (float)steps;
            float s = sinf(t);
            float x_math = 16.0f * s * s * s;
            float y_math = 13.0f * cosf(t) - 5.0f * cosf(2.0f * t) - 2.0f * cosf(3.0f * t) - cosf(4.0f * t);
            uint16_t x = clamp_dac(center_x - (int32_t)(y_math * scale));
            uint16_t y = clamp_dac(center_y + (int32_t)(x_math * scale));
            draw_line_raw_timed(prev_x, prev_y, x, y, color, 7U);
            prev_x = x;
            prev_y = y;
        }
    }

    set_laser_color(LASER_OFF);
}
void draw_animated_person(void) {
    body_pose_t pose;
    uint32_t seq1 = 0;
    uint32_t seq2 = 0;
    do {
        seq1 = g_pose_seq;
        pose = g_pose_data;
        seq2 = g_pose_seq;
    } while ((seq1 != seq2) || (seq1 & 1U));

    if (pose.head.x == 0 || pose.head.y == 0) {
        set_laser_color(LASER_OFF);
        return;
    }

    /* --- Smoothing (reduce jitter while keeping limb motion visible) --- */
    #define POSE_SMOOTH_ALPHA_HEAD (0.18f)
    #define POSE_SMOOTH_ALPHA_CORE (0.22f)
    #define POSE_SMOOTH_ALPHA_LIMB (0.34f)
    #define POSE_SMOOTH_ALPHA_JOINT (0.40f)
    static bool s_have_pose = false;
    static point_t s_head = {0};
    static point_t s_hand_l = {0}, s_hand_r = {0};
    static point_t s_foot_l = {0}, s_foot_r = {0};
    static point_t s_elbow_l = {0}, s_elbow_r = {0};
    static point_t s_knee_l = {0}, s_knee_r = {0};
    static point_t s_shoulder_l = {0}, s_shoulder_r = {0};
    static point_t s_hip_l = {0}, s_hip_r = {0};

    smooth_update_point(&s_head, pose.head, POSE_SMOOTH_ALPHA_HEAD, s_have_pose);
    smooth_update_point(&s_hand_l, pose.hand_l, POSE_SMOOTH_ALPHA_LIMB, s_have_pose);
    smooth_update_point(&s_hand_r, pose.hand_r, POSE_SMOOTH_ALPHA_LIMB, s_have_pose);
    smooth_update_point(&s_foot_l, pose.foot_l, POSE_SMOOTH_ALPHA_LIMB, s_have_pose);
    smooth_update_point(&s_foot_r, pose.foot_r, POSE_SMOOTH_ALPHA_LIMB, s_have_pose);
    smooth_update_point(&s_elbow_l, pose.elbow_l, POSE_SMOOTH_ALPHA_JOINT, s_have_pose);
    smooth_update_point(&s_elbow_r, pose.elbow_r, POSE_SMOOTH_ALPHA_JOINT, s_have_pose);
    smooth_update_point(&s_knee_l, pose.knee_l, POSE_SMOOTH_ALPHA_JOINT, s_have_pose);
    smooth_update_point(&s_knee_r, pose.knee_r, POSE_SMOOTH_ALPHA_JOINT, s_have_pose);
    smooth_update_point(&s_shoulder_l, pose.shoulder_l, POSE_SMOOTH_ALPHA_CORE, s_have_pose);
    smooth_update_point(&s_shoulder_r, pose.shoulder_r, POSE_SMOOTH_ALPHA_CORE, s_have_pose);
    smooth_update_point(&s_hip_l, pose.hip_l, POSE_SMOOTH_ALPHA_CORE, s_have_pose);
    smooth_update_point(&s_hip_r, pose.hip_r, POSE_SMOOTH_ALPHA_CORE, s_have_pose);
    s_have_pose = true;

    point_t head = s_head;
    point_t shoulder_l = s_shoulder_l;
    point_t shoulder_r = s_shoulder_r;
    point_t hip_l = s_hip_l;
    point_t hip_r = s_hip_r;
    point_t hand_l = s_hand_l;
    point_t hand_r = s_hand_r;
    point_t foot_l = s_foot_l;
    point_t foot_r = s_foot_r;
    point_t elbow_l = s_elbow_l;
    point_t elbow_r = s_elbow_r;
    point_t knee_l = s_knee_l;
    point_t knee_r = s_knee_r;

    /* Flip the camera pose horizontally to match the projected left/right direction. */
    #define MIRROR_POSE_X (1)
    if (MIRROR_POSE_X) {
        if (point_valid(head)) head.x = (int16_t)(CAM_W - head.x);
        if (point_valid(shoulder_l)) shoulder_l.x = (int16_t)(CAM_W - shoulder_l.x);
        if (point_valid(shoulder_r)) shoulder_r.x = (int16_t)(CAM_W - shoulder_r.x);
        if (point_valid(hip_l)) hip_l.x = (int16_t)(CAM_W - hip_l.x);
        if (point_valid(hip_r)) hip_r.x = (int16_t)(CAM_W - hip_r.x);
        if (point_valid(hand_l)) hand_l.x = (int16_t)(CAM_W - hand_l.x);
        if (point_valid(hand_r)) hand_r.x = (int16_t)(CAM_W - hand_r.x);
        if (point_valid(foot_l)) foot_l.x = (int16_t)(CAM_W - foot_l.x);
        if (point_valid(foot_r)) foot_r.x = (int16_t)(CAM_W - foot_r.x);
        if (point_valid(elbow_l)) elbow_l.x = (int16_t)(CAM_W - elbow_l.x);
        if (point_valid(elbow_r)) elbow_r.x = (int16_t)(CAM_W - elbow_r.x);
        if (point_valid(knee_l)) knee_l.x = (int16_t)(CAM_W - knee_l.x);
        if (point_valid(knee_r)) knee_r.x = (int16_t)(CAM_W - knee_r.x);
    }

    /* --- Build torso references --- */
    int16_t head_x = head.x;
    int16_t head_y = head.y;

    point_t shoulder_c = {0};
    if (shoulder_l.x != 0 && shoulder_r.x != 0) {
        shoulder_c.x = (int16_t)((shoulder_l.x + shoulder_r.x) / 2);
        shoulder_c.y = (int16_t)((shoulder_l.y + shoulder_r.y) / 2);
    } else if (shoulder_l.x != 0) {
        shoulder_c = shoulder_l;
    } else if (shoulder_r.x != 0) {
        shoulder_c = shoulder_r;
    } else {
        shoulder_c.x = head_x;
        shoulder_c.y = (int16_t)LC_MIN((int32_t)CAM_H, (int32_t)head_y + 30);
    }

    point_t hip_c = {0};
    if (hip_l.x != 0 && hip_r.x != 0) {
        hip_c.x = (int16_t)((hip_l.x + hip_r.x) / 2);
        hip_c.y = (int16_t)((hip_l.y + hip_r.y) / 2);
    } else if (hip_l.x != 0) {
        hip_c = hip_l;
    } else if (hip_r.x != 0) {
        hip_c = hip_r;
    } else {
        hip_c.x = shoulder_c.x;
        hip_c.y = (int16_t)LC_MIN((int32_t)CAM_H, (int32_t)shoulder_c.y + 70);
    }

    /* Height estimate for proportions */
    int16_t feet_y = 0;
    if (foot_l.y != 0) feet_y = foot_l.y;
    if (foot_r.y != 0) feet_y = (feet_y == 0) ? foot_r.y : (int16_t)LC_MAX(feet_y, foot_r.y);
    if (feet_y == 0) feet_y = (int16_t)LC_MIN((int32_t)CAM_H, (int32_t)hip_c.y + 90);

    int32_t height = (int32_t)feet_y - (int32_t)head_y;
    if (height < 90) height = 90;
    if (height > 240) height = 240;

    int16_t head_r = (int16_t)LC_MAX(10, (int16_t)(height / 12));
    if (shoulder_l.x != 0 && shoulder_r.x != 0) {
        int16_t shoulder_span = (int16_t)abs((int)shoulder_r.x - (int)shoulder_l.x);
        if (shoulder_span > 0) head_r = (int16_t)LC_MAX(head_r, (int16_t)LC_MAX(10, shoulder_span / 4));
    }

    /* Infer missing elbows/knees if needed */
    if (elbow_l.x == 0 && hand_l.x != 0 && shoulder_l.x != 0) {
        elbow_l.x = (int16_t)((shoulder_l.x + hand_l.x) / 2);
        elbow_l.y = (int16_t)((shoulder_l.y + hand_l.y) / 2);
    }
    if (elbow_r.x == 0 && hand_r.x != 0 && shoulder_r.x != 0) {
        elbow_r.x = (int16_t)((shoulder_r.x + hand_r.x) / 2);
        elbow_r.y = (int16_t)((shoulder_r.y + hand_r.y) / 2);
    }
    if (knee_l.x == 0 && foot_l.x != 0 && hip_l.x != 0) {
        knee_l.x = (int16_t)((hip_l.x + foot_l.x) / 2);
        knee_l.y = (int16_t)((hip_l.y + foot_l.y) / 2);
    }
    if (knee_r.x == 0 && foot_r.x != 0 && hip_r.x != 0) {
        knee_r.x = (int16_t)((hip_r.x + foot_r.x) / 2);
        knee_r.y = (int16_t)((hip_r.y + foot_r.y) / 2);
    }

    /* Reject implausible limb jumps so occasional bad landmarks do not create diagonal cross-body strokes. */
    {
        int16_t arm_segment_max = (int16_t)LC_MAX(28, height / 3);
        int16_t arm_chain_max = (int16_t)LC_MAX(44, (height * 3) / 5);
        int16_t leg_segment_max = (int16_t)LC_MAX(34, height / 2);
        int16_t leg_chain_max = (int16_t)LC_MAX(56, (height * 4) / 5);
        int16_t arm_cross_tolerance = CAM_W;
        int16_t leg_cross_tolerance = CAM_W;

        sanitize_limb_chain(shoulder_l, &elbow_l, &hand_l, shoulder_c.x, true,
                            arm_segment_max, arm_chain_max, arm_cross_tolerance);
        sanitize_limb_chain(shoulder_r, &elbow_r, &hand_r, shoulder_c.x, false,
                            arm_segment_max, arm_chain_max, arm_cross_tolerance);
        sanitize_limb_chain(hip_l, &knee_l, &foot_l, hip_c.x, true,
                            leg_segment_max, leg_chain_max, leg_cross_tolerance);
        sanitize_limb_chain(hip_r, &knee_r, &foot_r, hip_c.x, false,
                            leg_segment_max, leg_chain_max, leg_cross_tolerance);
    }

    if (!point_valid(knee_l) && point_valid(hip_l) && point_valid(foot_l)) {
        knee_l.x = (int16_t)((hip_l.x + foot_l.x) / 2);
        knee_l.y = (int16_t)((hip_l.y + foot_l.y) / 2);
    }
    if (!point_valid(knee_r) && point_valid(hip_r) && point_valid(foot_r)) {
        knee_r.x = (int16_t)((hip_r.x + foot_r.x) / 2);
        knee_r.y = (int16_t)((hip_r.y + foot_r.y) / 2);
    }
    if (!point_valid(elbow_l) && point_valid(shoulder_l) && point_valid(hand_l)) {
        elbow_l.x = (int16_t)((shoulder_l.x + hand_l.x) / 2);
        elbow_l.y = (int16_t)((shoulder_l.y + hand_l.y) / 2);
    }
    if (!point_valid(elbow_r) && point_valid(shoulder_r) && point_valid(hand_r)) {
        elbow_r.x = (int16_t)((shoulder_r.x + hand_r.x) / 2);
        elbow_r.y = (int16_t)((shoulder_r.y + hand_r.y) / 2);
    }

    point_t hand_draw_l = hand_l;
    point_t hand_draw_r = hand_r;
    point_t foot_draw_l = foot_l;
    point_t foot_draw_r = foot_r;
    point_t hand_highlight_l = hand_l;
    point_t hand_highlight_r = hand_r;
    point_t foot_highlight_l = foot_l;
    point_t foot_highlight_r = foot_r;
    int16_t head_rx = (int16_t)LC_MAX(8, (head_r * 4) / 5);
    int16_t head_ry = (int16_t)LC_MAX((int32_t)(head_rx + 3), (int32_t)((head_r * 6) / 5));
    {
        int16_t forearm_min_extra = (int16_t)LC_MAX(6, height / 20);
        int16_t forearm_max_extra = (int16_t)LC_MAX(forearm_min_extra, height / 11);
        int16_t lower_leg_min_extra = (int16_t)LC_MAX(4, height / 32);
        int16_t lower_leg_max_extra = (int16_t)LC_MAX(lower_leg_min_extra, height / 16);
        hand_draw_l = extend_distal_endpoint(shoulder_l, elbow_l, hand_l, 1.36f, forearm_min_extra, forearm_max_extra);
        hand_draw_r = extend_distal_endpoint(shoulder_r, elbow_r, hand_r, 1.36f, forearm_min_extra, forearm_max_extra);
        foot_draw_l = extend_distal_endpoint(hip_l, knee_l, foot_l, 1.18f, lower_leg_min_extra, lower_leg_max_extra);
        foot_draw_r = extend_distal_endpoint(hip_r, knee_r, foot_r, 1.18f, lower_leg_min_extra, lower_leg_max_extra);
        if (!point_valid(hand_highlight_l)) hand_highlight_l = hand_draw_l;
        if (!point_valid(hand_highlight_r)) hand_highlight_r = hand_draw_r;
        if (!point_valid(foot_highlight_l)) foot_highlight_l = foot_draw_l;
        if (!point_valid(foot_highlight_r)) foot_highlight_r = foot_draw_r;
    }

    /* --- Draw (more anatomical) --- */
    draw_head_outline(head_x, head_y, head_rx, head_ry);

    /* Neck/upper torso */
    point_t neck_base = { head_x, (int16_t)(head_y + head_ry) };
    draw_segment_if_valid(neck_base, shoulder_c, LASER_DRAW_COLOR, CORNER_DWELL_US);

    /* Shoulder line */
    if (shoulder_l.x != 0 && shoulder_r.x != 0) {
        draw_segment_if_valid(shoulder_l, shoulder_r, LASER_DRAW_COLOR, CORNER_DWELL_US);
    }

    /* Torso center line */
    draw_segment_if_valid(shoulder_c, hip_c, LASER_DRAW_COLOR, CORNER_DWELL_US);

    /* Hip line */
    if (hip_l.x != 0 && hip_r.x != 0) {
        draw_segment_if_valid(hip_l, hip_r, LASER_DRAW_COLOR, CORNER_DWELL_US);
    }

    /* Arms */
    draw_limb_chain_resilient(shoulder_l, elbow_l, hand_draw_l, LASER_DRAW_COLOR, CORNER_DWELL_US);
    draw_limb_chain_resilient(shoulder_r, elbow_r, hand_draw_r, LASER_DRAW_COLOR, CORNER_DWELL_US);

    /* Legs */
    draw_limb_chain_resilient(hip_l, knee_l, foot_draw_l, LASER_DRAW_COLOR, CORNER_DWELL_US);
    draw_limb_chain_resilient(hip_r, knee_r, foot_draw_r, LASER_DRAW_COLOR, CORNER_DWELL_US);

    /* Make articulated joints easier to perceive on the projected stickman. */
    highlight_joint(shoulder_l, 45U, 3U);
    highlight_joint(shoulder_r, 45U, 3U);
    highlight_joint(elbow_l, 35U, 2U);
    highlight_joint(elbow_r, 35U, 2U);
    highlight_joint(hand_highlight_l, 35U, 2U);
    highlight_joint(hand_highlight_r, 35U, 2U);
    highlight_joint(hip_l, 45U, 3U);
    highlight_joint(hip_r, 45U, 3U);
    highlight_joint(knee_l, 35U, 2U);
    highlight_joint(knee_r, 35U, 2U);
    highlight_joint(foot_highlight_l, 35U, 2U);
    highlight_joint(foot_highlight_r, 35U, 2U);

    set_laser_color(LASER_OFF);
}































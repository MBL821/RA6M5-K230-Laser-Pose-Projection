/*
 * laser_control.h
 * 模块功能: 激光与振镜控制，负责所有图形的绘制
 */

#ifndef LASER_CONTROL_H_
#define LASER_CONTROL_H_

#include "hal_data.h"
#include <stdbool.h>
#include <stdint.h>

/* 激光颜色控制枚�?*/
typedef enum e_laser_color {
    LASER_OFF = 0,
    LASER_RED = 1,
    LASER_GREEN = 2,
    LASER_BLUE = 4,
    LASER_YELLOW = LASER_RED | LASER_GREEN,
    LASER_MAGENTA = LASER_RED | LASER_BLUE,
    LASER_CYAN = LASER_GREEN | LASER_BLUE,
    LASER_WHITE = 7
} laser_color_t;

// 姿态数据结构体
typedef struct st_point {
    int16_t x;
    int16_t y;
} point_t;

typedef struct st_body_pose {
    point_t head;
    point_t hand_l;
    point_t hand_r;
    point_t foot_l;
    point_t foot_r;
    point_t elbow_l;
    point_t elbow_r;
    point_t knee_l;
    point_t knee_r;
    point_t shoulder_l;
    point_t shoulder_r;
    point_t hip_l;
    point_t hip_r;
} body_pose_t;

// 全局姿态数据，由协议模块写入，由本模块读取
extern volatile body_pose_t g_pose_data;
extern volatile bool g_pose_updated;
extern volatile uint32_t g_pose_seq;

/* 公共接口函数 */
void laser_control_init(void);
void set_laser_color(laser_color_t color);
void laser_standby_pos(void);
void laser_set_draw_color(laser_color_t color);
laser_color_t laser_get_draw_color(void);
void laser_cycle_draw_color(void);

// 核心绘图函数
void draw_startup_message(void);
void draw_animated_person(void);
void draw_mode_circle(void);
void draw_mode_triangle(void);
void draw_mode_star(void);
void draw_mode_heart(void);
void draw_mode_bee(void);
void draw_fx_burst(void);
void draw_fx_wave_left(void);
void draw_fx_wave_right(void);
void draw_fx_heart_pulse(void);
void draw_fx_full_hearts(void);

#endif /* LASER_CONTROL_H_ */



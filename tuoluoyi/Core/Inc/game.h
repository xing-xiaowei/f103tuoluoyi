#ifndef __GAME_H__
#define __GAME_H__
#include "stdint.h"

//宏定义
#define LEFT_BOUNDARY 5
#define RIGHT_BOUNDARY 122
#define TOP_BOUNDARY 5
#define BOTTOM_BOUNDARY 58

#define ball_r 5
#define bean_r 2

#define ball_speed_can 1.8f
#define car_speed_can 2.1f

#define bean_x_min 10
#define bean_x_max 118
#define bean_y_min 10
#define bean_y_max 54


//结构体声明
typedef struct __attribute__((aligned(4)))
{
    int rank;
    float speed;
    float x;
    float y;
    int w;
    int h;
}obstacle_car;

//参数声明
extern uint8_t flag;
extern int score;
extern float x_roll, y_pitch;
extern float dt;


//函数定义
void game_eat_bean(void);
void game_elude_car_init(void);
void game_elude_car(void);

#endif

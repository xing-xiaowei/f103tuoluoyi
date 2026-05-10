#include "game.h"
#include "mpu6050.h"
#include "oled.h"
#include "main.h"
#include "stdlib.h"
#include "string.h"
#include "stdio.h"

//---------------参数定义--------------------//
//障碍汽车参数
static obstacle_car car1;
static obstacle_car car2;
static obstacle_car car3;
//小球参数
static int ball_x, ball_y;
static int bean_x=0;
static int bean_y=0;
int score=-1;
static char buff[16];
//小球参数
static int car_x=0;
static int car_y=0;
static int car_w=10;
static int car_h=8;
static int game_time=0;

uint32_t game_start_time;
uint8_t flag=0;
//姿态角度
float x_roll=0.0f;
float y_pitch=0.0f;
//采样时间
float dt=0.010f;

//---------------函数定义--------------------//
//算法实现函数
static uint8_t RandomInt(uint8_t min, uint8_t max)
{
    return rand()%(max-min+1)+min;
}

//球形碰撞检测
static int check_circle_distance_sq(int x1, int y1, int x2, int y2)
{
    int dx = x1 - x2;
    int dy = y1 - y2;
    return dx * dx + dy * dy;
}

//矩形碰撞检测
static int check_rectangle_distance(int x1, int y1,int w1,int h1, int x2, int y2,int w2,int h2)
{
    return (x1<x2+w2&&x1+w1>x2&&y1<y2+h2&&y1+h1>y2);
}

//检查并更新障碍汽车位置
static void check_and_update_ob_car(obstacle_car *car)
{
    car->x -= car->speed;            

    if (car->x  <= LEFT_BOUNDARY) {     
        car->x = RIGHT_BOUNDARY;            
        car->speed = (float)(RandomInt(6, 20)) / 10.0f; 
    }
}

//小球位置更新
static void update_ball_position(void)
{
    ball_x=(int)(x_roll*ball_speed_can+64);
    ball_y=(int)(y_pitch*ball_speed_can+32);
    if(ball_x<LEFT_BOUNDARY) ball_x=LEFT_BOUNDARY;
    if(ball_x>RIGHT_BOUNDARY) ball_x=RIGHT_BOUNDARY;
    if(ball_y<TOP_BOUNDARY) ball_y=TOP_BOUNDARY;
    if(ball_y>BOTTOM_BOUNDARY) ball_y=BOTTOM_BOUNDARY;
}

//汽车位置更新
static void update_car_position(void)
{
    car_x=(int)(x_roll*car_speed_can+5);
    car_y=(int)(y_pitch*car_speed_can+28);
    if(car_x<LEFT_BOUNDARY) car_x=LEFT_BOUNDARY;
    if(car_x>RIGHT_BOUNDARY) car_x=RIGHT_BOUNDARY;
    if(car_y<TOP_BOUNDARY) car_y=TOP_BOUNDARY;
    if(car_y>BOTTOM_BOUNDARY) car_y=BOTTOM_BOUNDARY;
}



//吃豆子游戏
void game_eat_bean(void)
{
    //获取原始数据与姿态
    MPU6050_process();
    MPU6050_Cal_pose(&x_roll,&y_pitch);

    //小球位置计算
    update_ball_position();
    
    //检查是否吃到了豆子并生成新的豆子
    if(check_circle_distance_sq(ball_x, ball_y, bean_x, bean_y)<=7*7||score==-1){
        score++;
        bean_x=RandomInt(bean_x_min,bean_x_max);
        bean_y=RandomInt(bean_y_min,bean_y_max);
    }

    //绘制小球与豆子
    OLED_NewFrame();
    OLED_DrawCircle(ball_x, ball_y, ball_r, OLED_COLOR_NORMAL);
    OLED_DrawFilledCircle(bean_x, bean_y, bean_r, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 0, "score:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%d", score);
    OLED_PrintASCIIString(35, 0, buff, &afont8x6, OLED_COLOR_NORMAL);
    OLED_ShowFrame();

    HAL_Delay(10);
}

//躲避汽车游戏
void game_elude_car_init(void)
{
    car1.rank = 1;
    car1.speed = (float)(RandomInt(6, 20)) / 10.0f;
    car1.x = 109.0f;
    car1.y = 7.0f;
    car1.w = 12;
    car1.h = 10;

    car2.rank = 2;
    car2.speed = (float)(RandomInt(6, 20)) / 10.0f;    
    car2.x = 109.0f;
    car2.y = 25.0f;
    car2.w = 12;
    car2.h = 10;

    car3.rank = 3;
    car3.speed = (float)(RandomInt(6, 20)) / 10.0f;
    car3.x = 109.0f;
    car3.y = 43.0f;
    car3.w = 12;
    car3.h = 10;

    game_start_time = HAL_GetTick();
}

void game_elude_car(void)
{
    //获取原始数据与姿态
    MPU6050_process();
    MPU6050_Cal_pose(&x_roll,&y_pitch);

    //计算游戏时间
    uint32_t game_time = HAL_GetTick() - game_start_time;
    uint32_t game_time_seconds = (game_time / 1000)%60;
    uint32_t game_time_minutes = (game_time/1000)/60;
    char time_buf[6];
    time_buf[0] = '0' + (game_time_minutes / 10);
    time_buf[1] = '0' + (game_time_minutes % 10);
    time_buf[2] = ':';
    time_buf[3] = '0' + (game_time_seconds / 10);
    time_buf[4] = '0' + (game_time_seconds % 10);
    time_buf[5] = '\0';

    //汽车位置计算
    update_car_position();

    //检查是否撞到了汽车
    if(check_rectangle_distance(car_x, car_y, car_w, car_h, car1.x, car1.y, car1.w, car1.h)||
        check_rectangle_distance(car_x, car_y, car_w, car_h, car2.x, car2.y, car2.w, car2.h)||
        check_rectangle_distance(car_x, car_y, car_w, car_h, car3.x, car3.y, car3.w, car3.h)){
        flag=1;
    }

    //更新障碍汽车位置
    check_and_update_ob_car(&car1);
    check_and_update_ob_car(&car2);
    check_and_update_ob_car(&car3);

    //绘制游戏场景
    if(flag==0){
    OLED_NewFrame();
    //绘制路线
    OLED_DrawLine(0,6,127,6,OLED_COLOR_NORMAL);
    OLED_DrawLine(0,21,21,21,OLED_COLOR_NORMAL);
    OLED_DrawLine(42,21,63,21,OLED_COLOR_NORMAL);
    OLED_DrawLine(84,21,105,21,OLED_COLOR_NORMAL);

    OLED_DrawLine(0,39,21,39,OLED_COLOR_NORMAL);
    OLED_DrawLine(42,39,63,39,OLED_COLOR_NORMAL);
    OLED_DrawLine(84,39,105,39,OLED_COLOR_NORMAL);

    //绘制汽车
    OLED_DrawRectangle(car_x, car_y, car_w, car_h, OLED_COLOR_NORMAL);
    //绘制障碍汽车
    OLED_DrawFilledRectangle((int)(car1.x + 0.5f), (int)(car1.y + 0.5f), car1.w, car1.h, OLED_COLOR_NORMAL);
    OLED_DrawFilledRectangle((int)(car2.x + 0.5f), (int)(car2.y + 0.5f), car2.w, car2.h, OLED_COLOR_NORMAL);
    OLED_DrawFilledRectangle((int)(car3.x + 0.5f), (int)(car3.y + 0.5f), car3.w, car3.h, OLED_COLOR_NORMAL);
    //绘制游戏时间
    OLED_PrintASCIIString(0, 0, time_buf, &afont8x6, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    }else{
        OLED_NewFrame();
        OLED_PrintASCIIString(0, 0, "game over", &afont8x6, OLED_COLOR_NORMAL);
        OLED_ShowFrame();
    }
    HAL_Delay(10);
}

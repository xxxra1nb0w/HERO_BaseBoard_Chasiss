/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       shoot_task.c/h
  * @brief      射击功能.
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "shoot_task.h"
#include "chassis_task.h"
#include "main.h"

#include "cmsis_os.h"

//#include "bsp_laser.h"
#include "bsp_servo_pwm.h"
#include "arm_math.h"
#include "user_lib.h"
#include "referee.h"

#include "CAN_receive.h"
#include "gimbal_behaviour.h"
#include "detect_task.h"
#include "pid.h"
#include "tim.h"
#include "stm32.h"
#include "vision_task.h"

// 开启发弹摩擦轮
#define shoot_fric(speed, add)                                    \
    do                                                            \
    {                                                             \
        if (speed == 0)                                           \
        {                                                         \
            shoot_control.fric_left_speed_set = 0;                \
            shoot_control.fric_right_speed_set = 0;               \
            shoot_control.fric_bleft_speed_set = 0;               \
            shoot_control.fric_bright_speed_set = 0;              \
        }                                                         \
        else                                                      \
        {                                                         \
            shoot_control.fric_left_speed_set = speed;            \
            shoot_control.fric_right_speed_set = -speed;          \
            shoot_control.fric_bleft_speed_set = (speed + add);   \
            shoot_control.fric_bright_speed_set = -(speed + add); \
        }                                                         \
    } while (0)

#define FIRST_SPEED 5300 // 15度 // PC前
#define ADD_SPEED 300
// #define FIRST_SPEED 5150 // 最后一场打山科
// #define ADD_SPEED 250
// #define FIRST_SPEED 5000 // 25度 3.22中午2点打北科
// #define ADD_SPEED 160
// #define FIRST_SPEED 5200 // 15度 // PC前
// #define ADD_SPEED 300
// #define FIRST_SPEED 5800
// #define ADD_SPEED 400
// #define FIRST_SPEED 5020 // 预检录上午
// #define ADD_SPEED 210

#define trigger_motor(speed) shoot_control.trigger_speed_set = speed // 开启拨弹电机
#define third_fric(speed) shoot_control.fric_b_speed_set = -speed    // 开启二级拨弹电机
// 行程开关IO
#define BUTTEN_TRIG_PIN HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)
#define TURN_TRIGGER_TIME 25  // 拨弹时间
#define TURN_TRIGGER_SPEED 40 // 拨弹速度

//static void shoot_init(void);
///**
// * @brief          摩擦轮模式切换
// * @param[in]      void
// * @retval         void
// */
//static void shoot_set_mode(void);
///**
// * @brief          电机速度计算
// * @param[in]      void
// * @retval         void
// */
//static void shoot_control_loop(void);
///**
// * @brief          射击数据更新
// * @param[in]      void
// * @retval         void
// */
//static void shoot_feedback_update(void);
///**
// * @brief          卡弹拨盘回拨
// * @param[in]      void
// * @retval         void
// */
//static void trigger_motor_turn_back(void);

int16_t limitnb = 0, a = 0, hh = 0;
extern gimbal_control_t gimbal_control;
shoot_control_t shoot_control; // 射击数据
int16_t s_can_set_current = 0, left_can_set_current = 0, right_can_set_current = 0, bleft_can_set_current = 0, bright_can_set_current = 0, trigger_can_set_current = 0;
fp32 last_speed;
uint8_t shoot_allow_flag = 0, success_flag = 0;
int16_t tim = 0;
fp32 q, w, e, r;
extern int8_t STUCK;
extern TickType_t xTickCount;

/**
 * @brief          射击任务
 * @param[in]      void-
 * @retval         返回can控制值
 */
void shoot_task(void const *pvParameters)
{
    vTaskDelay(SHOOT_TASK_INIT_TIME);
//    shoot_init();
    while (1)
    {
//        shoot_set_mode();
//        shoot_feedback_update();
//        shoot_control_loop(); // 设置发弹控制量
//        //			  if (!(toe_is_error(FRIC_LEFT_MOTOR_TOE) && toe_is_error(FRIC_RIGHT_MOTOR_TOE) && toe_is_error(FRIC_BLEFT_MOTOR_TOE) && toe_is_error(FRIC_BRIGHT_MOTOR_TOE)))
//        //        {
//        if (toe_is_error(DBUS_TOE))
//        {
//            //            CAN_cmd_shoot(0, 0, 0, 0);
//            servo_pwm_set(0, 0);
//        }
//        else
//        {
//            //            CAN_cmd_shoot(left_can_set_current, right_can_set_current, bleft_can_set_current, bright_can_set_current);
//            //            CAN_cmd_trigger(trigger_can_set_current, 0, 0, 0);
//        }
//        //        }
        vTaskDelay(SHOOT_CONTROL_TIME_MS);
    }
}

///**
// * @brief          射击初始化，初始化PID，遥控器指针，电机指针
// * @param[in]      void
// * @retval         返回空
// */
//void shoot_init(void)
//{
//    // 电机PID参数初始化
//    static const fp32 Trigger_speed_pid[3] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
//    static const fp32 fric_b_pid[3] = {FRIC_S_MOTOR_SPEED_PID_KP, FRIC_S_MOTOR_SPEED_PID_KI, FRIC_S_MOTOR_SPEED_PID_KD};
//    static const fp32 fric_left_pid[3] = {FRIC_LEFT_MOTOR_SPEED_PID_KP, FRIC_LEFT_MOTOR_SPEED_PID_KI, FRIC_LEFT_MOTOR_SPEED_PID_KD};
//    static const fp32 fric_right_pid[3] = {FRIC_RIGHT_MOTOR_SPEED_PID_KP, FRIC_RIGHT_MOTOR_SPEED_PID_KI, FRIC_RIGHT_MOTOR_SPEED_PID_KD};
//    static const fp32 fric_bleft_pid[3] = {FRIC_BLEFT_MOTOR_SPEED_PID_KP, FRIC_BLEFT_MOTOR_SPEED_PID_KI, FRIC_BLEFT_MOTOR_SPEED_PID_KD};
//    static const fp32 fric_bright_pid[3] = {FRIC_BRIGHT_MOTOR_SPEED_PID_KP, FRIC_BRIGHT_MOTOR_SPEED_PID_KI, FRIC_BRIGHT_MOTOR_SPEED_PID_KD};

//    //		static const fp32 fric_left2_pid[3] = {FRIC_LEFT2_MOTOR_SPEED_PID_KP, FRIC_LEFT2_MOTOR_SPEED_PID_KI, FRIC_LEFT2_MOTOR_SPEED_PID_KD};
//    //		static const fp32 fric_right2_pid[3] = {FRIC_RIGHT2_MOTOR_SPEED_PID_KP, FRIC_RIGHT2_MOTOR_SPEED_PID_KI, FRIC_RIGHT2_MOTOR_SPEED_PID_KD};
//    shoot_control.shoot_data = get_shoot_data_point();
//    // 遥控器指针
//    shoot_control.shoot_rc = get_remote_control_point();
//    // 电机指针
//    shoot_control.trigger_motor_measure = get_trigger_motor_measure_point();
//    shoot_control.fric_b_motor_measure = get_can_2006_measure_point();
//    shoot_control.fric_left_motor_measure = get_can_3508_left_measure_point();
//    shoot_control.fric_right_motor_measure = get_can_3508_right_measure_point();
//    shoot_control.fric_bleft_motor_measure = get_can_3508_bleft_measure_point();
//    shoot_control.fric_bright_motor_measure = get_can_3508_bright_measure_point();
//    // 初始化PID
//    PID_init(&shoot_control.trigger_pid, PID_POSITION, Trigger_speed_pid, TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
//    PID_init(&shoot_control.bullet_pid, PID_POSITION, fric_b_pid, FRIC_S_MOTOR_SPEED_PID_MAX_OUT, FRIC_S_MOTOR_SPEED_PID_MAX_IOUT);
//    PID_init(&shoot_control.fric_left_pid, PID_POSITION, fric_left_pid, FRIC_LEFT_MOTOR_SPEED_PID_MAX_OUT, FRIC_LEFT_MOTOR_SPEED_PID_MAX_IOUT);
//    PID_init(&shoot_control.fric_right_pid, PID_POSITION, fric_right_pid, FRIC_RIGHT_MOTOR_SPEED_PID_MAX_OUT, FRIC_RIGHT_MOTOR_SPEED_PID_MAX_IOUT);
//    PID_init(&shoot_control.fric_bleft_pid, PID_POSITION, fric_bleft_pid, FRIC_BLEFT_MOTOR_SPEED_PID_MAX_OUT, FRIC_BLEFT_MOTOR_SPEED_PID_MAX_IOUT);
//    PID_init(&shoot_control.fric_bright_pid, PID_POSITION, fric_bright_pid, FRIC_BRIGHT_MOTOR_SPEED_PID_MAX_OUT, FRIC_BRIGHT_MOTOR_SPEED_PID_MAX_IOUT);

//    //		PID_init(&shoot_control.fric_left_pid, PID_POSITION, fric_left_pid, FRIC_LEFT_MOTOR_SPEED_PID_MAX_OUT, FRIC_LEFT_MOTOR_SPEED_PID_MAX_IOUT);
//    //		PID_init(&shoot_control.fric_right_pid, PID_POSITION, fric_right_pid, FRIC_RIGHT_MOTOR_SPEED_PID_MAX_OUT, FRIC_RIGHT_MOTOR_SPEED_PID_MAX_IOUT);
//    // 更新数据
//    shoot_control.shoot_flag = 0;
//    shoot_control.shoot_continu_flag = 0;
//    shoot_control.stuck_flag = 0;
//    shoot_control.reverse_time = 0;
//    shoot_control.shoot_time = 150;
//    shoot_control.last_bullet_number = shoot_control.bullet_number = 0;
//    shoot_control.stuck_trigger_flag = 0;

//    shoot_control.trigger_given_current = 0;
//    shoot_control.trigger_speed = 0.0f;
//    shoot_control.trigger_speed_set = 0.0f;
//    shoot_control.fric_b_speed = 0.0f;
//    shoot_control.fric_b_speed_set = 0.0f;
//    shoot_control.fric_left_speed = 0.0f;
//    shoot_control.fric_left_speed_set = 0.0f;
//    shoot_control.fric_right_speed = 0.0f;
//    shoot_control.fric_right_speed_set = 0.0f;
//    shoot_control.fric_bleft_speed = 0.0f;
//    shoot_control.fric_bleft_speed_set = 0.0f;
//    shoot_control.fric_bright_speed = 0.0f;
//    shoot_control.fric_bright_speed_set = 0.0f;

//    shoot_control.trigger_angle = 0;
//    shoot_control.trigger_angle_set = shoot_control.trigger_angle;

//    shoot_control.turn_trigger_time = TURN_TRIGGER_TIME;
//    shoot_control.turn_trigger_speed = TURN_TRIGGER_SPEED;
//    shoot_control.first_speed = FIRST_SPEED;
//    shoot_control.add_speed = ADD_SPEED;
//}
///**
// * @brief          射击状态机设置
// * @param[in]      void
// * @retval         void
// */
//int16_t R = 0; // 开启摩擦轮
//int16_t x = 0;
//uint16_t limit;
//uint16_t heat;
//int s = 2000, l;
//bool_t fireOK;
//int8_t datatx_OK = 0;
//int32_t datatx_time = 0;
//static void shoot_set_mode(void)
//{
//    static uint16_t press_R_time = 0;
//    static uint16_t CTRL_time = 0;
//    fp32 fric_speed;
//    static uint16_t remain_heat = 0;
//    static uint16_t remain_number = 0;
//    static uint16_t last_remain_number = 0;
//    static uint16_t remain_shoot_number = 0;

//    // 临时拨弹
//    if (shoot_control.shoot_rc->rc.ch[3] > 150)
//    {
//        servo_pwm_set(2000, 1);
//    }
//    if (shoot_control.shoot_rc->rc.ch[3] < -150)
//    {
//        servo_pwm_set(750, 1);
//    }

//    // 键盘控制长按R建开启摩擦轮
//    if (shoot_control.shoot_rc->key.v & KEY_PRESSED_OFFSET_R)
//    {
//        press_R_time++;
//    }
//    if (press_R_time > 500)
//    {
//        R = !R;
//        press_R_time = 0;
//    }

//    // #if SHOOT_THIRD_MODE
//    // #else
//    if ((switch_is_up(shoot_control.shoot_rc->rc.s[1]) || R))
//    {
//        STUCK = 1; // UI卡弹置1 后续清零
//        // laser_on();

//        trigger_motor_turn_back();
//        // 根据裁判系统 控制弹速

//        fric_speed = shoot_control.first_speed; // 摩擦轮转速 5800
//        shoot_fric(fric_speed, shoot_control.add_speed);

//		// 计算剩余热量
//        limit = robot_state.shooter_barrel_heat_limit;
//        heat = power_heat_data.shooter_42mm_barrel_heat;
//        remain_heat = limit - heat;

//        // 计算可击打弹丸数, 防止裁判系统延迟导致超热量
//        if (remain_heat < 100)
//        {
//            remain_number = 0;
//        }
//        else if (remain_heat >= 100 && remain_heat < 200)
//        {
//            remain_number = 1;
//        }
//        else if (remain_heat >= 200 && remain_heat < 300)
//        {
//            remain_number = 2;
//        }
//        else if (remain_heat >= 300 && remain_heat < 400)
//        {
//            remain_number = 3;
//        }
//        else
//        {
//            remain_number = 0;
//        }
//        // 每到一个热量阈值,更新可击打弹丸数
//        if (last_remain_number != 1 && remain_number == 1)
//        {
//            remain_shoot_number = 1;
//        }
//        else if (last_remain_number != 2 && remain_number == 2)
//        {
//            remain_shoot_number = 2;
//        }
//        else if (last_remain_number != 3 && remain_number == 3)
//        {
//            remain_shoot_number = 3;
//        }

//        // 热量足够进入fireOK
//        if (limit - heat >= 100)
//        {
//            fireOK = 1;
//        }
//        else
//        {
//            fireOK = 0;
//        }

//        if (shoot_control.stuck_flag == 0 && shoot_control.number_stuck_flag == 0) // 不卡弹 则进入正常发弹逻辑
//        {
//            STUCK = 0; // 不卡弹清零卡弹UI

//            // 拨弹
//            if (shoot_control.stuck_trigger_flag == 1) // 普通卡弹后使用更快供弹速度
//            {
//                trigger_motor(6.0f);
//            }
//            else if (BUTTEN_TRIG_PIN == RESET) // 触发低电平
//            {
//                trigger_motor(0.0f);
//            }
//            else if (BUTTEN_TRIG_PIN == SET) // 默认高电平
//            {
//                trigger_motor(4.0f); // 初始供满弹链速度
//            }

//            if (shoot_control.stuck_trigger_flag == 1 && BUTTEN_TRIG_PIN == RESET) // 快速供弹后清除标志位
//            {
//                shoot_control.stuck_trigger_flag = 0;
//            }

//            // 应急拨弹 防止特殊情况
//            if (shoot_control.shoot_rc->key.v & KEY_PRESSED_OFFSET_CTRL)
//            {
//                CTRL_time++;
//                if (CTRL_time > 200 && shoot_control.shoot_rc->key.v & KEY_PRESSED_OFFSET_CTRL)
//                {
//                    trigger_motor(5.0f);
//                }
//            }
//            else
//            {
//                CTRL_time = 0;
//            }

//            // 记录打弹个数 同时可击打弹丸数减1
//            if (shoot_control.last_butten_trig_pin == RESET && BUTTEN_TRIG_PIN == SET)
//            {
//                shoot_control.bullet_number++;
//                remain_shoot_number--;

//                // 用于采集数据
//                datatx_time = 0;
//            }
//            // 数据采集
//            if (datatx_time == 10)
//            {
//                datatx_OK = 1;
//            }
//            else
//            {
//                datatx_OK = 0;
//            }
//            datatx_time++;

//            // 将标志位置零
//            if (switch_is_up(shoot_control.shoot_rc->rc.s[1]))
//            {
//                if (shoot_control.shoot_rc->rc.ch[4] < 120)
//                {
//                    shoot_control.shoot_flag = 0;
//                }
//            }
//            else if (R)
//            {
//                if (shoot_control.press_l == 0)
//                {
//                    shoot_control.shoot_flag = 0;
//                }
//            }
//            // 发弹
//            //            if ((shoot_control.shoot_flag == 0 && (shoot_control.shoot_rc->rc.ch[4] > 600 || shoot_control.press_l /*|| vision_control.shoot_vision_control.shoot_command == SHOOT_ATTACK*/) && BUTTEN_TRIG_PIN == RESET) /*&& fireOK */&& remain_shoot_number>0)
//            if ((shoot_control.shoot_flag == 0 && (shoot_control.shoot_rc->rc.ch[4] > 600 || shoot_control.press_l) && BUTTEN_TRIG_PIN == RESET) /* && fireOK && remain_shoot_number>0*/)
//            {
//                shoot_control.shoot_flag = 1;
//                shoot_control.last_bullet_number = shoot_control.bullet_number;
//            }
//        }
//        else if (shoot_control.stuck_flag == 1 || shoot_control.number_stuck_flag == 1) // 卡弹
//        {
//            third_fric(0);
//            trigger_motor(-7.0f); // 卡弹回拨速度
//        }
//        else if (shoot_control.stuck_flag == 2 || shoot_control.number_stuck_flag == 2) // 卡弹回拨后等待
//        {
//            third_fric(0);
//            trigger_motor(0); // 拨弹盘等待速度
//        }
//        else if (shoot_control.number_stuck_flag == 3) // 特殊拨弹第三步快速拨
//        {
//            trigger_motor(5.0f);
//        }
//        else if (shoot_control.number_stuck_flag == 4) // 特殊拨弹第四步快速拨
//        {
//            trigger_motor(3.0f);
//        }
//    } // switch_is_up内容结束
//    else
//    {
//        laser_off();
//        shoot_fric(0, 0);
//        third_fric(0);
//        trigger_motor(0);
//        //			 servo_pwm_set(2288, 0);
//    }

//    // 发弹信号
//    if (shoot_control.last_shoot_flag == 0 && shoot_control.shoot_flag == 1)
//    {
//        shoot_control.shoot_time = 0;
//    }
//    // 拨弹
//    if (shoot_control.shoot_time < shoot_control.turn_trigger_time) // 拨弹轮时间//18-6000-8 30-8-5900
//    {
//        trigger_motor(shoot_control.turn_trigger_speed); // 拨弹盘速度
//    }
//    else if (shoot_control.shoot_time == (shoot_control.turn_trigger_time))
//    {
//        trigger_motor(0);
//    }
//    //    else if (shoot_control.shoot_time == (shoot_control.turn_trigger_time+13))
//    //    {
//    //        if(shoot_control.last_bullet_number == shoot_control.bullet_number)
//    //        {
//    //            shoot_control.number_stuck_flag = 1;
//    //        }
//    //    }

//    // #endif
//    //				static int8_t ctal;
//    //		if((shoot_control.shoot_rc->key.v & KEY_PRESSED_OFFSET_CTRL)&&R)
//    //		 ctal = 1;
//    //	 else
//    //		 ctal = 0;
//    //		if(ctal)
//    //			trigger_motor(10.0f);

//    shoot_control.shoot_time++;

//    if (shoot_control.shoot_time >= 210)
//        shoot_control.shoot_time = 210;

//    shoot_control.last_butten_trig_pin = BUTTEN_TRIG_PIN;
//    shoot_control.last_shoot_flag = shoot_control.shoot_flag;
//    last_remain_number = remain_number;
//}

///**
// * @brief          电机速度计算
// * @param[in]      void
// * @retval         void
// */
//static void shoot_control_loop(void)
//{
//    // 计算pid
//    PID_calc(&shoot_control.trigger_pid, shoot_control.trigger_speed, shoot_control.trigger_speed_set);
//    //			PID_calc(&shoot_control.bullet_pid, shoot_control.fric_b_speed, shoot_control.fric_b_speed_set);
//    // 四摩擦轮pid计算
//    PID_calc(&shoot_control.fric_left_pid, shoot_control.fric_left_speed, shoot_control.fric_left_speed_set);
//    PID_calc(&shoot_control.fric_right_pid, shoot_control.fric_right_speed, shoot_control.fric_right_speed_set);
//    PID_calc(&shoot_control.fric_bleft_pid, shoot_control.fric_bleft_speed, shoot_control.fric_bleft_speed_set);
//    PID_calc(&shoot_control.fric_bright_pid, shoot_control.fric_bright_speed, shoot_control.fric_bright_speed_set);
//    trigger_can_set_current = shoot_control.trigger_pid.out;

//    left_can_set_current = shoot_control.fric_left_pid.out;
//    right_can_set_current = shoot_control.fric_right_pid.out;
//    bleft_can_set_current = shoot_control.fric_bleft_pid.out;
//    bright_can_set_current = shoot_control.fric_bright_pid.out;
//}

///**
// * @brief          射击数据更新
// * @param[in]      void
// * @retval         void
// */
//static void shoot_feedback_update(void)
//{

//    static fp32 speed_fliter_1 = 0.0f;
//    static fp32 speed_fliter_2 = 0.0f;
//    static fp32 speed_fliter_3 = 0.0f;

//    // 拨弹轮电机速度滤波一下
//    static const fp32 fliter_num[3] = {1.725709860247969f, -0.75594777109163436f, 0.030237910843665373f};

//    // 二阶低通滤波
//    speed_fliter_1 = speed_fliter_2;
//    speed_fliter_2 = speed_fliter_3;
//    speed_fliter_3 = speed_fliter_2 * fliter_num[0] + speed_fliter_1 * fliter_num[1] + (shoot_control.trigger_motor_measure->speed_rpm * MOTOR_RPM_TO_SPEED) * fliter_num[2];
//    shoot_control.trigger_speed = speed_fliter_3;

//    // 电机速度更新
//    shoot_control.fric_b_speed = shoot_control.fric_b_motor_measure->speed_rpm;
//    shoot_control.fric_left_speed = shoot_control.fric_left_motor_measure->speed_rpm;
//    shoot_control.fric_right_speed = shoot_control.fric_right_motor_measure->speed_rpm;
//    shoot_control.fric_bleft_speed = shoot_control.fric_bleft_motor_measure->speed_rpm;
//    shoot_control.fric_bright_speed = shoot_control.fric_bright_motor_measure->speed_rpm;

//    // 记录鼠标按键
//    shoot_control.last_press_l = shoot_control.press_l;
//    shoot_control.last_press_r = shoot_control.press_r;
//    shoot_control.press_l = shoot_control.shoot_rc->mouse.press_l;
//    shoot_control.press_r = shoot_control.shoot_rc->mouse.press_r;
//}

///**
// * @brief          卡弹拨盘回拨
// * @param[in]      void
// * @retval         void
// */
//static void trigger_motor_turn_back(void)
//{
//    static int16_t number_block_time = 0;
//    // 根据电流值和时间判断是否卡弹
//    if (trigger_can_set_current > 5000.0f)
//    {
//        // 判断1
//        shoot_control.block_time++;
//        if (shoot_control.block_time > 400) // 检测时间//800
//        {
//            shoot_control.stuck_flag = 1;
//            shoot_control.block_time = 0;
//        }

//        // 判断2
//        if (trigger_can_set_current > 16000.0f)
//        {
//            number_block_time++;
//            if (number_block_time > 20) // 检测时间//800
//            {
//                if (BUTTEN_TRIG_PIN == RESET)
//                {
//                    shoot_control.number_stuck_flag = 1;
//                    number_block_time = 0;
//                }
//            }
//        }
//    }
//    else // 不卡弹时重置计时
//    {
//        shoot_control.block_time = 0;
//        number_block_time = 0;
//    }

//    // 卡弹回拨时间（2步）
//    if (shoot_control.stuck_flag == 1)
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 100) // 回拨时间//40
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.stuck_flag = 2;
//        }
//    }
//    else if (shoot_control.stuck_flag == 2) // 回拨后等待弹丸落回拨弹盘
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 100) // 等待时间
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.stuck_flag = 0;
//            shoot_control.stuck_trigger_flag = 1;
//        }
//    }

//    // 特殊卡弹回拨
//    if (shoot_control.number_stuck_flag == 1)
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 80)
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.number_stuck_flag = 2;
//        }
//    }
//    else if (shoot_control.number_stuck_flag == 2) // 回拨后等待弹丸落回拨弹盘
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 100) // 等待时间
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.number_stuck_flag = 3;
//        }
//    }

//    else if (shoot_control.number_stuck_flag == 3) // 回拨后等待弹丸落回拨弹盘
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 120) // 快上弹时间
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.number_stuck_flag = 4;
//        }
//    }
//    else if (shoot_control.number_stuck_flag == 4) // 回拨后等待弹丸落回拨弹盘
//    {
//        shoot_control.reverse_time++;
//        if (shoot_control.reverse_time > 60) // 上弹时间
//        {
//            shoot_control.reverse_time = 0;
//            shoot_control.number_stuck_flag = 0;
//        }
//    }
//}

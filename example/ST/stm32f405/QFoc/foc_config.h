#ifndef __FOC_CONFIG_H__
#define __FOC_CONFIG_H__




/*
 * 电流环周期
 *
 * 20kHz
 */
#define FOC_CURRENT_LOOP_DT        0.00005f


#define INV_SQRT3 0.5773502691896258f
#define SQRT3_BY_2 0.8660254037844386f
#define TWO_BY_SQRT3 1.1547005383792515f
#define TWO_PI 6.283185307179586f

#define MOTOR_PI 3.14159265358979323846f
#define MOTOR_TWO_PI 6.28318530717958647692f

/* ============================================================
 * 电机参数
 *
 * 14极 = 7极对
 * ============================================================ */
#define MOTOR_POLE_PAIRS 7


/*
 * 电机三相相序与FOC电角度方向
 *
 * 三相接线相同时保持不变
 */
#define MOTOR_PHASE_DIRECTION    (-1.0f)


/* ============================================================
 * 转子对齐参数
 *
 * ALIGN_VOLTAGE：
 *
 * SVPWM归一化调制度，
 * 不是实际伏特。
 * ============================================================ */
#define MOTOR_ALIGN_VOLTAGE 0.15f
#define MOTOR_ALIGN_TIME_MS 800



#endif


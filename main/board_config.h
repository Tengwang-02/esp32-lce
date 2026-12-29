#pragma once
#include "driver/gpio.h"

/* ---------- 引脚 ---------- */
#define PIN_MOS_PWM        GPIO_NUM_4    /* 低边 NMOS 栅极驱动 PWM */
#define PIN_CC_EN          GPIO_NUM_5    /* 可选：恒流源使能/保护 */
#define PIN_I2C_SDA        GPIO_NUM_8
#define PIN_I2C_SCL        GPIO_NUM_9

/* ---------- I2C / ADS1115 ---------- */
#define I2C_PORT           I2C_NUM_0
#define I2C_FREQ_HZ        400000
#define ADS1115_ADDR       0x48          /* ADDR 接地 */
#define ADS1115_CH_SENSE   0             /* A0 差分 vs A1=GND */
#define ADS1115_PGA        ADS1115_PGA_2_048  /* ±2.048V，按需改 0.512 */

/* ---------- 采样/控制节拍 ---------- */
#define CTRL_HZ            200
#define CTRL_PERIOD_US     (1000000 / CTRL_HZ)   /* 5000us */
#define PWM_FREQ_HZ        20000         /* 20kHz，远高于热带宽 */
#define PWM_RES_BITS       10

/* ---------- 功率/传感换算 ---------- */
#define LCE_R_NOMINAL_OHM  0.5f
#define I_DRIVE_A          2.5f          /* 恒流源设定值（实测标定） */
#define AMP_GAIN           1.0f          /* 差分运放 G=1 */
#define SENSE_R_LEAD_OHM   0.0f          /* Kelvin 引出后引线电阻≈0 */

/* ---------- 保护阈值 ---------- */
#define I_OCP_A            4.0f
#define T_SOFT_LIMIT_C     95.0f
#define T_HARD_LIMIT_C     100.0f
#define T_FUSE_C           110.0f

/* ---------- 标定表尺寸 ---------- */
#define CAL_T_POINTS       71            /* 30~100℃，1℃步进 */
#define CAL_EPS_POINTS     11            /* 形变 0~10%，1% 步进 */
#define CAL_T_MIN_C        30.0f
#define CAL_T_MAX_C        100.0f
#define CAL_EPS_MAX        0.10f
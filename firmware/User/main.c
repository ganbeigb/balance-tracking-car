/* ============================================================
 * 中间验收最终版：姿态 + 速度 PID 闭环
 *
 * 总线：PB10=SCL，PB11=SDA（OLED + MPU6050 共用）
 * 电机：PWMA=PA0(TIM2_CH1)  AIN1=PB0  AIN2=PB1  STBY→3.3V
 * 编码器：A=PA6(TIM3_CH1)  B=PA7(TIM3_CH2)
 *
 * 编码器换算：11线 × 4倍频 × 30减速比 = 1320 计数/轮圈
 *             轮径 65mm → 周长 204mm → 1 计数 ≈ 0.1545mm
 * ============================================================ */

#include "stm32f4xx.h"
#include <stdio.h>
#include <math.h>

#include "OLED.h"
#include "MPU6050.h"
#include "MyDelay.h"

/* ===== 演示开关 ===== */
#define ENABLE_MOTOR   1        /* 没接电机改成 0 */

/* ===== 实测量程 ===== */
#define ACC_LSB_PER_G    2048.0f
#define GYRO_LSB_PER_DPS 16.4f
#define RAD2DEG          57.29578f
#define ALPHA            0.94f

/* ===== 编码器换算 ===== */
#define COUNTS_PER_REV   1320.0f
#define WHEEL_MM         204.0f
#define MM_PER_COUNT     (WHEEL_MM / COUNTS_PER_REV)

/* ===== PWM ===== */
#define PWM_MAX          8399
#define FF_GAIN          16.0f
#define FF_OFFSET        250.0f   /* 克服静摩擦的最小占空比 */   /* 前馈：目标速度 × 10 = 基础占空比 */

/* ===== 目标速度（mm/s），验收时改这个数 ===== */
#define TARGET_SPEED     200.0f

volatile uint32_t g_ms_tick = 0;
void SysTick_Handler(void) { g_ms_tick++; }

void usart1_init(uint32_t baud)
{
    GPIO_InitTypeDef  g = {0};
    USART_InitTypeDef u = {0};
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,  ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
    g.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    g.GPIO_Mode = GPIO_Mode_AF; g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz; g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &g);
    u.USART_BaudRate = baud; u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1; u.USART_Parity = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &u);
    USART_Cmd(USART1, ENABLE);
}

int fputc(int ch, FILE *f)
{
    (void)f;
    USART_SendData(USART1, (uint16_t)ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    return ch;
}

/* ================= 姿态 ================= */
static float bias_gx = 0.0f, bias_gy = 0.0f;
static float pitch = 0.0f, roll = 0.0f;
static int16_t az_show = 0;

static void gyro_calibrate(void)
{
    int32_t sx = 0, sy = 0;
    int16_t ax, ay, az, gx, gy, gz;
    int i;
    int n = 0;                        /* 有效样本数 */

    for (i = 0; i < 400; i++)
    {
        if (MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz) == 0)
        {
            sx += gx;
            sy += gy;
            n++;
        }
        Delay_ms(2);
    }
    if (n > 0)
    {
        bias_gx = (float)sx / (float)n;
        bias_gy = (float)sy / (float)n;
    }
}

static void attitude_update(int16_t ax, int16_t ay, int16_t az,
                            int16_t gx, int16_t gy, float dt)
{
    float ax_g, ay_g, az_g, pitch_acc, roll_acc, gx_dps, gy_dps;

    ax_g = (float)ax / ACC_LSB_PER_G;
    ay_g = (float)ay / ACC_LSB_PER_G;
    az_g = (float)az / ACC_LSB_PER_G;

    roll_acc  = atan2f(ay_g, az_g) * RAD2DEG;
    pitch_acc = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD2DEG;

    gx_dps = ((float)gx - bias_gx) / GYRO_LSB_PER_DPS;
    gy_dps = ((float)gy - bias_gy) / GYRO_LSB_PER_DPS;

    roll  = ALPHA * (roll  + gx_dps * dt) + (1.0f - ALPHA) * roll_acc;
    pitch = ALPHA * (pitch + gy_dps * dt) + (1.0f - ALPHA) * pitch_acc;

    az_show = az;
}

/* ================= 电机 / 编码器 ================= */
#if ENABLE_MOTOR

static void pwm_init(void)
{
    GPIO_InitTypeDef        gpio = {0};
    TIM_TimeBaseInitTypeDef tb   = {0};
    TIM_OCInitTypeDef       oc   = {0};

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,  ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_AF; gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz; gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

    tb.TIM_Prescaler = 0;
    tb.TIM_Period = PWM_MAX;            /* 84MHz/8400 = 10kHz */
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tb);

    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = 0;
    TIM_OC1Init(TIM2, &oc);

    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}

static void dir_init(void)
{
    GPIO_InitTypeDef g = {0};
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    g.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    g.GPIO_Mode = GPIO_Mode_OUT; g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz; g.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOB, &g);
    GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
}

static void encoder_init(void)
{
    GPIO_InitTypeDef        gpio = {0};
    TIM_TimeBaseInitTypeDef tb   = {0};

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,  ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF; gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz; gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    tb.TIM_Prescaler = 0;
    tb.TIM_Period = 65535;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIM3, 0);
    TIM_Cmd(TIM3, ENABLE);
}

static int16_t encoder_delta(void)
{
    int16_t c = (int16_t)TIM_GetCounter(TIM3);
    TIM_SetCounter(TIM3, 0);
    return c;
}

/* out: -PWM_MAX ~ +PWM_MAX */
static void motor_set(float out)
{
    int32_t duty;

    if (out > 0.0f)      { GPIO_SetBits(GPIOB, GPIO_Pin_0); GPIO_ResetBits(GPIOB, GPIO_Pin_1); }
    else if (out < 0.0f) { GPIO_ResetBits(GPIOB, GPIO_Pin_0); GPIO_SetBits(GPIOB, GPIO_Pin_1); }
    else                 { GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1); }

    duty = (int32_t)fabsf(out);
    if (duty > PWM_MAX) duty = PWM_MAX;
    TIM_SetCompare1(TIM2, (uint16_t)duty);
}

/* ================= PID ================= */
typedef struct {
    float kp, ki, kd;
    float target, actual, out;
    float err_last, integ;
    float out_max;
} PID_t;

static PID_t spid;
static volatile float g_target = TARGET_SPEED;   /* 指令目标 */
static float g_target_now = 0.0f;                  /* 斜坡后的目标 */
static float g_ff_gain = 15.0f;   /* 初值按实测：200mm/s 约需 3050 占空比 */                    /* 自学习的前馈系数 */
static volatile float g_actual = 0.0f;

static void pid_init(PID_t *p, float kp, float ki, float kd, float out_max)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->target = 0.0f; p->actual = 0.0f; p->out = 0.0f;
    p->err_last = 0.0f; p->integ = 0.0f;
    p->out_max = out_max;
}

static float pid_calc(PID_t *p, float target, float actual, float dt)
{
    float err = target - actual;

    /* 抗积分饱和：上一次输出已饱和且误差同向时，停止累加 */
    if (!((p->out >= p->out_max && err > 0.0f) || (p->out <= -p->out_max && err < 0.0f)))
    {
        p->integ += err * dt;
    }
    if (p->integ >  5000.0f) p->integ =  5000.0f;
    if (p->integ < -5000.0f) p->integ = -5000.0f;

    p->out = p->kp * err
           + p->ki * p->integ
           + p->kd * (err - p->err_last) / dt
           + g_ff_gain * target
           + ((target > 0.5f) ? FF_OFFSET : ((target < -0.5f) ? -FF_OFFSET : 0.0f));

    p->err_last = err;

    if (p->out >  p->out_max) p->out =  p->out_max;
    if (p->out < -p->out_max) p->out = -p->out_max;

    p->target = target;
    p->actual = actual;
    return p->out;
}

#endif /* ENABLE_MOTOR */

/* ================= main ================= */
int main(void)
{
    int16_t ax, ay, az, gx, gy, gz;
    uint32_t t_att = 0, t_disp = 0, t_spd = 0, now, t_prev;
    float dt;

    SysTick_Config(SystemCoreClock / 1000u);
    MyDelay_Init();
    usart1_init(115200);
    Delay_ms(100);

    MPU6050_Init();

    OLED_Init();
    OLED_Clear();
    OLED_ShowString(1, 1, "AHRS+PID ID:");
    OLED_ShowHexNum(1, 12, MPU6050_GetID(), 2);
    OLED_ShowString(2, 1, "CAL...");

    gyro_calibrate();

#if ENABLE_MOTOR
    pwm_init();
    dir_init();
    encoder_init();
    pid_init(&spid, 6.0f, 3.00f, 0.0f, 6000.0f);
    motor_set(0.0f);
#endif

    OLED_Clear();
    OLED_ShowString(1, 1, "AHRS+PID");
    printf("pitch,roll,target,actual,out\r\n");

    t_att = g_ms_tick;
    t_prev = g_ms_tick;

    while (1)
    {
        now = g_ms_tick;

        /* ---- 5ms 姿态 ---- */
        if (now - t_att >= 5)
        {
            dt = (float)(now - t_att) / 1000.0f;
            if (dt > 0.2f) dt = 0.2f;
            t_att = now;
            if (MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz) == 0)
            {
                attitude_update(ax, ay, az, gx, gy, dt);
            }
        }

#if ENABLE_MOTOR
        /* ---- 20ms 速度环 ---- */
        if (now - t_spd >= 20)
        {
            float dts;
            int16_t dc;
            float speed;
            uint32_t ts;

            dc  = encoder_delta();            /* 先读计数（同时清零） */
            ts  = g_ms_tick;                  /* 再取时间，窗口与计数对齐 */
            dts = (float)(ts - t_spd) / 1000.0f;
            if (dts > 0.2f) dts = 0.2f;
            t_spd = ts;
            speed = (float)dc * MM_PER_COUNT / dts;   /* mm/s */

            printf("dc=%d spd=%.1f\r\n", dc, (double)speed);   /* 调试：编码器增量 */
            /* 目标斜坡：每 20ms 最多变 4mm/s，避免突变冲击 */
            if      (g_target_now < g_target - 4.0f) g_target_now += 4.0f;
            else if (g_target_now > g_target + 4.0f) g_target_now -= 4.0f;
            else                                     g_target_now  = g_target;

            g_actual = speed;
            pid_calc(&spid, g_target_now, speed, dts);

            /* ---- 前馈自学习：稳定且接近目标时，用 out/target 修正系数 ---- */
            {
                static uint32_t t_learn = 0;
                if (g_ms_tick - t_learn >= 500)
                {
                    t_learn = g_ms_tick;
                    if (fabsf(spid.target) > 30.0f &&
                        fabsf(spid.target - spid.actual) < 30.0f)
                    {
                        /* 只学前馈该给多少：把 P、I 贡献从总输出扣掉 */
                        float err_l    = spid.target - spid.actual;
                        float pid_part = spid.kp * err_l + spid.ki * spid.integ;
                        float out_no_off = spid.out - pid_part -
                            ((spid.target > 0.5f) ? FF_OFFSET :
                             ((spid.target < -0.5f) ? -FF_OFFSET : 0.0f));
                        float ratio = out_no_off / spid.target;
                        if (ratio > 3.0f && ratio < 40.0f)
                        {
                            g_ff_gain = 0.92f * g_ff_gain + 0.08f * ratio;
                        }
                    }
                }
            }
            motor_set(spid.out);
        }
#endif

        /* ---- 100ms 显示 ---- */
        if (now - t_disp >= 100)
        {
            t_disp = now;

#if ENABLE_MOTOR
            /* 第1行：Kp / Ki */
            OLED_ShowString(1, 1, "K");
            OLED_ShowNum(1, 2, (uint32_t)(spid.kp), 1);
            OLED_ShowString(1, 3, ".");
            OLED_ShowNum(1, 4, (uint32_t)((int)(spid.kp * 10.0f) % 10), 1);
            OLED_ShowString(1, 7, "I");
            OLED_ShowNum(1, 8, (uint32_t)(spid.ki), 1);
            OLED_ShowString(1, 9, ".");
            OLED_ShowNum(1, 10, (uint32_t)((int)(spid.ki * 100.0f) % 100), 2);
#else
            OLED_ShowString(1, 1, "MOTOR OFF");
#endif

            /* 第2行：P / R（符号 + 3 位） */
            OLED_ShowString(2, 1, "P");
            OLED_ShowSignedNum(2, 2, (int32_t)pitch, 3);
            OLED_ShowString(2, 7, "R");
            OLED_ShowSignedNum(2, 8, (int32_t)roll, 3);

#if ENABLE_MOTOR
            /* 第3行：T / A */
            OLED_ShowString(3, 1, "T");
            OLED_ShowSignedNum(3, 2, (int32_t)spid.target, 3);
            OLED_ShowString(3, 8, "A");
            OLED_ShowSignedNum(3, 9, (int32_t)spid.actual, 3);

            /* 第4行：O / E */
            OLED_ShowString(4, 1, "O");
            OLED_ShowSignedNum(4, 2, (int32_t)spid.out, 4);
            OLED_ShowString(4, 8, "E");
            OLED_ShowSignedNum(4, 9, (int32_t)(spid.target - spid.actual), 3);

            printf("%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
                   (double)pitch, (double)roll,
                   (double)spid.target, (double)spid.actual, (double)spid.out);
#else
            OLED_ShowString(3, 1, "PITCH");
            OLED_ShowSignedNum(3, 7, (int32_t)pitch, 3);
            OLED_ShowString(4, 1, "ROLL");
            OLED_ShowSignedNum(4, 6, (int32_t)roll, 3);

            printf("%.1f,%.1f,0,0,0\r\n", (double)pitch, (double)roll);
#endif

        }

        t_prev = now;
        (void)t_prev;
    }
}

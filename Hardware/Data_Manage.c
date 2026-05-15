#include "stm32f10x.h"                  // Device header

#include "Data_Manage.h"
#include "MPU6050.h"
#include "sonogram.h"
#include "LED.h"
#include "Delay.h"
#include <math.h>

/* ========== 配置参数 ========== */
#define DT                       0.05f          // 采样周期 = 50ms
#define RAD_TO_DEG               57.2957795f     // 弧度转度
#define DEG_TO_RAD               0.017453293f    // 度转弧度

/* Mahony AHRS 滤波器参数 */
#define MAHONY_KP                3.0f            // 比例增益（加速度计修正力度）
#define MAHONY_KI                0.05f           // 积分增益（陀螺仪零偏补偿）

/* 默认阈值 */
#define DEFAULT_PITCH_MIN        -100.0f          // 俯仰角最小值（低头为正）
#define DEFAULT_PITCH_MAX        -70.0f         // 俯仰角最大值（轻微仰头）
#define DEFAULT_ROLL_MAX         20.0f           // 横滚角最大绝对值（侧头）
#define DEFAULT_DISTANCE_MIN     25              // 最小用眼距离(cm)
#define DEFAULT_DISTANCE_MAX     45              // 最大用眼距离(cm)
#define DEFAULT_SEDENTARY_TIME   45              // 久坐提醒时间(分钟)

#define POSTURE_HOLD_TIME_MS     2000            // 异常姿态需持续的时间(ms)
#define DISTANCE_HOLD_TIME_MS    3000            // 异常距离需持续的时间(ms)

/* ========== 静态变量 ========== */
static Attitude_t attitude = {0.0f, 0.0f, 0.0f};    // 当前姿态角
static uint8_t distance_cm = 0;                     // 当前距离(cm)
static PostureStatus_t postureStatus = POSTURE_NORMAL;
static uint16_t sedentarySeconds = 0;               // 久坐计时(秒)
static uint8_t alertActive = 0;                     // 当前是否有提醒激活
static uint8_t glassesEnabled = 1;                  // 眼镜总开关（1=启用 0=关闭）

/* 阈值配置 */
static float pitch_min = DEFAULT_PITCH_MIN;
static float pitch_max = DEFAULT_PITCH_MAX;
static float roll_max = DEFAULT_ROLL_MAX;
static uint8_t distance_min = DEFAULT_DISTANCE_MIN;
static uint8_t distance_max = DEFAULT_DISTANCE_MAX;
static uint16_t sedentary_minutes_target = DEFAULT_SEDENTARY_TIME;

/* 功能开关 */
static FunctionalState alertPostureEnable = ENABLE;
static FunctionalState alertDistanceEnable = ENABLE;
static FunctionalState alertSedentaryEnable = ENABLE;

/* 异常持续时间计数器 */
static uint32_t postureAbnormalTime_ms = 0;
static uint32_t distanceAbnormalTime_ms = 0;
static uint32_t lastUpdateTime_ms = 0;

/* Mahony 四元数状态 (Hamilton约定: q = w + xi + yj + zk) */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

/* Mahony 积分误差项（陀螺仪零偏估计） */
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;

/* 陀螺仪低通滤波（滤除蜂鸣器高频振动） */
static float gyroLPF_x = 0.0f, gyroLPF_y = 0.0f, gyroLPF_z = 0.0f;
#define GYRO_LPF_ALPHA  0.85f   // 截止频率≈0.56Hz @20Hz

/* 加速度计直接解算角度（调试用） */
static float accPitchOnly = 0.0f, accRollOnly = 0.0f;

/* 提醒状态机 */
static AlertType_t currentAlert = ALERT_NONE;
static uint32_t alertBlinkTime = 0;
static uint8_t alertLedState = 0;

/* ========== 内部函数声明 ========== */
static void MahonyUpdate(float gx, float gy, float gz, float ax, float ay, float az);
static void CheckPosture(void);
static void CheckDistance(void);
static uint8_t CheckSedentary(void);
static void HandleAlert(uint8_t sedentaryDue);
static void ResetSedentaryTimer(void);

/* ========== 函数实现 ========== */

/**
  * 函    数：数据处理模块初始化
  */
void DataManage_Init(void)
{
    /* 计算陀螺仪零偏（设备需静止） */
    MPU6050_GetReadZeroData();

    /* 用原始加速度计初始化四元数（收敛前就有合理角度） */
    {
        float ax = AX / 2048.0f;
        float ay = AY / 2048.0f;
        float az = AZ / 2048.0f;
        float norm = sqrt(ax*ax + ay*ay + az*az);
        if (norm > 0.001f) { ax /= norm; ay /= norm; az /= norm; }

        // 从重力向量 [ax, ay, az] 计算初始四元数
        // 绕 cross([0,0,1], accel) 旋转 acos(az) 弧度
        float cosTheta = az;
        if (cosTheta > 0.999f) {
            q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
        } else if (cosTheta < -0.999f) {
            q0 = 0.0f; q1 = 1.0f; q2 = 0.0f; q3 = 0.0f;
        } else {
            float halfTheta = acosf(cosTheta) * 0.5f;
            float sinHalf = sinf(halfTheta);
            float scale = sinHalf / sqrt(ax*ax + ay*ay);
            q0 = cosf(halfTheta);
            q1 = -ay * scale;
            q2 =  ax * scale;
            q3 = 0.0f;
        }

        // 同步欧拉角
        attitude.Pitch = atan2(ay, sqrt(ax*ax + az*az)) * RAD_TO_DEG;
        attitude.Roll  = atan2(-ax, az) * RAD_TO_DEG;
        attitude.Yaw = 0.0f;
    }

    integralFBx = integralFBy = integralFBz = 0.0f;

    distance_cm = 0;
    sedentarySeconds = 0;
    postureAbnormalTime_ms = 0;
    distanceAbnormalTime_ms = 0;
    lastUpdateTime_ms = 0;
    currentAlert = ALERT_NONE;
    alertActive = 0;
}

/**
  * 函    数：Mahony AHRS 四元数更新
  * 参    数：gx, gy, gz — 陀螺仪角速度 (deg/s)
  * 参    数：ax, ay, az — 加速度计 (g)，须已去零偏
  */
static void MahonyUpdate(float gx, float gy, float gz, float ax, float ay, float az)
{
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    // 陀螺仪 deg/s -> rad/s
    gx *= DEG_TO_RAD;
    gy *= DEG_TO_RAD;
    gz *= DEG_TO_RAD;

    // 加速度计归一化
    recipNorm = sqrt(ax*ax + ay*ay + az*az);
    if (recipNorm < 0.001f) return;
    recipNorm = 1.0f / recipNorm;
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    // 从四元数推算重力方向（旋转矩阵第三列）
    halfvx = q1 * q3 - q0 * q2;
    halfvy = q0 * q1 + q2 * q3;
    halfvz = q0 * q0 - 0.5f + q3 * q3;

    // 误差 = accel × gravity_predicted（叉积）
    halfex = ay * halfvz - az * halfvy;
    halfey = az * halfvx - ax * halfvz;
    halfez = ax * halfvy - ay * halfvx;

    // PI 修正陀螺仪
    integralFBx += MAHONY_KI * halfex * DT;
    integralFBy += MAHONY_KI * halfey * DT;
    integralFBz += MAHONY_KI * halfez * DT;
    gx += MAHONY_KP * halfex + integralFBx;
    gy += MAHONY_KP * halfey + integralFBy;
    gz += MAHONY_KP * halfez + integralFBz;

    // 四元数积分（一阶）
    gx *= 0.5f * DT;
    gy *= 0.5f * DT;
    gz *= 0.5f * DT;
    qa = q0; qb = q1; qc = q2;
    q0 += -qb * gx - qc * gy - q3 * gz;
    q1 +=  qa * gx + qc * gz - q3 * gy;
    q2 +=  qa * gy - qb * gz + q3 * gx;
    q3 +=  qa * gz + qb * gy - qc * gx;

    // 四元数归一化
    recipNorm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (recipNorm < 0.001f) { q0 = 1.0f; q1 = q2 = q3 = 0.0f; return; }
    recipNorm = 1.0f / recipNorm;
    q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;

    // 四元数 → 欧拉角
    attitude.Pitch = atan2(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * RAD_TO_DEG;
    attitude.Roll  = asinf(2.0f*(q0*q2 - q3*q1)) * RAD_TO_DEG;
    attitude.Yaw   = atan2(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * RAD_TO_DEG;
}

/**
  * 函    数：主更新函数，需周期性调用（50ms周期）
  */
void DataManage_Update(void)
{
    /* 1. 获取传感器数据 */
    float accX = (float)AX / 2048.0f;
    float accY = (float)AY / 2048.0f;
    float accZ = (float)AZ / 2048.0f;
    float gyroX_raw = (GX - zero_GX) / 16.4f;
    float gyroY_raw = (GY - zero_GY) / 16.4f;
    float gyroZ_raw = (GZ - zero_GZ) / 16.4f;

    // 低通滤波（滤除蜂鸣器高频振动，保留<1Hz头部运动）
    gyroLPF_x = GYRO_LPF_ALPHA * gyroLPF_x + (1.0f - GYRO_LPF_ALPHA) * gyroX_raw;
    gyroLPF_y = GYRO_LPF_ALPHA * gyroLPF_y + (1.0f - GYRO_LPF_ALPHA) * gyroY_raw;
    gyroLPF_z = GYRO_LPF_ALPHA * gyroLPF_z + (1.0f - GYRO_LPF_ALPHA) * gyroZ_raw;

    // 仅在有新数据时更新距离，避免残留/随机值触发误报
    if (g_ultrasonic_data_ready) {
        distance_cm = (uint8_t)((float)g_ultrasonic_pulse_us * 0.017f);
    }

    /* 2. 姿态解算 */
    // 加速度计直接角度（调试用）
    accPitchOnly = atan2(accY, sqrt(accX*accX + accZ*accZ)) * RAD_TO_DEG;
    accRollOnly = atan2(-accX, accZ) * RAD_TO_DEG;

    // Mahony 四元数更新
    MahonyUpdate(gyroLPF_x, gyroLPF_y, gyroLPF_z, accX, accY, accZ);

    /* 3. 坐姿检测（总开关关闭时跳过所有检测和提醒） */
    if (!glassesEnabled) return;
    CheckPosture();

    /* 4. 距离检测 */
    CheckDistance();

    /* 5. 久坐计时 */
    static float sedentaryAccum = 0.0f;
    sedentaryAccum += DT;
    if (sedentaryAccum >= 1.0f) {
        sedentarySeconds++;
        sedentaryAccum -= 1.0f;
    }
    uint8_t sedentaryDue = CheckSedentary();

    /* 6. 处理提醒输出 */
    HandleAlert(sedentaryDue);

    /* 更新时间戳 */
    lastUpdateTime_ms += (uint32_t)(DT * 1000);
    if (lastUpdateTime_ms > 1000000) lastUpdateTime_ms = 0;
}

/**
  * 函    数：姿态检测判断
  */
static void CheckPosture(void)
{
    uint8_t abnormal = 0;

    if (attitude.Pitch < pitch_min || attitude.Pitch > pitch_max) {
        abnormal = 1;
    }
    if (fabs(attitude.Roll) > roll_max) {
        abnormal = 1;
    }

    if (abnormal) {
        postureAbnormalTime_ms += (uint32_t)(DT * 1000);
        if (postureAbnormalTime_ms >= POSTURE_HOLD_TIME_MS) {
            if (attitude.Pitch < pitch_min)
                postureStatus = POSTURE_HEAD_FORWARD;
            else if (fabs(attitude.Roll) > roll_max)
                postureStatus = POSTURE_HEAD_TILT;
            else
                postureStatus = POSTURE_HEAD_TILT;
        }
    } else {
        postureAbnormalTime_ms = 0;
        if (postureStatus == POSTURE_HEAD_TILT || postureStatus == POSTURE_HEAD_FORWARD) {
            postureStatus = POSTURE_NORMAL;
        }
    }
}

/**
  * 函    数：距离检测判断
  */
static void CheckDistance(void)
{
    if (distance_cm == 0) return;

    if (distance_cm < distance_min || distance_cm > distance_max)
    {
        distanceAbnormalTime_ms += (uint32_t)(DT * 1000);
        if (distanceAbnormalTime_ms >= DISTANCE_HOLD_TIME_MS)
        {
            if (distance_cm < distance_min)
                postureStatus = POSTURE_DISTANCE_TOO_CLOSE;
            else
                postureStatus = POSTURE_DISTANCE_TOO_FAR;
        }
    }
    else
    {
        distanceAbnormalTime_ms = 0;
        if (postureStatus == POSTURE_DISTANCE_TOO_CLOSE || postureStatus == POSTURE_DISTANCE_TOO_FAR)
        {
            postureStatus = POSTURE_NORMAL;
        }
    }
}

/**
  * 函    数：久坐检查（仅返回到期标志，不直接操作提醒状态）
  */
static uint8_t CheckSedentary(void)
{
    if (alertSedentaryEnable == DISABLE) return 0;
    return (sedentarySeconds / 60) >= sedentary_minutes_target;
}

/**
  * 函    数：处理提醒输出（蜂鸣器）
  * 说    明：所有提醒统一管理，姿势/距离恢复正常后自动关闭，
  *         久坐提醒需按键清除。
  *         蜂鸣模式：姿势200ms/200ms，距离500ms/500ms，久坐1000ms/300ms
  */
static void HandleAlert(uint8_t sedentaryDue)
{
    uint32_t now = lastUpdateTime_ms;

    /* 确定当前提醒事件（优先级：姿势 > 距离 > 久坐） */
    AlertType_t newAlert = ALERT_NONE;

    if (alertPostureEnable == ENABLE &&
        (postureStatus == POSTURE_HEAD_TILT || postureStatus == POSTURE_HEAD_FORWARD))
    {
        newAlert = ALERT_POSTURE;
    }
    else if (alertDistanceEnable == ENABLE &&
             (postureStatus == POSTURE_DISTANCE_TOO_CLOSE || postureStatus == POSTURE_DISTANCE_TOO_FAR))
    {
        newAlert = ALERT_DISTANCE;
    }
    // 久坐仅在无姿势/距离异常时激活，且不自动覆盖正在结束的提醒
    else if (sedentaryDue &&
             (currentAlert == ALERT_NONE || currentAlert == ALERT_SEDENTARY))
    {
        newAlert = ALERT_SEDENTARY;
    }
    // 久坐已被按键清除但计时器未重置 → 保持已清除状态
    // 否则：newAlert保持ALERT_NONE → 下面进入"提醒结束"分支

    /* 状态切换 */
    if (newAlert != currentAlert && newAlert != ALERT_NONE) {
        // 新提醒开始
        currentAlert = newAlert;
        alertActive = 1;
        alertBlinkTime = now;
        alertLedState = 1;
        Buzzer_ON();
    }
    else if (newAlert == ALERT_NONE && currentAlert != ALERT_SEDENTARY) {
        // 姿势/距离恢复正常 → 关闭提醒（久坐不自动关）
        currentAlert = ALERT_NONE;
        alertActive = 0;
        Buzzer_OFF();
    }

    if (!alertActive) return;

    /* 蜂鸣周期 */
    uint32_t onTime, offTime;
    switch (currentAlert) {
        case ALERT_POSTURE:   onTime = 200; offTime = 200; break;
        case ALERT_DISTANCE:  onTime = 500; offTime = 500; break;
        case ALERT_SEDENTARY: onTime = 1000; offTime = 300; break;
        default: return;
    }

    /* 翻转 */
    if (alertLedState == 1 && (now - alertBlinkTime) >= onTime) {
        alertLedState = 0;
        alertBlinkTime = now;
        Buzzer_OFF();
    }
    else if (alertLedState == 0 && (now - alertBlinkTime) >= offTime) {
        alertLedState = 1;
        alertBlinkTime = now;
        Buzzer_ON();
    }
}

/**
  * 函    数：按键处理
  * 参    数：keyCode — KEY_MASTER(1)总开关 / KEY_RESET(2)久坐恢复
  */
void DataManage_ProcessKey(uint8_t keyCode)
{
    if (keyCode == 1) {   // KEY_MASTER: 切换眼镜总开关
        glassesEnabled = !glassesEnabled;
        if (!glassesEnabled) {
            currentAlert = ALERT_NONE;
            alertActive = 0;
            Buzzer_OFF();
        }
    }
    else if (keyCode == 2) {  // KEY_RESET: 恢复久坐计时
        ResetSedentaryTimer();
        if (currentAlert == ALERT_SEDENTARY) {
            currentAlert = ALERT_NONE;
            alertActive = 0;
            Buzzer_OFF();
        }
    }
}

/**
  * 函    数：设置眼镜总开关
  */
void DataManage_SetEnabled(uint8_t en)
{
    glassesEnabled = en ? 1 : 0;
    if (!glassesEnabled) {
        currentAlert = ALERT_NONE;
        alertActive = 0;
        Buzzer_OFF();
    }
}

/**
  * 函    数：查询眼镜是否启用
  */
uint8_t DataManage_IsEnabled(void)
{
    return glassesEnabled;
}

/**
  * 函    数：复位久坐计时器
  */
static void ResetSedentaryTimer(void)
{
    sedentarySeconds = 0;
}

/* ========== 阈值设置函数 ========== */
void DataManage_SetPostureThreshold(float pitchMin, float pitchMax, float rollMax)
{
    pitch_min = pitchMin;
    pitch_max = pitchMax;
    roll_max = rollMax;
}

void DataManage_SetDistanceThreshold(uint8_t minCm, uint8_t maxCm)
{
    distance_min = minCm;
    distance_max = maxCm;
}

void DataManage_SetSedentaryTime(uint16_t minutes)
{
    sedentary_minutes_target = minutes;
}

void DataManage_EnableAlert(AlertType_t type, FunctionalState state)
{
    switch(type) {
        case ALERT_POSTURE:   alertPostureEnable = state; break;
        case ALERT_DISTANCE:  alertDistanceEnable = state; break;
        case ALERT_SEDENTARY: alertSedentaryEnable = state; break;
        default: break;
    }
}

/* ========== 状态获取函数（供OLED显示） ========== */
PostureStatus_t DataManage_GetPostureStatus(void)
{
    return postureStatus;
}

uint8_t DataManage_GetDistance(void)
{
    return distance_cm;
}

Attitude_t DataManage_GetAttitude(void)
{
    return attitude;
}

uint16_t DataManage_GetSedentaryMinutes(void)
{
    return sedentarySeconds / 60;
}

uint8_t DataManage_IsAlertActive(void)
{
    return alertActive;
}

float DataManage_GetAccPitch(void)
{
    return accPitchOnly;
}

float DataManage_GetAccRoll(void)
{
    return accRollOnly;
}

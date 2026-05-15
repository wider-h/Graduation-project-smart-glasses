#ifndef __DATA_MANAGE_H__
#define __DATA_MANAGE_H__


/* 姿态角数据结构 */
typedef struct {
    float Pitch;    // 俯仰角，单位：度
    float Roll;     // 横滚角，单位：度
    float Yaw;      // 偏航角，单位：度
} Attitude_t;

/* 坐姿状态枚举 */
typedef enum {
    POSTURE_NORMAL = 0,         // 坐姿正常
    POSTURE_HEAD_TILT,          // 头部倾斜
    POSTURE_HEAD_FORWARD,       // 头部前倾
    POSTURE_DISTANCE_TOO_CLOSE, // 距离过近
    POSTURE_DISTANCE_TOO_FAR    // 距离过远
} PostureStatus_t;

/* 提醒类型枚举 */
typedef enum {
    ALERT_NONE = 0,
    ALERT_POSTURE,      // 坐姿提醒
    ALERT_DISTANCE,     // 距离提醒
    ALERT_SEDENTARY     // 久坐提醒
} AlertType_t;

/* 公共函数声明 */
void DataManage_Init(void);
void DataManage_Update(void);
void DataManage_SetPostureThreshold(float pitchMin, float pitchMax, float rollMax);
void DataManage_SetDistanceThreshold(uint8_t minCm, uint8_t maxCm);
void DataManage_SetSedentaryTime(uint16_t minutes);
void DataManage_EnableAlert(AlertType_t type, FunctionalState state);
void DataManage_SetEnabled(uint8_t en);
uint8_t DataManage_IsEnabled(void);
void DataManage_ProcessKey(uint8_t keyCode);

/* 获取状态函数（用于OLED显示） */
PostureStatus_t DataManage_GetPostureStatus(void);
uint8_t DataManage_GetDistance(void);
Attitude_t DataManage_GetAttitude(void);
uint16_t DataManage_GetSedentaryMinutes(void);
uint8_t DataManage_IsAlertActive(void);
float DataManage_GetAccPitch(void);
float DataManage_GetAccRoll(void);

#endif

#ifndef CHASSIS_TELEMETRY_H
#define CHASSIS_TELEMETRY_H
#include <stdint.h>

/* 固定小端帧：PID1、长度、版本、轮数、序号、设备毫秒、累计丢帧、状态、100个float（v5）、CRC32。
 * 轮速单位为原始转子rad/s；电流及PID输出是C620原始指令值，不是安培。 */
typedef struct {
    uint32_t magic;
    uint16_t size;
    uint8_t version, wheels;
    uint32_t sequence, tick_ms, dropped;
    uint8_t mode, armed, reason, limited;
    float body_reference[3];
    float yaw_requested, yaw_measured;
    float wheel[4][11]; // target, raw, filtered, current, P, I, D, FF, Kp, Ki, Kd
    float outer[15]; // 航向目标/反馈/误差，角速度修正/积分，保持/IMU/使能，Kp/Ki/修正限幅，航向Kp/限幅/输出，饱和
    float filter[12]; // v5: enable,Q,R,P0,Vx K/P,Vy K/P,周期ms,scope=1,保留NaN2
    float body[24]; // rc目标3、raw估计3、外环反馈3、修正2、参数7、PI分项4、限幅/有效2
    uint32_t crc32;
} ChassisTelemetryFrame_t;

typedef struct { uint32_t sent, dropped, sequence, init_failed; } ChassisTelemetryDebug_t;
extern ChassisTelemetryDebug_t chassis_telemetry_debug;
void ChassisTelemetryInit(void);
void ChassisTelemetrySample(void); // 仅底盘任务调用，紧跟本周期CAN命令及状态发布之后
#endif

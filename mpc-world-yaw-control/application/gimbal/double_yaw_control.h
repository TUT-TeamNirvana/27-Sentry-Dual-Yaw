#ifndef STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H
#define STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H

/* 双Yaw控制器只负责控制计算；板间协议接口位于dual_yaw_can.h / CAN_communication.h。 */

#include "dual_yaw_can.h"
bool GimbalReadUpperState(BoardUpperState_t *out);
bool GimbalVisionFireAllowed(void);

#endif  // STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H

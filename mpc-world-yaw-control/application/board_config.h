#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* Dual-Yaw CAN board roles and IDs.
 * Toggle ROBOT_BOARD_ROLE here or via CMake (-DROBOT_BOARD_ROLE=CHASSIS / GIMBAL). */
/* 板角色枚举：用于区分本板是底盘下板还是云台上板 */
#define BOARD_ROLE_CHASSIS 0   /* 底盘（下板）角色 */
#define BOARD_ROLE_GIMBAL  1   /* 云台（上板）角色 */

/* 本板当前扮演的角色：默认底盘下板，可由 CMake 或编译器宏覆盖，也可直接在此处修改 */
#ifndef ROBOT_BOARD_ROLE
#define ROBOT_BOARD_ROLE BOARD_ROLE_GIMBAL
#endif

#if (ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS)
/* 下板（底盘）在 CAN 总线上的 ID 与对端（上板）ID */
#define BOARD_SELF_ID     2U
#define BOARD_PEER_ID     3U
#elif (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
/* 上板（云台）在 CAN 总线上的 ID 与对端（下板）ID */
#define BOARD_SELF_ID     3U
#define BOARD_PEER_ID     2U
#else
#error "Invalid ROBOT_BOARD_ROLE: expected BOARD_ROLE_CHASSIS (0) or BOARD_ROLE_GIMBAL (1)"
#endif

#endif /* BOARD_CONFIG_H */
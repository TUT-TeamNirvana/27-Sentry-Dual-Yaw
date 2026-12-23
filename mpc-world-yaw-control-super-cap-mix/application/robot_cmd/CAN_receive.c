/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       can_receive.c/h
  * @brief      CAN中断接收函数，接收电机数据.
  * @note       支持DJI电机 GM3508 GM2006 GM6020
  *             支持小米电机 Cybergear
  *             支持达妙电机 DM8009
  *             支持瓴控电机 MF9025
  * @history
  *  Version    Date            Author          Modification
  *  V2.0.0     Mar-27-2024     Penguin         1. 添加CAN发送函数和新的电机控制函数，解码中将CAN1 CAN2分开。
  *  V2.1.0     Mar-20-2024     Penguin         1. 添加DM电机的适配
  *  V2.2.0     May-22-2024     Penguin         1. 添加LK电机的适配
  *  V2.3.0     May-22-2024     Penguin         1. 添加板间通信数据解码
  *  V2.3.1     Apr-01-2024     Penguin         1. 添加了DJI电机离线的判断
  *
  @verbatim
  ==============================================================================
    dm电机设置：
    为了配合本框架，请在使用上位机进行设置时，将dm电机的master id 设置为 slave id + 0x50
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#include "CAN_receive.h"
#include "dual_yaw_can.h"

#include "CAN_cmd_lingzu.h"
#include "bsp_can.h"
#include "can_typedef.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "robot_param.h"
#include "gimbal_yaw_double.h"
#include "move_test.h"
#include "string.h"
#include <math.h>
#include "usb_debug.h"
#include "user_lib.h"

#define DATA_NUM 10

#define CAN_OFFLINE_TIME 100  // ms

// 接收数据
static DjiMotorMeasure_t CAN1_DJI_MEASURE[11];
static DjiMotorMeasure_t CAN2_DJI_MEASURE[11];

/* CyberGear and Lingzu/RobStride use the same type-2 extended-frame layout.
 * Keep one cache per node and decode with the selected motor's ranges. */
static CybergearMeasure_s CAN1_CYBERGEAR_MEASURE[LINGZU_NUM + 1U];
static CybergearMeasure_s CAN2_CYBERGEAR_MEASURE[LINGZU_NUM + 1U];

volatile uint32_t LingzuExtRxTotal;
volatile uint32_t LingzuExtRxType2;
volatile uint32_t LingzuExtRxMotorId;
volatile uint32_t LingzuLastExtId;

static DmMeasure_s CAN1_DM_MEASURE[DM_NUM];
static DmMeasure_s CAN2_DM_MEASURE[DM_NUM];

static LkMeasure_s CAN1_LK_MEASURE[LK_NUM];
static LkMeasure_s CAN2_LK_MEASURE[LK_NUM];

static SupCapMeasure_s SUP_CAP_MEASURE;

// static uint8_t OTHER_BOARD_DATA_ANY[DATA_NUM][8];
static uint16_t OTHER_BOARD_DATA_UINT16[DATA_NUM][4];
static CanBoardCommunicate_t RECEIVE_CBC = {
    // 板间通信数据缓存区
    .rc_data.rc.packed.offline = true,
};

static volatile uint32_t LAST_RECEIVE_TIME = 0;
static volatile uint32_t last_rc_time, last_gimbal_time;
static volatile bool board_seen, rc_seen, gimbal_seen, last_rc_offline = true;  // 上次接收时间

static bool ReadExtMotorMeasure(
    uint8_t can, uint8_t id, CybergearMeasure_s *snapshot)
{
    if (snapshot == NULL || id == 0U || id > LINGZU_NUM ||
        (can != 1U && can != 2U)) return false;
    const CybergearMeasure_s *source = can == 1U ?
        &CAN1_CYBERGEAR_MEASURE[id] : &CAN2_CYBERGEAR_MEASURE[id];
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(snapshot, source, sizeof(*snapshot));
    __set_PRIMASK(mask);
    return true;
}

/*-------------------- Decode --------------------*/

/**
 * @brief        DmFdbData: 获取DM电机反馈数据函数
 * @param[out]   dm_measure 达妙电机数据缓存
 * @param[in]    rx_data 指向包含反馈数据的数组指针
 * @note         从接收到的数据中提取DM电机的反馈信息，包括电机ID、状态、位置、速度、扭矩以及相关温度参数
 */
void DmFdbData(DmMeasure_s * dm_measure, uint8_t * rx_data)
{
    dm_measure->id = (rx_data[0]) & 0x0F;
    dm_measure->state = (rx_data[0]) >> 4;
    dm_measure->p_int = (rx_data[1] << 8) | rx_data[2];
    dm_measure->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
    dm_measure->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
    dm_measure->pos = uint_to_float(dm_measure->p_int, DM_P_MIN, DM_P_MAX, 16);  // (-12.5,12.5)
    dm_measure->vel = uint_to_float(dm_measure->v_int, DM_V_MIN, DM_V_MAX, 12);  // (-45.0,45.0)
    dm_measure->tor = uint_to_float(dm_measure->t_int, DM_T_MIN, DM_T_MAX, 12);  // (-18.0,18.0)
    dm_measure->t_mos = (float)(rx_data[6]);
    dm_measure->t_rotor = (float)(rx_data[7]);

    dm_measure->last_fdb_time = HAL_GetTick();
}

/**
 * @brief        DjiFdbData: 获取DJI电机反馈数据函数
 * @param[out]   dji_measure dji电机数据缓存
 * @param[in]    rx_data 反馈数据
 */
void DjiFdbData(DjiMotorMeasure_t * dji_measure, uint8_t * rx_data)
{
    if (((uint16_t)rx_data[0] << 8 | rx_data[1]) > 8191) return;
    dji_measure->last_ecd = dji_measure->ecd;
    dji_measure->ecd = (uint16_t)((rx_data)[0] << 8 | (rx_data)[1]);
    dji_measure->speed_rpm = (uint16_t)((rx_data)[2] << 8 | (rx_data)[3]);
    dji_measure->given_current = (uint16_t)((rx_data)[4] << 8 | (rx_data)[5]);
    dji_measure->temperate = (rx_data)[6];

    dji_measure->last_fdb_time = HAL_GetTick();
}

/**
 * @brief        LkFdbData: 获取LK电机反馈数据函数
 * @param[out]   dm_measure 电机数据缓存
 * @param[in]    rx_data 指向包含反馈数据的数组指针
 * @note         从接收到的数据中提取LK电机的反馈信息
 */
void LkFdbData(LkMeasure_s * lk_measure, uint8_t * rx_data)
{
    lk_measure->ctrl_id = rx_data[0];
    lk_measure->temprature = rx_data[1];
    lk_measure->iq = (uint16_t)(rx_data[3] << 8 | rx_data[2]);
    lk_measure->speed = (uint16_t)(rx_data[5] << 8 | rx_data[4]);
    lk_measure->encoder = (uint16_t)(rx_data[7] << 8 | rx_data[6]);

    lk_measure->last_fdb_time = HAL_GetTick();
}

#if SUP_CAP_ENABLE
/**
 * @brief        SupCapFdbData: 获取超级电容反馈数据函数
 * @param[out]   sup_cap_measure 超电反馈缓存
 * @param[in]    rx_data 0x051的8字节数据
 * @note         解析故障位、float32底盘功率、功率上限和电容能量
 */
static void SupCapFdbData(SupCapMeasure_s *sup_cap_measure, const uint8_t *rx_data)
{
    uint32_t chassis_power_bits =
        (uint32_t)rx_data[1] | ((uint32_t)rx_data[2] << 8) |
        ((uint32_t)rx_data[3] << 16) | ((uint32_t)rx_data[4] << 24);
    sup_cap_measure->status_flags = rx_data[0];
    sup_cap_measure->output_disabled =
        (rx_data[0] & SUP_CAP_OUTPUT_DISABLED_MASK) != 0U;
    memcpy(&sup_cap_measure->chassis_power, &chassis_power_bits, sizeof(float));
    sup_cap_measure->chassis_power_limit =
        (uint16_t)rx_data[5] | ((uint16_t)rx_data[6] << 8);
    sup_cap_measure->cap_energy = rx_data[7];
    sup_cap_measure->last_fdb_time = HAL_GetTick();
    sup_cap_measure->feedback_count++;
}
#endif

/**
 * @brief          若接收到的数据标识符为StdId则对应解码
 * @note           解码数据包括DJI电机数据与板间通信数据
 * @param[in]      CAN CAN口(CAN_1或CAN_2)
 * @param[in]      rx_header CAN接收数据头
 * @param[in]      rx_data CAN接收数据
 */
static void DecodeStdIdData(hcan_t * CAN, CAN_RxHeaderTypeDef * rx_header, uint8_t rx_data[8])
{
#if SUP_CAP_ENABLE
    const bool sup_cap_bus =
        (SUP_CAP_CAN == 1U && CAN == &hcan1) || (SUP_CAP_CAN == 2U && CAN == &hcan2);
    /* 0x051与DM_M1_ID相同，必须在通用电机分发前按总线优先识别。 */
    if (sup_cap_bus && rx_header->StdId == SUP_CAP_FEEDBACK_ID) {
        SupCapFdbData(&SUP_CAP_MEASURE, rx_data);
        return;
    }
#endif

#if defined(GIMBAL_DIRECT_YAW_DM_NATIVE_SPEED) && \
    GIMBAL_DIRECT_YAW_DM_NATIVE_SPEED && !GIMBAL_YAW_DOUBLE_ENABLE
    /* 普通云台Yaw使用DM-J4310：MST_ID=0反馈需显式映射到ESC_ID=5缓存槽。 */
    const bool gimbal_yaw_dm_bus =
        (GIMBAL_DIRECT_YAW_CAN == 1U && CAN == &hcan1) ||
        (GIMBAL_DIRECT_YAW_CAN == 2U && CAN == &hcan2);
    if (gimbal_yaw_dm_bus &&
        rx_header->StdId == GIMBAL_DIRECT_YAW_FEEDBACK_ID) {
        if ((rx_data[0] & 0x0FU) != GIMBAL_DIRECT_YAW_ID) return;
        DmMeasure_s *measure = GIMBAL_DIRECT_YAW_CAN == 1U
            ? &CAN1_DM_MEASURE[GIMBAL_DIRECT_YAW_ID - 1U]
            : &CAN2_DM_MEASURE[GIMBAL_DIRECT_YAW_ID - 1U];
        DmFdbData(measure, rx_data);
        return;
    }
#endif

#if GIMBAL_YAW_DOUBLE_ENABLE && \
    (MOTOR_TEST_MODE != MOTOR_TEST_DM_J4310_NATIVE_SPEED)
    /* 正式大Yaw的DM-J4310参数：ESC_ID=5、MST_ID=0、CTRL_MODE=3。
     * MST_ID并非框架历史使用的0x50+Slave ID，因此显式映射到ID 5缓存槽。 */
    const bool big_yaw_bus =
        (BIG_YAW_CAN == 1U && CAN == &hcan1) ||
        (BIG_YAW_CAN == 2U && CAN == &hcan2);
    if (big_yaw_bus && rx_header->StdId == BIG_YAW_FEEDBACK_ID) {
        if ((rx_data[0] & 0x0FU) != BIG_YAW_ID) return;
        DmMeasure_s *measure = BIG_YAW_CAN == 1U
            ? &CAN1_DM_MEASURE[BIG_YAW_ID - 1U]
            : &CAN2_DM_MEASURE[BIG_YAW_ID - 1U];
        DmFdbData(measure, rx_data);
        return;
    }
#endif

#if MOTOR_TEST_MODE == MOTOR_TEST_DM_J4310_NATIVE_SPEED
    /*
     * DM-J4310上位机参数：ESC_ID=5、MST_ID=0、CTRL_MODE=3，因此反馈标准帧ID为
     * 0x000，而不是框架历史约定的0x50+Slave ID。将该反馈显式映射到
     * Motor_s所读取的DM缓存槽；首字节低4位仍需匹配ESC_ID。
     */
    const bool dm_j4310_test_bus =
        (MOTOR_TEST_DM_CAN == 1U && CAN == &hcan1) ||
        (MOTOR_TEST_DM_CAN == 2U && CAN == &hcan2);
    if (dm_j4310_test_bus &&
        rx_header->StdId == MOTOR_TEST_DM_J4310_FEEDBACK_ID) {
        if ((rx_data[0] & 0x0FU) != MOTOR_TEST_DM_ID) return;
        DmMeasure_s *measure = MOTOR_TEST_DM_CAN == 1U
            ? &CAN1_DM_MEASURE[MOTOR_TEST_DM_ID - 1U]
            : &CAN2_DM_MEASURE[MOTOR_TEST_DM_ID - 1U];
        DmFdbData(measure, rx_data);
        return;
    }
#endif

    switch (rx_header->StdId) {  //电机解码
        case DJI_M1_ID:
        case DJI_M2_ID:
        case DJI_M3_ID:
        case DJI_M4_ID:
        case DJI_M5_ID:
        case DJI_M6_ID:
        case DJI_M7_ID:
        case DJI_M8_ID:
        case DJI_M9_ID:
        case DJI_M10_ID:
        case DJI_M11_ID: {  // 以上ID为DJI电机标识符
            static uint8_t i = 0;
            i = rx_header->StdId - DJI_M1_ID;
            if (CAN == &hcan1)  // 接收到的数据是通过 CAN1 接收的
            {
                DjiFdbData(&CAN1_DJI_MEASURE[i], rx_data);
            } else if (CAN == &hcan2)  // 接收到的数据是通过 CAN2 接收的
            {
                DjiFdbData(&CAN2_DJI_MEASURE[i], rx_data);
            }
            return;
        }
        case DM_M1_ID:
        case DM_M2_ID:
        case DM_M3_ID:
        case DM_M4_ID:
        case DM_M5_ID:
        case DM_M6_ID: {  // 以上ID为DM电机标识符
            static uint8_t i = 0;
            i = rx_header->StdId - DM_M1_ID;
            if (CAN == &hcan1)  // 接收到的数据是通过 CAN1 接收的
            {
                DmFdbData(&CAN1_DM_MEASURE[i], rx_data);
            } else if (CAN == &hcan2)  // 接收到的数据是通过 CAN2 接收的
            {
                DmFdbData(&CAN2_DM_MEASURE[i], rx_data);
            }
            return;
        }
        case LK_M1_ID:
        case LK_M2_ID:
        case LK_M3_ID:
        case LK_M4_ID: {  // 以上ID为LK电机标识符
            static uint8_t i = 0;
            i = rx_header->StdId - LK_M1_ID;
            if (CAN == &hcan1)  // 接收到的数据是通过 CAN1 接收的
            {
                LkFdbData(&CAN1_LK_MEASURE[i], rx_data);
            } else if (CAN == &hcan2)  // 接收到的数据是通过 CAN2 接收的
            {
                LkFdbData(&CAN2_LK_MEASURE[i], rx_data);
            }
            return;
        }
        default: {
            break;
        }
    }

    if (CAN != &hcan2) return; /* Board messages are restricted to CAN2. */
    if (BoardLinkHandleRx((uint16_t)rx_header->StdId, rx_data)) return;
    //板间通信数据解码
    // clang-format off
    uint16_t base_id   =  rx_header->StdId & 0x600;
    uint16_t type_id   = (rx_header->StdId >> TYPE_ID_OFFSET) & 0x07;
    uint16_t target_id = (rx_header->StdId >> TARGET_ID_OFFSET) & 0x07;
    uint16_t index_id  =  rx_header->StdId & 0x007;
    // clang-format on
    if (base_id != CAN_STD_ID_PACK_BASE && base_id != (CAN_STD_ID_ANY_BASE & 0x600U)) return;
    if (target_id != __SELF_BOARD_ID) return;
    /* Each valid payload refreshes its own timestamp below. */

    switch (type_id) {
        case CAN_STD_ID_Test: {
        } break;

        case CAN_STD_ID_Rc: {
            uint64_t bits = 0;
            for (unsigned i=0;i<8;i++) bits |= (uint64_t)rx_data[i] << (8*i);
            RC_ctrl_t next = RECEIVE_CBC.rc_data.rc_unpacked;
            if (index_id == 0) {
                for (unsigned i=0;i<5;i++) next.rc.ch[i]=(int16_t)((int32_t)((bits>>(11*i))&0x7FFU)-1024);
                next.rc.s[0]=(char)((bits>>55)&3U);
                next.rc.s[1]=(char)((bits>>57)&3U);
                if ((bits>>60) != 0 || !RC_DataValid(&next)) return;
                RECEIVE_CBC.rc_data.rc_unpacked = next;
                memcpy(RECEIVE_CBC.rc_data.rc.raw.data, rx_data, 8);
                last_rc_offline = (bits>>59)&1U;
                last_rc_time = LAST_RECEIVE_TIME = HAL_GetTick();
                rc_seen = board_seen = true;
            } else if (index_id == 1) {
                int32_t x=(int32_t)(bits&0x7FFFU), y=(int32_t)((bits>>16)&0x7FFFU);
                if (x>=16384) x-=32768;
                if (y>=16384) y-=32768;
                next.mouse.x=(int16_t)(x*2);
                next.mouse.y=(int16_t)(y*2);
                uint16_t z=(uint16_t)(bits>>32);
                next.mouse.z=(int16_t)(z<=32767 ? (int32_t)z : (int32_t)z-65536);
                next.mouse.press_l=(bits>>15)&1U;
                next.mouse.press_r=(bits>>31)&1U;
                next.key.v=(uint16_t)(bits>>48);
                RECEIVE_CBC.rc_data.rc_unpacked = next;
            } else return;
#if __CONTROL_LINK_RC == CL_RC_CAN
            memcpy((RC_ctrl_t *)get_remote_control_point(), &RECEIVE_CBC.rc_data.rc_unpacked, sizeof(RC_ctrl_t));
#endif
        } break;

        case CAN_STD_ID_Gimbal: {
            if (index_id != 0 || rx_data[4] > 1 || rx_data[5] > 1 || rx_data[6] || rx_data[7]) return;
            float yaw;
            memcpy(&yaw, rx_data, sizeof(yaw));
            if (!isfinite(yaw)) return;
            memcpy(&RECEIVE_CBC.gimbal_data.gimbal.raw.data, rx_data, 8);
            last_gimbal_time = LAST_RECEIVE_TIME = HAL_GetTick();
            gimbal_seen = board_seen = true;
        } break;
        default:
            break;
    }
}

/**
  * @brief          小米电机反馈帧解码（通信类型2）
  * @param[in]      p_motor 电机结构体
  * @param[in]      rx_data[8] CAN线接收到的数据
  * @note           将接收到的CAN线数据解码到电机结构体中
  * @retval         none
  */
static void CybergearRxDecode(Motor_s * p_motor, uint8_t rx_data[8])
{
    uint16_t decode_temp_mi;  //小米电机反馈数据解码缓冲
    decode_temp_mi = (rx_data[0] << 8 | rx_data[1]);
    p_motor->fdb.pos = ((float)decode_temp_mi - 32767.5f) / 32767.5f * 4 * 3.1415926f;

    decode_temp_mi = (rx_data[2] << 8 | rx_data[3]);
    p_motor->fdb.vel = ((float)decode_temp_mi - 32767.5f) / 32767.5f * 30.0f;

    decode_temp_mi = (rx_data[4] << 8 | rx_data[5]);
    p_motor->fdb.tor = ((float)decode_temp_mi - 32767.5f) / 32767.5f * 12.0f;

    decode_temp_mi = (rx_data[6] << 8 | rx_data[7]);
    p_motor->fdb.temp = (float)decode_temp_mi / 10.0f;
}

/**
 * @brief          若接收到的数据标识符为ExtId则对应解码
 * @note           解码数据包括cybergear电机数据与板间通信数据
 * @param[in]      CAN CAN口(CAN_1或CAN_2)
 * @param[in]      rx_header CAN接收数据头
 * @param[in]      rx_data CAN接收数据
 */
static void DecodeExtIdData(hcan_t * CAN, CAN_RxHeaderTypeDef * rx_header, uint8_t rx_data[8])
{
    if (CAN == &hcan1)
    {
        LingzuExtRxTotal++;
        LingzuLastExtId = rx_header->ExtId;
    }

    if (((rx_header->ExtId >> 24) & 0x1FU) != 2U) return;
    uint8_t motor_id = (uint8_t)(rx_header->ExtId >> 8);
    if (CAN == &hcan1)
    {
        LingzuExtRxType2++;
        LingzuExtRxMotorId = motor_id;
    }
    if (motor_id == 0U || motor_id > LINGZU_NUM) return;

    if (CAN == &hcan1)  // 接收到的数据是通过 CAN1 接收的
    {
        memcpy(&CAN1_CYBERGEAR_MEASURE[motor_id].ext_id, &rx_header->ExtId, 4);
        memcpy(CAN1_CYBERGEAR_MEASURE[motor_id].rx_data, rx_data, 8);
        CAN1_CYBERGEAR_MEASURE[motor_id].last_fdb_time = HAL_GetTick();
    } else if (CAN == &hcan2)  // 接收到的数据是通过 CAN2 接收的
    {
        memcpy(&CAN2_CYBERGEAR_MEASURE[motor_id].ext_id, &rx_header->ExtId, 4);
        memcpy(CAN2_CYBERGEAR_MEASURE[motor_id].rx_data, rx_data, 8);
        CAN2_CYBERGEAR_MEASURE[motor_id].last_fdb_time = HAL_GetTick();
    }
}

/*-------------------- Callback --------------------*/

/**
 * @brief          hal库CAN回调函数,接收电机数据
 * @param[in]      hcan:CAN句柄指针
 * @retval         none
 */
void HAL_CAN_RxFifo0MsgPendingCallback(hcan_t * hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK ||
        rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8) return;

    if (rx_header.IDE == CAN_ID_STD)  // 接收到的数据标识符为StdId
    {
        DecodeStdIdData(hcan, &rx_header, rx_data);
    } else if (rx_header.IDE == CAN_ID_EXT)  // 接收到的数据标识符为ExtId
    {
#if (GIMBAL_TYPE == GIMBAL_DOUBLE_YAW) && (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL)
        LingzuPitchReceive(hcan, rx_header.ExtId, rx_data);
#endif
        DecodeExtIdData(hcan, &rx_header, rx_data);
    }
}

/*-------------------- Get data --------------------*/

/**
 * @brief          获取DJI电机接收数据指针
 * @param[in]      can can口 (1 or 2)
 * @param[in]      i 电机接收数据索引,范围[0,11]
 * @return         DJI_Motor_Measure_Data
 * @note           如果输入值超出范围则返回CAN1_DJI_motor[1]
 */
const DjiMotorMeasure_t * GetDjiMotorMeasurePoint(uint8_t can, uint8_t i)
{
    if (i < 12) {
        if (can == 1) {
            return &CAN1_DJI_MEASURE[i];
        } else if (can == 2) {
            return &CAN2_DJI_MEASURE[i];
        }
    }
    return &CAN1_DJI_MEASURE[1];
}

/**
 * @brief          获取DJI电机反馈数据
 * @param[out]     p_motor 电机结构体 
 * @param[in]      p_dji_motor_measure 电机反馈数据缓存区
 * @return         none
 */
static void GetDjiFdbData(Motor_s * p_motor, const DjiMotorMeasure_t * p_dji_motor_measure)
{
    p_motor->fdb.vel = p_dji_motor_measure->speed_rpm * RPM_TO_OMEGA;
    p_motor->fdb.pos = p_dji_motor_measure->ecd * 2 * M_PI / 8192 - M_PI;
    p_motor->fdb.temp = p_dji_motor_measure->temperate;
    p_motor->fdb.curr = p_dji_motor_measure->given_current;
    p_motor->fdb.ecd = p_dji_motor_measure->ecd;

    uint32_t now = HAL_GetTick();
    if (now - p_dji_motor_measure->last_fdb_time > MOTOR_STABLE_RUNNING_TIME) {
        p_motor->offline = true;
    } else {
        p_motor->offline = false;
    }
}

/**
 * @brief          获取cybergear电机反馈数据
 * @param[out]     p_motor 电机结构体 
 * @param[in]      p_cybergear_measure 电机反馈数据缓存区
 * @return         none
 */
static void GetCybergearFdbData(Motor_s * p_motor, CybergearMeasure_s * p_cybergear_measure)
{
    CybergearRxDecode(p_motor, p_cybergear_measure->rx_data);
    uint32_t id;
    memcpy(&id, &p_cybergear_measure->ext_id, sizeof(id));
    p_motor->fdb.state = (id >> 22) & 3U;
    p_motor->offline =
        (uint32_t)(HAL_GetTick() - p_cybergear_measure->last_fdb_time) >
        MOTOR_STABLE_RUNNING_TIME;
}

static void GetLingzuFdbData(Motor_s *motor, const CybergearMeasure_s *measure)
{
    const uint8_t *data = measure->rx_data;
    const uint16_t position = (uint16_t)((uint16_t)data[0] << 8) | data[1];
    const uint16_t velocity = (uint16_t)((uint16_t)data[2] << 8) | data[3];
    const uint16_t torque = (uint16_t)((uint16_t)data[4] << 8) | data[5];
    uint32_t id;

    motor->fdb.pos = uint_to_float(
        position, -LINGZU_POSITION_LIMIT, LINGZU_POSITION_LIMIT, 16);
    motor->fdb.vel = uint_to_float(
        velocity, -LINGZU_FEEDBACK_SPEED_LIMIT,
        LINGZU_FEEDBACK_SPEED_LIMIT, 16);
    motor->fdb.tor = uint_to_float(
        torque, -LINGZU_TORQUE_LIMIT, LINGZU_TORQUE_LIMIT, 16);
    motor->fdb.temp = (float)(((uint16_t)data[6] << 8) | data[7]) * 0.1f;
    memcpy(&id, &measure->ext_id, sizeof(id));
    motor->fdb.state = (uint8_t)((id >> 22) & 3U);
    motor->offline =
        (uint32_t)(HAL_GetTick() - measure->last_fdb_time) >
        MOTOR_STABLE_RUNNING_TIME;
}

CybergearModeState_e GetCybergearModeState(Motor_s * p_motor)
{
    if (p_motor->type != CYBERGEAR_MOTOR || p_motor->id > CYBERGEAR_NUM ||
        (p_motor->can != 1 && p_motor->can != 2)) return UNDEFINED_MODE;
    CybergearMeasure_s measure;
    uint32_t id;
    if (!ReadExtMotorMeasure(p_motor->can, p_motor->id, &measure))
        return UNDEFINED_MODE;
    memcpy(&id, &measure.ext_id, sizeof(id));
    return (CybergearModeState_e)((id >> 22) & 3U);
}

/**
 * @brief          获取DM电机反馈数据
 * @param[out]     motor 电机结构体 
 * @param[in]      dm_measure 电机反馈数据缓存区
 * @return         none
 */
static void GetDmFdbData(Motor_s * motor, const DmMeasure_s * dm_measure)
{
    motor->fdb.pos = dm_measure->pos;
    motor->fdb.vel = dm_measure->vel;
    motor->fdb.tor = dm_measure->tor;
    motor->fdb.temp = dm_measure->t_mos;
    motor->fdb.state = dm_measure->state;

    uint32_t now = HAL_GetTick();
    uint32_t feedback_timeout_ms = MOTOR_STABLE_RUNNING_TIME;
#if defined(GIMBAL_DIRECT_YAW_DM_NATIVE_SPEED) && \
    GIMBAL_DIRECT_YAW_DM_NATIVE_SPEED
    if (motor->type == DM_4310 && motor->can == GIMBAL_DIRECT_YAW_CAN &&
        motor->id == GIMBAL_DIRECT_YAW_ID) {
        feedback_timeout_ms = GIMBAL_DIRECT_YAW_FEEDBACK_TIMEOUT_MS;
    }
#endif
    if (now - dm_measure->last_fdb_time > feedback_timeout_ms) {
        motor->offline = true;
    } else {
        motor->offline = false;
    }
}

/**
 * @brief          获取LK电机反馈数据
 * @param[out]     motor 电机结构体 
 * @param[in]      lk_measure 电机反馈数据缓存区
 * @return         none
 */
static void GetLkFdbData(Motor_s * motor, const LkMeasure_s * lk_measure)
{
    motor->fdb.pos = uint_to_float(lk_measure->encoder, -M_PI, M_PI, 16);
    motor->fdb.vel = lk_measure->speed * DEGREE_TO_RAD;
    motor->fdb.curr = lk_measure->iq * MF_CONTROL_TO_CURRENT;
    motor->fdb.temp = lk_measure->temprature;

    uint32_t now = HAL_GetTick();
    if (now - lk_measure->last_fdb_time > MOTOR_STABLE_RUNNING_TIME) {
        motor->offline = true;
    } else {
        motor->offline = false;
    }
}

/**
 * @brief          获取接收数据
 * @param[out]     p_motor 电机结构体
 * @return         none
 */
void GetMotorMeasure(Motor_s * p_motor)
{
    switch (p_motor->type) {
        case DJI_M2006:
        case DJI_M3508: {
            const DjiMotorMeasure_t * p_dji_motor_measure =
                GetDjiMotorMeasurePoint(p_motor->can, p_motor->id - 1);
            GetDjiFdbData(p_motor, p_dji_motor_measure);
        } break;
        case DJI_M6020: {
            const DjiMotorMeasure_t * p_dji_motor_measure =
                GetDjiMotorMeasurePoint(p_motor->can, p_motor->id + 3);
            GetDjiFdbData(p_motor, p_dji_motor_measure);
        } break;
        case CYBERGEAR_MOTOR: {
            CybergearMeasure_s measure;
            if (p_motor->id > CYBERGEAR_NUM ||
                !ReadExtMotorMeasure(p_motor->can, p_motor->id, &measure))
                p_motor->offline = true;
            else
                GetCybergearFdbData(p_motor, &measure);
        } break;
        case DM_4310:
        case DM_4340:
        case DM_8009: {
            if (p_motor->can == 1) {
                GetDmFdbData(p_motor, &CAN1_DM_MEASURE[p_motor->id - 1]);
            } else {
                GetDmFdbData(p_motor, &CAN2_DM_MEASURE[p_motor->id - 1]);
            }
        } break;
        case MF_9025: {
            if (p_motor->can == 1) {
                GetLkFdbData(p_motor, &CAN1_LK_MEASURE[p_motor->id - 1]);
            } else {
                GetLkFdbData(p_motor, &CAN2_LK_MEASURE[p_motor->id - 1]);
            }
        } break;
        case LINGZU_MOTOR: {
            CybergearMeasure_s measure;
            if (!ReadExtMotorMeasure(
                    p_motor->can, p_motor->id, &measure)) {
                p_motor->offline = true;
            } else {
                GetLingzuFdbData(p_motor, &measure);
            }
        } break;
        default:
            break;
    }
}

/**
 * @brief 获取板间通信数据
 * @param data_id 数据ID
 * @param data_offset 数据位置偏移
 * @return none
 */
uint16_t GetOtherBoardDataUint16(uint8_t data_id, uint8_t data_offset)
{
    return OTHER_BOARD_DATA_UINT16[data_id][data_offset];
}

/**
 * @brief          获取超级电容反馈数据
 * @param[out]     p_sup_cap 超级电容原始反馈快照
 * @note           与CAN接收中断互斥复制，避免跨字段撕裂
 * @return         none
 */
void GetSupCapMeasure(SupCapMeasure_s *p_sup_cap)
{
    if (p_sup_cap == NULL) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    memcpy(p_sup_cap, &SUP_CAP_MEASURE, sizeof(SupCapMeasure_s));
    __set_PRIMASK(mask);
}

bool GetBoardCanOffline(void)
{
    if (!board_seen || (uint32_t)(HAL_GetTick() - LAST_RECEIVE_TIME) >= CAN_OFFLINE_TIME) return true;
    return false;
}

bool GetCanRcOffline(void)
{
    if (!rc_seen || (uint32_t)(HAL_GetTick() - last_rc_time) >= CAN_OFFLINE_TIME) return true;
    return last_rc_offline;
}

/* Read payload and timestamp together; a new ISR frame cannot split a snapshot. */
static bool ReadGimbal(uint8_t data[8])
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool seen = gimbal_seen;
    uint32_t received = last_gimbal_time;
    memcpy(data, RECEIVE_CBC.gimbal_data.gimbal.raw.data, 8);
    __set_PRIMASK(mask);
    return seen && (uint32_t)(HAL_GetTick() - received) < CAN_OFFLINE_TIME && !data[4];
}

float GetCanGimbalYawMotorPos(void)
{
    uint8_t data[8];
    float yaw = 0;
    if (ReadGimbal(data)) memcpy(&yaw, data, sizeof(yaw));
    return yaw;
}

bool GetCanGimbalInitJudge(void)
{
    uint8_t data[8];
    return ReadGimbal(data) && data[5] != 0;
}
/************************ END OF FILE ************************/

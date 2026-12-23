/**
  ****************************(C) COPYRIGHT 2025 Polarbear****************************
  * @file       remote_control.c/h
  * @brief      遥控器处理，遥控器是通过类似SBUS的协议传输，利用DMA传输方式节约CPU
  *             资源，利用串口空闲中断来拉起处理函数，同时提供一些掉线重启DMA，串口
  *             的方式保证热插拔的稳定性。
  * @note       该任务是通过串口中断启动，不是freeRTOS任务
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *  V2.0.0     Feb-17-2025     Penguin         1. support RC AT9S PRO
  *                                             2. support RC HT8A
  *                                             3. support normal sbus RC in struct Sbus_t
  *  V2.0.1     Feb-25-2025     Penguin         1. support RC ET08A
  *
  @verbatim
  ==============================================================================
  使用At9sPro遥控器时请设置5通为SwE，6通为SwG

  注：使用非DT7遥控器时，需要先检查通道值数据是否正常（一般遥控器都带有通道值数据偏移功能，将通道值中值移动到正确数值后再使用）
      AT9S PRO 遥控器中值为 1000
      HT8A 遥控器中值为 992
      ET08A 遥控器中值为 1024
  
  ET08A 遥控器设置指南：
    1. 设置 主菜单->系统设置->摇杆模式 为模式2
    2. 设置 主菜单->通用功能->通道设置 5通道为 [辅助1 SB --] 6通道为 [辅助2 SC --]
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2025 Polarbear****************************
  */

// clang-format off
#include "remote_control.h"

#include "main.h"

#include "bsp_usart.h"
#include "string.h"

#include "detect_task.h"
#include "robot_param.h"
#include "CAN_receive.h"

// 遥控器掉线时间阈值
#define RC_LOST_TIME 100  // ms
// 非dt7遥控器连续断线上线次数（超过认为断连）
#define SBUS_MAX_LOST_NUN 10

//遥控器出错数据上限
#define RC_CHANNAL_ERROR_VALUE 700

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;


//取正函数

/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);

#if (__RC_TYPE == RC_AT9S_PRO)
static void At9sProSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);
#elif (__RC_TYPE == RC_HT8A)
static void Ht8aSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);
#elif (__RC_TYPE == RC_ET08A)
static void Et08aSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);
#endif

//remote control data 
//遥控器控制变量
RC_ctrl_t rc_ctrl;
Sbus_t sbus = {.connect_flag = 0xFF};

//接收原始数据，为18个字节，给了36个字节长度，防止DMA传输越界
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

// 上一次接收数据的时间
static volatile uint32_t last_receive_time = 0;
static volatile bool rc_valid;
volatile uint32_t rc_invalid_frames, rc_uart_errors;
// 记录连续接收数据的次数
static volatile uint32_t receive_count = 0;
// 记录非dt7的sbus遥控器连续断连次数
static uint32_t sbus_lost_count = SBUS_MAX_LOST_NUN + 5;


#if (__RC_TYPE != RC_DT7)
static uint8_t connected_flag;  // 遥控器连接标志位
#endif  // __RC_TYPE != RC_DT7

/**
  * @brief          remote control init
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         none
  */
void remote_control_init(void)
{
    rc_valid = false;
    receive_count = 0;
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    RC_Init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
#if (__RC_TYPE == RC_AT9S_PRO)
    connected_flag = AT9S_PRO_RC_CONNECTED_FLAG;
#elif (__RC_TYPE == RC_HT8A)
    connected_flag = HT8A_RC_CONNECTED_FLAG;
#elif (__RC_TYPE == RC_ET08A)
    connected_flag = ET08A_RC_CONNECTED_FLAG;
#endif
}
/**
  * @brief          get remote control data point
  * @param[in]      none
  * @retval         remote control data point
  */
/**
  * @brief          获取遥控器数据指针
  * @param[in]      none
  * @retval         遥控器数据指针
  */
const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

/**
  * @brief          获取SBUS遥控器数据指针
  * @param[in]      none
  * @retval         SBUS遥控器数据指针
  */
const Sbus_t *get_sbus_point(void)
{
    return &sbus;
}

//判断遥控器数据是否出错，
bool RC_DataValid(const RC_ctrl_t *data)
{
    if (data == NULL) return false;
    for (unsigned i = 0; i < 5; i++)
        if (data->rc.ch[i] < -660 || data->rc.ch[i] > 660) return false;
    for (unsigned i = 0; i < 2; i++)
        if (data->rc.s[i] < 1 || data->rc.s[i] > 3) return false;
    return data->mouse.press_l <= 1 && data->mouse.press_r <= 1;
}

static void InvalidateRemote(void)
{
    rc_valid = false;
    receive_count = 0;
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
}

uint8_t RC_data_is_error(void)
{
    if (RC_DataValid(&rc_ctrl)) return 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    InvalidateRemote();
    __set_PRIMASK(mask);
    return 1;
}

/* 读取遥控器数据的快照：在关中断下拷贝当前遥控器数据，避免与中断更新竞争；
 * 再根据配置的控制链路类型判断遥控器是否在线，并做数据合法性校验。
 * 返回 true 表示遥控器在线且数据有效，同时 *out 携带最新数据；
 * 返回 false 表示离线或数据非法，此时 *out 被清零。 */
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    if (out == NULL) return false;

    /* 关中断保护，原子地拷贝遥控器数据及相关标志，防止被接收中断打断产生半新半旧的数据 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = rc_ctrl;                                 /* 遥控器原始数据快照 */
    bool valid = rc_valid;                          /* 数据是否曾经有效 */
    uint32_t count = receive_count, last = last_receive_time;  /* 接收帧数与最近接收时刻 */
    __set_PRIMASK(mask);

#if __CONTROL_LINK_RC == CL_RC_CAN
    /* 控制链路走 CAN：以 CAN 遥控器是否离线作为在线依据 */
    bool online = !GetCanRcOffline();
#else
    /* 默认（SBUS 等）：要求数据有效、接收帧数足够多、且最近一次接收未超时 */
    bool online = valid && count > 5 && (uint32_t)(HAL_GetTick() - last) < RC_LOST_TIME;
#if __RC_TYPE != RC_DT7
    /* 非 DT7 遥控器还需额外判断 SBUS 丢帧数未超过上限 */
    online = online && sbus_lost_count <= SBUS_MAX_LOST_NUN;
#endif
#endif

    /* 最终再做一次数据合法性校验（各通道量程、拨杆、鼠标按键等） */
    online = online && RC_DataValid(out);

    /* 离线或数据非法时，清空输出快照，避免上层使用陈旧数据 */
    if (!online) memset(out, 0, sizeof(*out));
    return online;
}

void slove_RC_lost(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}
void slove_data_error(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}

/* DMA double buffering is retained. Decode to a temporary frame, then publish. */
void USART3_IRQHandler(void)
{
    uint32_t flags = huart3.Instance->SR;
    if (flags & (UART_FLAG_PE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        rc_uart_errors++;
        InvalidateRemote();
        RC_restart(SBUS_RX_BUF_NUM);
        return;
    }
    if (flags & UART_FLAG_IDLE) {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        __HAL_DMA_DISABLE(&hdma_usart3_rx);
        /* EN must be clear before NDTR and CT can be changed. Bounded wait only. */
        unsigned attempts = 32;
        while ((hdma_usart3_rx.Instance->CR & DMA_SxCR_EN) && --attempts) { }
        if (!attempts) { InvalidateRemote(); rc_uart_errors++; return; }
        uint16_t length = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
        unsigned completed = (hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) ? 1U : 0U;
        hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
        hdma_usart3_rx.Instance->CR ^= DMA_SxCR_CT;
        __HAL_DMA_ENABLE(&hdma_usart3_rx);
        RC_ctrl_t next = {0};
        bool valid = false;
#if __RC_TYPE == RC_DT7
        valid = RC_DecodeDT7(sbus_rx_buf[completed], length, &next);
#else
        if (length == SBUS_RC_FRAME_LENGTH) {
#if __RC_TYPE == RC_AT9S_PRO
            At9sProSbusToRc(sbus_rx_buf[completed], &next);
#elif __RC_TYPE == RC_HT8A
            Ht8aSbusToRc(sbus_rx_buf[completed], &next);
#elif __RC_TYPE == RC_ET08A
            Et08aSbusToRc(sbus_rx_buf[completed], &next);
#endif
            valid = RC_DataValid(&next);
        }
#endif
        if (!valid) { rc_invalid_frames++; InvalidateRemote(); return; }
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_receive_time) >= RC_LOST_TIME) receive_count = 0;
        if (receive_count != UINT32_MAX) receive_count++;
        rc_ctrl = next;
        last_receive_time = now;
        rc_valid = true;
        detect_hook(DBUS_TOE);
        /* CAN2 communication task forwards snapshots; UART1 is not used as a second writer. */
    } else if (flags & UART_FLAG_RXNE) {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
    }
}

/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          //!< Channel 2
                         (sbus_buf[4] << 10)) &0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;                       //!< Switch right
    rc_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
    rc_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    rc_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
    rc_ctrl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left Is Press ?
    rc_ctrl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press ?
    rc_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 //NULL

    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
}

// SBUS通道解析
bool RC_DecodeDT7(const uint8_t *frame, uint16_t length, RC_ctrl_t *out)
{
    if (frame == NULL || out == NULL || length != RC_FRAME_LENGTH) return false;
    RC_ctrl_t next = {0};
    sbus_to_rc(frame, &next);
    uint16_t roller = (uint16_t)(frame[16] | (uint16_t)frame[17] << 8);
    if (roller == 0) next.rc.ch[4] = 0;
    if (!RC_DataValid(&next)) return false;
    *out = next;
    return true;
}

#define SBUS_DECODE()                                                                 \
    sbus.ch[0] =((sbus_buf[2]<<8)   + (sbus_buf[1])) & 0x07ff;                        \
    sbus.ch[1] =((sbus_buf[3]<<5)   + (sbus_buf[2]>>3)) & 0x07ff;                     \
    sbus.ch[2] =((sbus_buf[5]<<10)  + (sbus_buf[4]<<2) + (sbus_buf[3]>>6)) & 0x07ff;  \
    sbus.ch[3] =((sbus_buf[6]<<7)   + (sbus_buf[5]>>1)) & 0x07ff;                     \
    sbus.ch[4] =((sbus_buf[7]<<4)   + (sbus_buf[6]>>4)) & 0x07ff;                     \
    sbus.ch[5] =((sbus_buf[9]<<9)   + (sbus_buf[8]<<1) + (sbus_buf[7]>>7)) & 0x07ff;  \
    sbus.ch[6] =((sbus_buf[10]<<6)  + (sbus_buf[9]>>2)) & 0x07ff;                     \
    sbus.ch[7] =((sbus_buf[11]<<3)  + (sbus_buf[10]>>5)) & 0x07ff;                    \
    sbus.ch[8] =((sbus_buf[13]<<8)  + (sbus_buf[12])) & 0x07ff;                       \
    sbus.ch[9] =((sbus_buf[14]<<5)  + (sbus_buf[13]>>3)) & 0x07ff;                    \
    sbus.ch[10]=((sbus_buf[16]<<10) + (sbus_buf[15]<<2) + (sbus_buf[14]>>6)) & 0x07ff;\
    sbus.ch[11]=((sbus_buf[17]<<7)  + (sbus_buf[16]>>1)) & 0x07ff;                    \
    sbus.ch[12]=((sbus_buf[18]<<4)  + (sbus_buf[17]>>4)) & 0x07ff;                    \
    sbus.ch[13]=((sbus_buf[20]<<9)  + (sbus_buf[19]<<1) + (sbus_buf[18]>>7)) & 0x07ff;\
    sbus.ch[14]=((sbus_buf[21]<<6)  + (sbus_buf[20]>>2)) & 0x07ff;                    \
    sbus.ch[15]=((sbus_buf[22]<<3)  + (sbus_buf[21]>>5)) & 0x07ff;                    \
    sbus.connect_flag = sbus_buf[23];

/* SBUS 连接/丢帧判断：
 *   帧的第 24 字节（sbus_buf[23]）是 flags：bit0/1=ch17/ch18，bit2=失控保护(F/S)，
 *   bit3=丢帧(frame lost)。只要 F/S 和丢帧两个 bit 都清 0 就算正常。
 *   原实现拿整个字节去 == connected_flag，会受 ch17/ch18 位影响而误判离线
 *   （rc 被拉成 0，mode 永远 LOCK → 表现就是"连上了但无法控制"）。 */
#define SBUS_LOST_CHECK()                                      \
    if ((sbus.connect_flag & 0x0Cu) == 0u) {                   \
        sbus_lost_count = 0;                                   \
    } else {                                                   \
        sbus_lost_count++;                                     \
    }

// DT7遥控器特殊通道置零
#define SPECIAL_CHANNEL_SET_SERO()\
    rc_ctrl->mouse.x = 0;         \
    rc_ctrl->mouse.y = 0;         \
    rc_ctrl->mouse.z = 0;         \
    rc_ctrl->mouse.press_l = 0;   \
    rc_ctrl->mouse.press_r = 0;   \
    rc_ctrl->key.v = 0;           \
    rc_ctrl->rc.ch[4] = 0;        \

#if (__RC_TYPE == RC_AT9S_PRO)

/**
  * @brief          AT9S PRO 遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指针
  * @retval         none
  */
static void At9sProSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    // SBUS通道解析
    SBUS_DECODE()
    SBUS_LOST_CHECK()

    // 将SBUS通道数据转换为DT7遥控器数据，方便兼容使用
    rc_ctrl->rc.ch[0] =  (sbus.ch[0] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800.0f * 660;
    rc_ctrl->rc.ch[1] = -(sbus.ch[1] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800.0f * 660;
    rc_ctrl->rc.ch[2] =  (sbus.ch[3] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800.0f * 660;
    rc_ctrl->rc.ch[3] =  (sbus.ch[2] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800.0f * 660;

    static char sw_mapping[3] = {RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
    rc_ctrl->rc.s[0] = sw_mapping[(sbus.ch[5] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800 + 1];
    rc_ctrl->rc.s[1] = sw_mapping[(sbus.ch[4] - AT9S_PRO_RC_CH_VALUE_OFFSET) / 800 + 1];

    // AT9S PRO 遥控器没有鼠标和键盘数据
    SPECIAL_CHANNEL_SET_SERO()
}

#elif (__RC_TYPE == RC_HT8A)

/**
  * @brief          HT8A 遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指针
  * @retval         none
  */
static void Ht8aSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    // SBUS通道解析
    SBUS_DECODE()
    SBUS_LOST_CHECK()

    // 将SBUS通道数据转换为DT7遥控器数据，方便兼容使用
    rc_ctrl->rc.ch[0] =  (sbus.ch[0] - HT8A_RC_CH013_VALUE_OFFSET) / 560.0f * 660;
    rc_ctrl->rc.ch[1] =  (sbus.ch[1] - HT8A_RC_CH013_VALUE_OFFSET) / 560.0f * 660;
    rc_ctrl->rc.ch[2] =  (sbus.ch[3] - HT8A_RC_CH013_VALUE_OFFSET) / 560.0f * 660;
    rc_ctrl->rc.ch[3] =  (sbus.ch[2] - HT8A_RC_CH247_VALUE_OFFSET) / 800.0f * 660;

    static char sw_mapping[3] = {RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
    rc_ctrl->rc.s[0] = sw_mapping[(sbus.ch[7] - HT8A_RC_CH247_VALUE_OFFSET) / 800 + 1];
    rc_ctrl->rc.s[1] = sw_mapping[(sbus.ch[4] - HT8A_RC_CH247_VALUE_OFFSET) / 800 + 1];

    // HT8A 遥控器没有鼠标和键盘数据
    SPECIAL_CHANNEL_SET_SERO()
}

#elif (__RC_TYPE == RC_ET08A)

/**
  * @brief          ET08A 遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指针
  * @retval         none
  */
/* 三档开关解码：把 11bit SBUS 通道值映射成 RC_SW_UP/MID/DOWN。
 * 按 0..2047 三等分，兼容两种常见量程（低/中/高 = 0/1024/2047 或 172/992/1811）。
 * 如果实车发现方向反了（上/下颠倒），把下面的顺序改一下即可。 */
static char sbus_to_sw(uint16_t v)
{
    static const char sw_mapping[3] = {RC_SW_UP, RC_SW_MID, RC_SW_DOWN};
    int idx;
    if (v < 600) {
        idx = 0;                 // 低 → UP
    } else if (v > 1500) {
        idx = 2;                 // 高 → DOWN
    } else {
        idx = 1;                 // 中 → MID
    }
    return sw_mapping[idx];
}

static void Et08aSbusToRc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl){
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    // SBUS通道解析
    SBUS_DECODE()
    SBUS_LOST_CHECK()

    // 将SBUS通道数据转换为DT7遥控器数据，方便兼容使用
    rc_ctrl->rc.ch[0] =  (sbus.ch[0] - ET08A_RC_CH_VALUE_OFFSET) / 671.0f * 660;
    rc_ctrl->rc.ch[1] = -(sbus.ch[1] - ET08A_RC_CH_VALUE_OFFSET) / 671.0f * 660;
    rc_ctrl->rc.ch[2] =  (sbus.ch[3] - ET08A_RC_CH_VALUE_OFFSET) / 671.0f * 660;
    rc_ctrl->rc.ch[3] =  (sbus.ch[2] - ET08A_RC_CH_VALUE_OFFSET) / 671.0f * 660;

    // 三档开关解码：
    //   原实现 `(ch - 1024)/670 + 1` 在 ch 是 uint16_t 时，小于 1024 会无符号下溢，
    //   下标跑出 3 元素数组 → 读到垃圾值，表现就是"切拨杆 sw 不变"。
    //   这里改成按 0..2047 三等分判档，对 172/992/1811 和 0/1024/2047 两种量程都成立。
    rc_ctrl->rc.s[0] = sbus_to_sw(sbus.ch[5]);
    rc_ctrl->rc.s[1] = sbus_to_sw(sbus.ch[4]);

    // ET08A 遥控器没有鼠标和键盘数据
    SPECIAL_CHANNEL_SET_SERO()
}

#endif

#undef SBUS_DECODE
#undef SPECIAL_CHANNEL_SET_SERO

// clang-format on

/******************************************************************/
/* API                                                            */
/*----------------------------------------------------------------*/
/* function:      GetRcOffline                                    */
/*                GetDt7RcCh                                      */
/*                GetDt7RcSw                                      */
/*                GetDt7MouseSpeed                                */
/*                GetDt7Mouse                                     */
/*                GetDt7Keyboard                                  */
/******************************************************************/

/**
  * @brief          获取遥控器是否离线。
  * @retval         true:离线，false:在线
  */
bool GetRcOffline(void)
{
    RC_ctrl_t snapshot;
    return !RC_ReadSnapshot(&snapshot);
}

/**
  * @brief          调试用：累计收到的遥控器帧数
  */
uint32_t GetRcReceiveCount(void) { return receive_count; }

/**
  * @brief          调试用：SBUS 连续丢帧计数
  */
uint32_t GetSbusLostCount(void) { return sbus_lost_count; }

/**
  * @brief          获取DT7遥控器通道值。
  * @param[in]      ch 通道id，0-右平, 1-右竖, 2-左平, 3-左竖, 4-左滚轮，配合ch id宏进行使用
  * @retval         DT7遥控器通道值，范围为 [−1,1]
  */
float GetDt7RcCh(uint8_t ch) { return rc_ctrl.rc.ch[ch] * RC_TO_ONE; }
/**
  * @brief          获取DT7遥控器拨杆值，可配合switch_is_xxx系列宏函数使用。
  * @param[in]      sw 通道id，0-右, 1-左，配合sw id宏进行使用
  * @retval         DT7遥控器拨杆值，范围为{1,2,3}
  */
inline char GetDt7RcSw(uint8_t sw) { return rc_ctrl.rc.s[sw]; }
/**
  * @brief          获取鼠标axis轴的移动速度
  * @param[in]      axis 轴id, 0-, 1-, 2-，配合轴id宏进行使用
  * @retval         鼠标axis轴移动速度，范围为[,]
  */
float GetDt7MouseSpeed(uint8_t axis)
{
    switch (axis) {
        case AX_X:
            return rc_ctrl.mouse.x;
        case AX_Y:
            return rc_ctrl.mouse.y;
        case AX_Z:
            return rc_ctrl.mouse.z;
        default:
            return 0;
    }
}
/**
  * @brief          获取鼠标按键信息
  * @param[in]      key 按键id，配合按键id宏进行使用
  * @retval         鼠标按键是否被按下
  */
bool GetDt7Mouse(uint8_t key)
{
    switch (key) {
        case KEY_LEFT:
            return rc_ctrl.mouse.press_l;
        case KEY_RIGHT:
            return rc_ctrl.mouse.press_r;
        default:
            return 0;
    }
}
/**
  * @brief          获取键盘按键信息
  * @param[in]      key 按键id，配合按键id宏进行使用
  * @retval         键盘按键是否被按下
  */
bool GetDt7Keyboard(uint8_t key) { return rc_ctrl.key.v & ((uint16_t)1 << key); }
/*------------------------------ End of File ------------------------------*/
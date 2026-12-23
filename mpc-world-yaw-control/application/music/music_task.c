

#include "music_task.h"

#include "bsp_buzzer.h"
#include "chassis_omni.h"
#include "cmsis_os.h"
#include "data_exchange.h"
#include "fifo.h"
#include "motor.h"
#include "music.h"
#include "music_calibrate.h"
#include "music_canon.h"
#include "music_castle_in_the_sky.h"
#include "music_deja_vu.h"
#include "music_error.h"
#include "music_gong_xi_fa_cai.h"
#include "music_hao_yun_lai.h"
#include "music_meow.h"
#include "music_motor_offline.h"
#include "music_rc_offline.h"
#include "music_referee.h"
#include "music_see_you_again.h"
#include "music_start.h"
#include "music_typedef.h"
#include "music_unity.h"
#include "music_you.h"
#include "referee.h"
#include "remote_control.h"
#include "stm32f4xx_hal.h"

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t music_high_water;
#endif

#define ABNORMAL_WARNING_INTERVAL 5000  // ms
#define LINGZU_OFFLINE_DEBOUNCE_MS 50   // ms，过滤上电注册到首帧反馈的短暂离线

// 启用遥控器离线报警
#define ENABLE_ALARM_RC_OFFLINE false
// 启用电机离线报警
#define ENABLE_ALARM_MOTOR_OFFLINE true
// 启用灵族电机离线报警（上板）
#define ENABLE_ALARM_LINGZU_OFFLINE true
// 启用裁判系统离线检测
#define ENABLE_CHECK_REFEREE_OFFLINE true

#define STEP_INIT 1
#define STEP_NORMAL 2

#define PLAY_LIST_FIFO_BUF_LENGTH 10

#define is_play_cali()                                                                 \
    (is_play == CALI_BEGIN || is_play == CALI_MIDDLE_TIME || is_play == CALI_GIMBAL || \
     is_play == CALI_IMU || is_play == CALI_CHASSIS)

#define SET_MUSIC_TO_PLAY(MUSIC_INDEX) \
    if (is_play < MUSIC_INDEX) {       \
        is_play = MUSIC_INDEX;         \
        play_id = 0;                   \
    }

// Enum Declarations，根据优先级排列，越后面优先级越高
typedef enum {
    PLAY_NONE = 0,
    POWER_UP,
    CALI_BEGIN,
    CALI_MIDDLE_TIME,
    CALI_GIMBAL,
    CALI_IMU,
    CALI_CHASSIS,
    PLAY_MOTOR_OFFLINE,
    PLAY_RC_OFFLINE,
} Playing_e;

typedef enum {
    start = 0,
    motor_offline,
    rc_offline,
    canon,
    castle_in_the_sky,
    deja_vu,
    error,
    gong_xi_fa_cai,
    hao_yun_lai,
    meow,
    referee,
    see_you_again,
    unity,
    you,
} MusicIndex_e;

// Variable Declarations
static uint8_t music_step = STEP_INIT;

Playing_e is_play = POWER_UP;
fifo_s_t play_list_fifo;
uint8_t play_list_fifo_buf[PLAY_LIST_FIFO_BUF_LENGTH];

static MusicInfo_s MUSICS[20];
static uint32_t now = 0;
static uint32_t start_time = 0;
static uint32_t play_id = 0;  // 0为保留音符，不使用

static uint32_t task_count = 0;
static uint32_t last_abnormal_warning_time = 0;
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
static bool lingzu_was_offline = false;
static bool lingzu_offline_pending = false;
static uint32_t lingzu_offline_since = 0;
#else
static bool chassis_motor_offline_last;
static bool see_you_again_played = false;
#endif
// static uint32_t last_task_time = 0;
// static uint32_t task_duration = 0;

/**
 * @brief 播放音乐
 * @param  none
 * @return 结束1 未结束0
 */
bool PlayMusic(MusicInfo_s * music_info, float volume)
{
    now = HAL_GetTick();
    bool end = false;

    if (play_id == 0) {
        start_time = now;
        play_id++;
        buzzer_note(music_info->notes[play_id].note, volume);
    }
    if (now - start_time >= music_info->notes[play_id].end) {
        play_id++;
        if (play_id > music_info->last_note_id) {
            end = true;
            play_id = 0;
            buzzer_note(0, 0.1);
        } else {
            buzzer_note(music_info->notes[play_id].note, volume);
        }
    }

    return end;
}

/*******************************************************************************/
/* Main Functions                                                              */
/*     music_task                                                              */
/*     MusicInit                                                               */
/*     MusicPlay                                                               */
/*******************************************************************************/

static void MusicInit(void);
static void MusicPlay(void);

static bool AnyChassisMotorOffline(void)
{
#if (CHASSIS_TYPE == CHASSIS_OMNI_WHEEL)
    ChassisStatus_t status;
    return ChassisReadStatus(&status) && status.initialized &&
           !status.motors_online;
#else
    return false;
#endif
}

void music_task(void const * pvParameters)
{
    // 初始化音乐
    MusicInit();

    while (1) {
        task_count++;
        MusicPlay();
        // 系统延时
        vTaskDelay(MUSIC_TASK_TIME_MS);

#if INCLUDE_uxTaskGetStackHighWaterMark
        music_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

static void MusicInit(void)
{
    fifo_s_init(&play_list_fifo, play_list_fifo_buf, PLAY_LIST_FIFO_BUF_LENGTH);

#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
    /* 上板只负责灵足电机掉线报警，不播放开机音或背景音乐。 */
    music_step = STEP_NORMAL;
    is_play = PLAY_NONE;
    buzzer_off();
#else
    music_step = STEP_INIT;
    see_you_again_played = false;
#endif

    // clang-format off
    MUSICS[start]             = MusicStartInit();
    MUSICS[motor_offline]     = MusicMotorOfflineInit();
    MUSICS[rc_offline]        = MusicRcOfflineInit();
    // MUSICS[you]               = MusicYouInit();
    // MUSICS[unity]             = MusicUnityInit();
    // MUSICS[canon]             = MusicCanonInit();
    // MUSICS[castle_in_the_sky] = MusicCastleInTheSkyInit();
    MUSICS[see_you_again]     = MusicSeeYouAgainInit();
    // MUSICS[hao_yun_lai]       = MusicHaoYunLaiInit();
    MUSICS[gong_xi_fa_cai]    = MusicGongXiFaCaiInit();
    // MUSICS[deja_vu]           = MusicDejaVuInit();
    // clang-format on
}

static void MusicPlay(void)
{
    if (music_step == STEP_INIT) {  // 开机
        if (PlayMusic(&MUSICS[start], 0.5f)) {
            music_step = STEP_NORMAL;
            is_play = PLAY_NONE;
        }
    } else {  // 正常状态
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
        const uint32_t tick = HAL_GetTick();
        const bool lingzu_offline_raw =
            ENABLE_ALARM_LINGZU_OFFLINE && ScanOfflineMotorType(LINGZU_MOTOR);

        if (lingzu_offline_raw) {
            if (!lingzu_offline_pending) {
                lingzu_offline_pending = true;
                lingzu_offline_since = tick;
            }
        } else {
            lingzu_offline_pending = false;
        }
        const bool lingzu_offline =
            lingzu_offline_pending &&
            tick - lingzu_offline_since >= LINGZU_OFFLINE_DEBOUNCE_MS;

        /* 稳定掉线沿立即报警；持续掉线时每 5 秒重复一次。 */
        if (lingzu_offline &&
            (!lingzu_was_offline ||
             tick - last_abnormal_warning_time >= ABNORMAL_WARNING_INTERVAL)) {
            fifo_s_put(&play_list_fifo, PLAY_MOTOR_OFFLINE);
            last_abnormal_warning_time = tick;
        }
        lingzu_was_offline = lingzu_offline;

        if (ENABLE_ALARM_RC_OFFLINE && GetRcOffline() &&
            tick - last_abnormal_warning_time >= ABNORMAL_WARNING_INTERVAL) {
            fifo_s_put(&play_list_fifo, PLAY_RC_OFFLINE);
            last_abnormal_warning_time = tick;
        }
#else
        const bool chassis_motor_offline =
            ENABLE_ALARM_MOTOR_OFFLINE && AnyChassisMotorOffline();
        const bool chassis_motor_just_offline =
            chassis_motor_offline && !chassis_motor_offline_last;
        chassis_motor_offline_last = chassis_motor_offline;

        if (HAL_GetTick() - last_abnormal_warning_time > ABNORMAL_WARNING_INTERVAL) {
            last_abnormal_warning_time = HAL_GetTick();

            if (ENABLE_ALARM_RC_OFFLINE && GetRcOffline()) {  // 检测遥控器是否离线
                fifo_s_put(&play_list_fifo, PLAY_RC_OFFLINE);
            }
            if (chassis_motor_offline) {  // 任一底盘轮电机离线
                fifo_s_put(&play_list_fifo, PLAY_MOTOR_OFFLINE);
            }
        } else if (chassis_motor_just_offline) {
            /* 不等待5秒周期，任一底盘轮刚离线时立即报警。 */
            fifo_s_put(&play_list_fifo, PLAY_MOTOR_OFFLINE);
        }
#endif

        // 播放列表内容
        if (play_list_fifo.used_num > 0 && is_play == PLAY_NONE) {
            is_play = (Playing_e)fifo_s_get(&play_list_fifo);
            play_id = 0;
        }

        // 根据is_play播放对应音乐
        switch (is_play) {
            case POWER_UP: {
                if (PlayMusic(&MUSICS[start], 0.5f)) is_play = PLAY_NONE;
            } break;

            case PLAY_MOTOR_OFFLINE: {
                if (PlayMusic(&MUSICS[motor_offline], 0.5f)) is_play = PLAY_NONE;
            } break;

            case PLAY_RC_OFFLINE: {
                if (PlayMusic(&MUSICS[rc_offline], 0.5f)) is_play = PLAY_NONE;
            } break;

            default: {
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
                buzzer_off();
#else
                if (!see_you_again_played &&
                    ((!ENABLE_CHECK_REFEREE_OFFLINE) || (!GetRefereeOffline()))) {
                    if (PlayMusic(&MUSICS[see_you_again], 0.1f)) {
                        see_you_again_played = true;
                        buzzer_off();
                    }
                } else {
                    buzzer_off();
                }
#endif
            } break;
        }
    }
}

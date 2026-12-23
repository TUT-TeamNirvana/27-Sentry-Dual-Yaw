// 开发新功能时可以使用本任务进行功能测试

#include "develop_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "move_test.h"
#include "remote_control.h"
#include "supcap_test.h"

const Sbus_t* SBUS;
const RC_ctrl_t* RC_CTRL;

static bool develop_test_enable_requested(const RC_ctrl_t *rc, bool rc_valid)
{
#if DEVELOP_TEST_USE_REMOTE_ENABLE
    return rc_valid && !GetRcOffline() && switch_is_up(rc->rc.s[RC_SW_RIGHT]);
#else
    (void)rc;
    (void)rc_valid;
    return DEVELOP_TEST_FORCE_ENABLE != 0U;
#endif
}

void develop_task(void const * pvParameters)
{
    (void)pvParameters;

#if DEVELOP_TEST_MODE == DEVELOP_TEST_SUPCAP
    sup_cap_test_init();
    sup_cap_test_set_power(SUP_CAP_TEST_POWER_LIMIT_W, SUP_CAP_TEST_ENERGY_BUFFER);
    sup_cap_test_set_enable(false);
    sup_cap_test_run();
#elif DEVELOP_TEST_MODE == DEVELOP_TEST_MOTOR
    /* The chassis task is the sole 2 ms CAN publisher for motor tests. */
    MoveTestSetEnabled(false);
#elif DEVELOP_TEST_MODE != DEVELOP_TEST_NONE
#error "Unsupported DEVELOP_TEST_MODE"
#endif

    /* 保留原任务500 tick上电等待，同时维持关闭/零输出帧的发送周期。 */
    for (uint16_t wait_tick = 0U; wait_tick < 500U; wait_tick++)
    {
#if DEVELOP_TEST_MODE == DEVELOP_TEST_SUPCAP
        sup_cap_test_run();
#elif DEVELOP_TEST_MODE == DEVELOP_TEST_MOTOR
        MoveTestSetEnabled(false);
#endif
        vTaskDelay(1);
    }

    SBUS = get_sbus_point();
    RC_CTRL = get_remote_control_point();

    while (1)
    {
        RC_ctrl_t rc_snapshot;
        bool rc_valid = RC_ReadSnapshot(&rc_snapshot);
        bool enable = develop_test_enable_requested(&rc_snapshot, rc_valid);

#if DEVELOP_TEST_MODE == DEVELOP_TEST_SUPCAP
        sup_cap_test_set_enable(enable);
        sup_cap_test_run();
#elif DEVELOP_TEST_MODE == DEVELOP_TEST_MOTOR
        MoveTestSetEnabled(enable);
#else
        (void)enable;
#endif

        vTaskDelay(1);
    }
}

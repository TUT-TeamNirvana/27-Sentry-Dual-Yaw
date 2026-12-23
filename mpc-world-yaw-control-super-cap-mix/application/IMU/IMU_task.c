/**
  ****************************(C) COPYRIGHT 2025 PolarBear****************************
  * @file       INS_task.c/h
  * @brief      use bmi088 to calculate the euler angle. no use ist8310, so only
  *             enable data ready pin to save cpu time.enalbe bmi088 data ready
  *             enable spi DMA to save the time spi transmit
  *             主要利用陀螺仪bmi088，磁力计ist8310，完成姿态解算，得出欧拉角，
  *             提供通过bmi088的data ready 中断完成外部触发，减少数据等待延迟
  *             通过DMA的SPI传输节约CPU时间.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V2.0.0     Nov-11-2019     RM              1. support bmi088, but don't support mpu6500
  *  V3.0.0     Apr-05-2025     Penguin         1. 采用王工开源的陀螺仪EKF解算
  *                                             2. 删除了大量旧代码
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2025 PolarBear****************************
*/

#include "IMU_task.h"

#include "IMU.h"
#include "IMU_solve.h"
#include "ahrs.h"
#include "bmi088driver.h"
#include "bsp_imu_pwm.h"
#include "bsp_spi.h"
#include "cmsis_os.h"
#include "data_exchange.h"
#include "detect_task.h"
#include "ist8310driver.h"
#include "main.h"
#include "math.h"
#include <string.h>
#include "pid.h"
#include "robot_param.h"
#include "usb_debug.h"

// clang-format off
#define IMU_temp_PWM(pwm)  imu_pwm_set(pwm)                    //pwm给定

#define BMI088_BOARD_INSTALL_SPIN_MATRIX    \
    {0.0f, 1.0f, 0.0f},                     \
    {-1.0f, 0.0f, 0.0f},                     \
    {0.0f, 0.0f, 1.0f}                      \


#define IST8310_BOARD_INSTALL_SPIN_MATRIX   \
    {1.0f, 0.0f, 0.0f},                     \
    {0.0f, 1.0f, 0.0f},                     \
    {0.0f, 0.0f, 1.0f} \


#define IMU_CALI_MAX_COUNT 100
#define IMU_GYRO_CALIBRATION_SAMPLES 2000U
#define IMU_GYRO_CALIBRATION_MAX_STD 0.05f
#define IMU_GYRO_CALIBRATION_ACCEL_NORM_MIN 8.0f
#define IMU_GYRO_CALIBRATION_ACCEL_NORM_MAX 11.5f
#define IMU_GYRO_WARMUP_TIMEOUT_MS 30000U

#define RAW_GYRO_X_ADDRESS_OFFSET 1
#define RAW_GYRO_Y_ADDRESS_OFFSET 0
#define RAW_GYRO_Z_ADDRESS_OFFSET 2

#define RAW_GYRO_X_DIRECTION (1)
#define RAW_GYRO_Y_DIRECTION (-1)
#define RAW_GYRO_Z_DIRECTION (1)

#define RAW_ACCEL_X_ADDRESS_OFFSET 1
#define RAW_ACCEL_Y_ADDRESS_OFFSET 0
#define RAW_ACCEL_Z_ADDRESS_OFFSET 2

#define RAW_ACCEL_X_DIRECTION (1)
#define RAW_ACCEL_Y_DIRECTION (-1)
#define RAW_ACCEL_Z_DIRECTION (1)

static void imu_temp_control(fp32 temp);

static void imu_cmd_spi_dma(void);

static void imu_rotate(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310);

static void board_rotate(fp32 gyro[3], fp32 accel[3]);

static void UpdateImuData(void);

extern SPI_HandleTypeDef hspi1;


static TaskHandle_t INS_task_local_handler;

uint8_t gyro_dma_rx_buf[SPI_DMA_GYRO_LENGHT];
uint8_t gyro_dma_tx_buf[SPI_DMA_GYRO_LENGHT] = {0x82,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

uint8_t accel_dma_rx_buf[SPI_DMA_ACCEL_LENGHT];
uint8_t accel_dma_tx_buf[SPI_DMA_ACCEL_LENGHT] = {0x92,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};


uint8_t accel_temp_dma_rx_buf[SPI_DMA_ACCEL_TEMP_LENGHT];
uint8_t accel_temp_dma_tx_buf[SPI_DMA_ACCEL_TEMP_LENGHT] = {0xA2,0xFF,0xFF,0xFF};



volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t accel_temp_update_flag = 0;
volatile uint8_t mag_update_flag = 0;
volatile uint8_t imu_start_dma_flag = 0;


bmi088_real_data_t bmi088_real_data;
fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 gyro_offset[3];
fp32 gyro_cali_offset[3];

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_offset[3];
fp32 accel_cali_offset[3];

ist8310_real_data_t ist8310_real_data;
fp32 mag_scale_factor[3][3] = {IST8310_BOARD_INSTALL_SPIN_MATRIX};
fp32 mag_offset[3];
fp32 mag_cali_offset[3];

static uint8_t first_temperate;
static const fp32 imu_temp_PID[3] = {TEMPERATURE_PID_KP, TEMPERATURE_PID_KI, TEMPERATURE_PID_KD};
static pid_type_def imu_temp_pid;

static const float timing_time = 0.001f;   //tast run time , unit s.任务运行的时间 单位 s





static fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};      //euler angle, unit rad.欧拉角 单位 rad
fp32 INS_angle_last[3] = {0.0f, 0.0f, 0.0f};
// clang-format on

static Imu_t IMU_DATA = {0.0f};
static volatile uint32_t gyro_sample_ms, gyro_sample_cycles;

static volatile uint8_t gyro_calibration_state = IMU_GYRO_CALIBRATION_IDLE;
static volatile uint32_t gyro_calibration_attempt = 0U;
static uint32_t gyro_calibration_sample_count = 0U;
static fp32 gyro_calibration_std[3] = {0.0f, 0.0f, 0.0f};

static fp32 board_rotate_matrix[3][3] = {__BOARD_INSTALL_SPIN_MATRIX};

static bool_t imu_calibrate_gyro(void);

/**
  * @brief          imu任务, 初始化 bmi088, ist8310, 计算欧拉角
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void IMU_task(void const * pvParameters)
{
    IMU_HeadingReset();
    /* Share the free-running Cortex-M4 counter without resetting other users. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const float cycle_seconds = 1.0f/(float)HAL_RCC_GetHCLKFreq();
    // 发布IMU数据
    Publish(&IMU_DATA, IMU_NAME);

    // clang-format off
    //wait a time
    osDelay(INS_TASK_INIT_TIME);
    while(BMI088_init())
    {
        osDelay(100);
    }
    while(ist8310_init())
    {
        osDelay(100);
    }

    PID_init(&imu_temp_pid, PID_POSITION, imu_temp_PID, TEMPERATURE_PID_MAX_OUT, TEMPERATURE_PID_MAX_IOUT);

    /*
     * BMI088 gyro bias changes with temperature. Warm the sensor, then accept
     * a 2 s calibration only while the board is stationary and gravity is sane.
     */
    do {
        gyro_calibration_attempt++;
        if (!imu_calibrate_gyro()) {
            osDelay(500U);
        }
    } while (gyro_calibration_state != IMU_GYRO_CALIBRATION_READY);

    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
    // rotate
    imu_rotate(INS_gyro, INS_accel, INS_mag, &bmi088_real_data, &ist8310_real_data);
    board_rotate(INS_gyro, INS_accel);
    for (uint8_t axis = 0U; axis < 3U; axis++) {
        INS_gyro[axis] -= gyro_cali_offset[axis];
    }

    AHRS_init(INS_quat, INS_accel, INS_mag);

    //获取当前任务的任务句柄，
    INS_task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));

    //set spi frequency
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }


    SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);

    imu_start_dma_flag = 1;

    gEstimateKF_Init(1, 2000);
    IMU_QuaternionEKF_Init(10, 0.001, 1000000, 0.9996);

    uint32_t previous_sample_cycles = 0;
    bool have_sample = false;
    while (1)
    {
        //wait spi DMA tansmit done
        //等待SPI DMA传输
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) == 0) continue;
        /* A count greater than one still represents available work. Only a fresh,
         * completed gyro transfer may refresh heading or advance the EKF. */
        uint8_t frame[SPI_DMA_GYRO_LENGHT];
        uint32_t sample_ms = 0, sample_cycles = 0, mask = __get_PRIMASK();
        __disable_irq();
        bool fresh = (gyro_update_flag & (1U << IMU_NOTIFY_SHFITS)) &&
                     !(gyro_update_flag & (1U << IMU_SPI_SHFITS));
        if (fresh) {
            memcpy(frame, gyro_dma_rx_buf, sizeof(frame));
            sample_ms = gyro_sample_ms;
            sample_cycles = gyro_sample_cycles;
            gyro_update_flag &= ~(1U << IMU_NOTIFY_SHFITS);
        }
        __set_PRIMASK(mask);
        if (!fresh) continue;
        BMI088_gyro_read_over(frame + BMI088_GYRO_RX_BUF_DATA_OFFSET, bmi088_real_data.gyro);
        float sample_dt = have_sample ?
            (uint32_t)(sample_cycles-previous_sample_cycles)*cycle_seconds : timing_time;
        bool timing_valid = isfinite(sample_dt) && sample_dt >= 0.0001f && sample_dt <= 0.005f;
        if (!timing_valid) sample_dt = timing_time;
        previous_sample_cycles = sample_cycles;
        have_sample = true;

        if(accel_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            BMI088_accel_read_over(accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, bmi088_real_data.accel, &bmi088_real_data.time);

        }

        if(accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            BMI088_temperature_read_over(accel_temp_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, &bmi088_real_data.temp);
            imu_temp_control(bmi088_real_data.temp);
        }
        
        // rotate
        imu_rotate(INS_gyro, INS_accel, INS_mag, &bmi088_real_data, &ist8310_real_data);
        board_rotate(INS_gyro, INS_accel);
        for (uint8_t axis = 0U; axis < 3U; axis++) {
            INS_gyro[axis] -= gyro_cali_offset[axis];
        }

        // 更新加速度
        gEstimateKF_Update(INS_gyro[0],  INS_gyro[1],  INS_gyro[2],
                           INS_accel[0], INS_accel[1], INS_accel[2],
                           sample_dt);
        // 更新欧拉角
        IMU_QuaternionEKF_Update(INS_gyro[0], INS_gyro[1], INS_gyro[2],
                                 gVec[0], gVec[1], gVec[2],
                                 sample_dt);
        // clang-format on

        UpdateImuData();
        bool solution_valid = timing_valid && INS.ConvergeFlag && isfinite(INS.angle[0]) && isfinite(INS.angle[1]);
        IMU_HeadingPublish(INS.angle[AX_Z], INS_gyro[AX_Z]-INS.GyroBias[AX_Z], solution_valid, sample_ms);
        const float body_rate[3] = {
            INS_gyro[0]-INS.GyroBias[0], INS_gyro[1]-INS.GyroBias[1],
            INS_gyro[2]-INS.GyroBias[2]};
        IMU_AttitudePublish(INS.q, body_rate, solution_valid, sample_ms);
    }
}

static void UpdateImuData(void)
{
    IMU_DATA.angle[AX_X] = INS.angle[AX_X];
    IMU_DATA.angle[AX_Y] = INS.angle[AX_Y];
    IMU_DATA.angle[AX_Z] = INS.angle[AX_Z];

    IMU_DATA.gyro[AX_X] = INS_gyro[AX_X];
    IMU_DATA.gyro[AX_Y] = INS_gyro[AX_Y];
    IMU_DATA.gyro[AX_Z] = INS_gyro[AX_Z];

    IMU_DATA.accel[AX_X] = gVec[AX_X];
    IMU_DATA.accel[AX_Y] = gVec[AX_Y];
    IMU_DATA.accel[AX_Z] = gVec[AX_Z];
}

static bool_t imu_calibrate_gyro(void)
{
    fp32 gyro_sum[3] = {0.0f, 0.0f, 0.0f};
    fp32 gyro_square_sum[3] = {0.0f, 0.0f, 0.0f};
    fp32 accel_sum[3] = {0.0f, 0.0f, 0.0f};
    fp32 sample_gyro[3];
    fp32 sample_accel[3];
    fp32 sample_temp = 0.0f;
    fp32 rotated_gyro[3];
    fp32 rotated_accel[3];
    fp32 rotated_mag[3];
    bmi088_real_data_t calibration_sample = {0};

    gyro_calibration_state = IMU_GYRO_CALIBRATION_CALIBRATING;

#if __HEAT_IMU
    uint32_t warmup_start = HAL_GetTick();
    uint32_t stable_temperature_samples = 0U;
    while (!first_temperate &&
           (uint32_t)(HAL_GetTick() - warmup_start) < IMU_GYRO_WARMUP_TIMEOUT_MS) {
        BMI088_read(sample_gyro, sample_accel, &sample_temp);
        imu_temp_control(sample_temp);
        osDelay(1U);
    }
    while (first_temperate && stable_temperature_samples < 500U) {
        BMI088_read(sample_gyro, sample_accel, &sample_temp);
        imu_temp_control(sample_temp);
        stable_temperature_samples++;
        osDelay(1U);
    }
#endif

    for (uint32_t sample_index = 0U;
         sample_index < IMU_GYRO_CALIBRATION_SAMPLES;
         sample_index++) {
        BMI088_read(sample_gyro, sample_accel, &sample_temp);
        imu_temp_control(sample_temp);

        for (uint8_t axis = 0U; axis < 3U; axis++) {
            calibration_sample.gyro[axis] = sample_gyro[axis];
            calibration_sample.accel[axis] = sample_accel[axis];
        }
        calibration_sample.temp = sample_temp;
        imu_rotate(rotated_gyro, rotated_accel, rotated_mag,
                   &calibration_sample, &ist8310_real_data);
        board_rotate(rotated_gyro, rotated_accel);

        for (uint8_t axis = 0U; axis < 3U; axis++) {
            gyro_sum[axis] += rotated_gyro[axis];
            gyro_square_sum[axis] += rotated_gyro[axis] * rotated_gyro[axis];
            accel_sum[axis] += rotated_accel[axis];
        }
        osDelay(1U);
    }

    gyro_calibration_sample_count = IMU_GYRO_CALIBRATION_SAMPLES;
    for (uint8_t axis = 0U; axis < 3U; axis++) {
        const fp32 mean = gyro_sum[axis] / (fp32)IMU_GYRO_CALIBRATION_SAMPLES;
        fp32 variance = gyro_square_sum[axis] /
                            (fp32)IMU_GYRO_CALIBRATION_SAMPLES -
                        mean * mean;
        if (variance < 0.0f) {
            variance = 0.0f;
        }
        gyro_cali_offset[axis] = mean;
        gyro_calibration_std[axis] = sqrtf(variance);
    }

    const fp32 accel_x = accel_sum[AX_X] / (fp32)IMU_GYRO_CALIBRATION_SAMPLES;
    const fp32 accel_y = accel_sum[AX_Y] / (fp32)IMU_GYRO_CALIBRATION_SAMPLES;
    const fp32 accel_z = accel_sum[AX_Z] / (fp32)IMU_GYRO_CALIBRATION_SAMPLES;
    const fp32 accel_norm = sqrtf(accel_x * accel_x +
                                  accel_y * accel_y +
                                  accel_z * accel_z);
    const bool_t gyro_still =
        gyro_calibration_std[AX_X] < IMU_GYRO_CALIBRATION_MAX_STD &&
        gyro_calibration_std[AX_Y] < IMU_GYRO_CALIBRATION_MAX_STD &&
        gyro_calibration_std[AX_Z] < IMU_GYRO_CALIBRATION_MAX_STD;
    const bool_t accel_present =
        accel_norm > IMU_GYRO_CALIBRATION_ACCEL_NORM_MIN &&
        accel_norm < IMU_GYRO_CALIBRATION_ACCEL_NORM_MAX;

    if (!gyro_still || !accel_present) {
        gyro_calibration_state = IMU_GYRO_CALIBRATION_REJECTED;
        return 0U;
    }

    gyro_calibration_state = IMU_GYRO_CALIBRATION_READY;
    return 1U;
}

// clang-format off

/**
 * @brief          旋转陀螺仪,加速度计和磁力计,因为设备有不同安装方式
 * @param[out]     gyro: 旋转
 * @param[out]     accel: 旋转
 * @param[out]     mag: 旋转
 * @param[in]      bmi088: 陀螺仪和加速度计数据
 * @param[in]      ist8310: 磁力计数据
 * @retval         none
 */
static void imu_rotate(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = bmi088->gyro[0] * gyro_scale_factor[i][0] + bmi088->gyro[1] * gyro_scale_factor[i][1] + bmi088->gyro[2] * gyro_scale_factor[i][2];
        accel[i] = bmi088->accel[0] * accel_scale_factor[i][0] + bmi088->accel[1] * accel_scale_factor[i][1] + bmi088->accel[2] * accel_scale_factor[i][2];
        mag[i] = ist8310->mag[0] * mag_scale_factor[i][0] + ist8310->mag[1] * mag_scale_factor[i][1] + ist8310->mag[2] * mag_scale_factor[i][2];
    }
}

/**
 * @brief          旋转陀螺仪,加速度计,因为C板有不同安装方式
 * @param[in]      imu: 被旋转的imu值
 * @param[in]      ins: 陀螺仪数据
 * @param[out]     rotate_matrix: 旋转矩阵
 * @retval         none
 */
static void board_rotate(fp32 gyro[3], fp32 accel[3]){
    float tmp_gyro[3];
    float tmp_accel[3];
    for (uint8_t i = 0; i < 3; i++) 
    {
        tmp_gyro[i]  = gyro[0] * board_rotate_matrix[i][0]  + gyro[1] * board_rotate_matrix[i][1]  + gyro[2] * board_rotate_matrix[i][2];
        tmp_accel[i] = accel[0] * board_rotate_matrix[i][0] + accel[1] * board_rotate_matrix[i][1] + accel[2] * board_rotate_matrix[i][2];
    }
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i]  = tmp_gyro[i];
        accel[i] = tmp_accel[i];
    }
}


/**
  * @brief          控制bmi088的温度
  * @param[in]      temp:bmi088的温度
  * @retval         none
  */
static void imu_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;
    
    if (!__HEAT_IMU)
    {
        return;
    }
    else if (first_temperate)
    {
        PID_calc(&imu_temp_pid, temp, __IMU_CONTROL_TEMPERATURE);
        if (imu_temp_pid.out < 0.0f)
        {
            imu_temp_pid.out = 0.0f;
        }
        tempPWM = (uint16_t)imu_temp_pid.out;
        IMU_temp_PWM(tempPWM);
    }
    else
    {
        //在没有达到设置的温度，一直最大功率加热
        //in beginning, max power
        if (temp > __IMU_CONTROL_TEMPERATURE)
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                //达到设置温度，将积分项设置为一半最大功率，加速收敛
                //
                first_temperate = 1;
                imu_temp_pid.Iout = MPU6500_TEMP_PWM_MAX / 2.0f;
            }
        }

        IMU_temp_PWM(MPU6500_TEMP_PWM_MAX - 1);
    }
}

/**
  * @brief          获取四元数
  * @param[in]      none
  * @retval         INS_quat的指针
  */
const fp32 *get_INS_quat_point(void)
{
    /*
     * The active attitude estimator is IMU_QuaternionEKF_Update(), whose
     * result is stored in INS.q.  INS_quat is only initialized by the legacy
     * AHRS initializer and is not updated in the running loop.
     */
    return INS.q;
}

/**
  * @brief          获取欧拉角, 0:yaw, 1:pitch, 2:roll 单位 rad
  * @param[in]      none
  * @retval         INS_angle的指针
  */
const fp32 *get_INS_angle_point(void)
{
    return INS_angle;
}

/**
  * @brief          获取角速度,0:x轴, 1:y轴, 2:roll轴 单位 rad/s
  * @param[in]      none
  * @retval         INS_gyro的指针
  */
extern const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}

/**
  * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 m/s2
  * @param[in]      none
  * @retval         INS_accel的指针
  */
extern const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}

/**
  * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 ut
  * @param[in]      none
  * @retval         INS_mag的指针
  */
extern const fp32 *get_mag_data_point(void)
{
    return INS_mag;
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == INT1_ACCEL_Pin)
    {
        detect_hook(BOARD_ACCEL_TOE);
        accel_update_flag |= 1 << IMU_DR_SHFITS;
        accel_temp_update_flag |= 1 << IMU_DR_SHFITS;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == INT1_GYRO_Pin)
    {
        detect_hook(BOARD_GYRO_TOE);
        gyro_update_flag |= 1 << IMU_DR_SHFITS;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == DRDY_IST8310_Pin)
    {
        detect_hook(BOARD_MAG_TOE);
        mag_update_flag |= 1 << IMU_DR_SHFITS;
    }
    else if(GPIO_Pin == GPIO_PIN_0)
    {

        //wake up the task
        //唤醒任务
        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        {
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(INS_task_local_handler, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }

    }


}

/**
  * @brief          open the SPI DMA accord to the value of imu_update_flag
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          根据imu_update_flag的值开启SPI DMA
  * @param[in]      temp:bmi088的温度
  * @retval         none
  */
static void imu_cmd_spi_dma(void)
{
    UBaseType_t uxSavedInterruptStatus;
    uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();

    //开启陀螺仪的DMA传输
    if( (gyro_update_flag & (1 << IMU_DR_SHFITS) ) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(accel_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        gyro_update_flag &= ~(1 << IMU_DR_SHFITS);
        gyro_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    //开启加速度计的DMA传输
    if((accel_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    



    if((accel_temp_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_temp_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_temp_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_temp_dma_tx_buf, (uint32_t)accel_temp_dma_rx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
}


void DMA2_Stream2_IRQHandler(void)
{

    if(__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        //gyro read over
        //陀螺仪读取完毕
        if(gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
            gyro_sample_ms = HAL_GetTick();
            gyro_sample_cycles = DWT->CYCCNT;

            HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
            
        }

        //accel read over
        //加速度计读取完毕
        if(accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }
        //temperature read over
        //温度读取完毕
        if(accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }
        
        imu_cmd_spi_dma();

        if(gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            gyro_update_flag |= (1 << IMU_NOTIFY_SHFITS);
            __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
        }
    }
}
// clang-format on

/******************************************************************/
/* API                                                            */
/*----------------------------------------------------------------*/
/* function:      GetImuAngle                                     */
/*                GetImuVelocity                                  */
/*                GetImuAccel                                     */
/*                GetYawBias                                      */
/******************************************************************/

/**
  * @brief          获取欧拉角
  * @param[in]      axis:轴id，可配合定义好的轴id宏使用
  * @retval         (rad) axis轴的角度值
  */
float GetImuAngle(uint8_t axis) { return IMU_DATA.angle[axis]; }
/**
  * @brief          获取角速度
  * @param[in]      axis:轴id，可配合定义好的轴id宏使用
  * @retval         (rad/s) axis轴的角速度
  */
float GetImuVelocity(uint8_t axis) { return IMU_DATA.gyro[axis]; }
/**
  * @brief          获取角速度
  * @param[in]      axis:轴id，可配合定义好的轴id宏使用
  * @retval         (m/s^2) axis轴上的加速度
  */
float GetImuAccel(uint8_t axis) { return IMU_DATA.accel[axis]; }
/**
  * @brief          获取yaw零飘修正值
  * @retval         (rad/s) yaw零飘修正值
  */
float GetYawBias(void) { return IMU_DATA.gyro[AX_Z]; }

float get_raw_accel(uint8_t axis)
{
    switch (axis) {
        case AX_X: {
            return RAW_ACCEL_X_DIRECTION * bmi088_real_data.accel[RAW_ACCEL_X_ADDRESS_OFFSET];
        }
        case AX_Y: {
            return RAW_ACCEL_Y_DIRECTION * bmi088_real_data.accel[RAW_ACCEL_Y_ADDRESS_OFFSET];
        }
        case AX_Z: {
            return RAW_ACCEL_Z_DIRECTION * bmi088_real_data.accel[RAW_ACCEL_Z_ADDRESS_OFFSET];
        }
        default: {
            return 0.0f;
        }
    }
}
float get_raw_gyro(uint8_t axis)
{
    switch (axis) {
        case AX_X: {
            return RAW_GYRO_X_DIRECTION * bmi088_real_data.gyro[RAW_GYRO_X_ADDRESS_OFFSET];
        }
        case AX_Y: {
            return RAW_GYRO_Y_DIRECTION * bmi088_real_data.gyro[RAW_GYRO_Y_ADDRESS_OFFSET];
        }
        case AX_Z: {
            return RAW_GYRO_Z_DIRECTION * bmi088_real_data.gyro[RAW_GYRO_Z_ADDRESS_OFFSET];
        }
        default: {
            return 0.0f;
        }
    }
}

const fp32 *get_gyro_cali_offset_point(void)
{
    return gyro_cali_offset;
}

const fp32 *get_gyro_calibration_std_point(void)
{
    return gyro_calibration_std;
}

fp32 get_imu_temperature(void)
{
    return bmi088_real_data.temp;
}

uint8_t get_gyro_calibration_state(void)
{
    return gyro_calibration_state;
}

uint32_t get_gyro_calibration_attempt(void)
{
    return gyro_calibration_attempt;
}

uint32_t get_gyro_calibration_sample_count(void)
{
    return gyro_calibration_sample_count;
}
/*------------------------------ End of File ------------------------------*/

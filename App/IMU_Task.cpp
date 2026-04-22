/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       IMU_task.c/h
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
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "task_public.h"
#include "cmsis_os.h"
#include "task.h"
#include "BMI088.h"
#include "MahonyAHRS.h"
#include "spi.h"

uint8_t gyro_dma_rx_buf[8];
uint8_t gyro_dma_tx_buf[8] = {0x82, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_dma_rx_buf[8];
uint8_t accel_dma_tx_buf[8] = {0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t temp_dma_rx_buf[4];
uint8_t temp_dma_tx_buf[4] = {0xA2, 0xFF, 0xFF, 0xFF};

BMI088 bmi088;

/**
  * @brief          imu task, init bmi088, calculate the euler angle
  * @param[in]      argument: NULL
  * @retval         none
  */
void StartInsTask(void *argument) {
    while (bmi088.init()) {
        osDelay(100);
    }

    MahonyAHRS AHRS{1000};

    while (true) {
        //wait spi tansmit done
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}

        bmi088.update_gyro(gyro_dma_rx_buf + 1);
        bmi088.update_accel(accel_dma_rx_buf + 2);
        bmi088.update_temperature(temp_dma_rx_buf + 2);

        AHRS.update(bmi088.gyro[0], bmi088.gyro[1], bmi088.gyro[2],
                    bmi088.accel[0], bmi088.accel[1], bmi088.accel[2]);
        bmi088.update_euler_angle(AHRS.q);
        xTaskNotifyGive((TaskHandle_t)MoveCtrlTaskHandle);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (bmi088.initialized) {
        if (GPIO_Pin == INT_ACCEL_Pin) {
            if (HAL_SPI_GetState(&hspi2) == HAL_SPI_STATE_READY) {
                HAL_GPIO_WritePin(SPI2_CS0_GPIO_Port, SPI2_CS0_Pin, GPIO_PIN_RESET);
                HAL_SPI_TransmitReceive_IT(&hspi2, accel_dma_tx_buf, accel_dma_rx_buf, sizeof(accel_dma_tx_buf));
            }
        } else if (GPIO_Pin == INT_GYRO_Pin) {
            if (HAL_SPI_GetState(&hspi2) == HAL_SPI_STATE_READY) {
                HAL_GPIO_WritePin(SPI2_CS1_GPIO_Port, SPI2_CS1_Pin, GPIO_PIN_RESET);
                HAL_SPI_TransmitReceive_IT(&hspi2, gyro_dma_tx_buf, gyro_dma_rx_buf, sizeof(gyro_dma_tx_buf));
            }
        }
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi == &hspi2) {
        if (hspi->pRxBuffPtr - hspi->RxXferSize == accel_dma_rx_buf) {
            HAL_GPIO_WritePin(SPI2_CS0_GPIO_Port, SPI2_CS0_Pin, GPIO_PIN_SET);
        } else if (hspi->pRxBuffPtr - hspi->RxXferSize == gyro_dma_rx_buf) {
            HAL_GPIO_WritePin(SPI2_CS1_GPIO_Port, SPI2_CS1_Pin, GPIO_PIN_SET);
            if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
                static BaseType_t xHigherPriorityTaskWoken;
                vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(InsTaskHandle), &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }
    }
}

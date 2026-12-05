#include "CarPower.h"
#include "CarConfig.h"
#include "CarButton.h"
#include "CarSensors.h"
#include "rtc.h"
#include "usb_device.h"
#include "usbd_def.h"
#include "usbd_core.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
extern void SystemClock_Config(void);
/** Zwraca true, gdy host zakończył konfigurację urządzenia USB. */
bool CarPower_UsbActive(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;
}
/** Wybudza dostępną pamięć. Przy ponowieniu sprawdza również identyfikator JEDEC. */
static bool WakeFlash(W25Q_HandleTypeDef *flash)
{
    return !flash || W25Q_Wake(flash) || W25Q_Init(flash, flash->hspi, flash->cs_port, flash->cs_pin);
}

/** Usypia pozostałe peryferia po zamknięciu okna radiowego. W trybie RAM flash jest NULL. */
CarSleepResult CarPower_Sleep(W25Q_HandleTypeDef *flash)
{
    if (CarButton_Busy() || CarButton_WakePending()) return CAR_SLEEP_CANCELLED;
    if (flash && !W25Q_PowerDown(flash) && !W25Q_PowerDown(flash)) return CAR_FLASH_POWER_ERROR;
    CarSensors_Suspend();
    if (USBD_DeInit(&hUsbDeviceFS) != USBD_OK) {
        MX_USB_DEVICE_Init();
        return WakeFlash(flash) ? CAR_SLEEP_CANCELLED : CAR_FLASH_POWER_ERROR;
    }
    HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
    __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
    __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
    HAL_NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
    bool armed = HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, CAR_SLEEP_SECONDS-1u,
                       RTC_WAKEUPCLOCK_CK_SPRE_16BITS) == HAL_OK;
    bool slept = false;
    if (armed) {
        HAL_SuspendTick();
        /* Mask interrupts across final button check and WFI: an edge between
         * these operations remains pending and makes WFI return immediately. */
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (!CarButton_WakePending() &&
            !__HAL_GPIO_EXTI_GET_IT(ResetUserButton_EXTI_Pin) &&
            HAL_GPIO_ReadPin(ResetUserButton_EXTI_GPIO_Port, ResetUserButton_EXTI_Pin) == GPIO_PIN_RESET) {
            __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
            __DSB();
            HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
            slept = true;
        }
        __set_PRIMASK(mask);
        HAL_ResumeTick();
        if (slept) {
            SystemClock_Config();
            HAL_Delay(CAR_WAKE_SETTLE_MS);
        }
    }
    HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
    __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
    __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
    HAL_NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
    HAL_NVIC_ClearPendingIRQ(OTG_FS_IRQn);
    MX_USB_DEVICE_Init();
    if (!WakeFlash(flash)) return CAR_FLASH_POWER_ERROR;
    return slept ? CAR_SLEEP_COMPLETED : CAR_SLEEP_CANCELLED;
}

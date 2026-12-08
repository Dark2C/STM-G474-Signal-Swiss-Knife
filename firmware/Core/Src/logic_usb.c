/* Classic STM32 USB Device CDC FS, non-composite. No blocking TX or copy. */
#include "logic_usb.h"
#include "stm32g4xx_hal.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
#define RX_SIZE 2048u
static uint8_t rx[RX_SIZE];
static volatile uint32_t head, tail, generation, overflow, rx_paused;
void logic_usb_init(void)
{
    __HAL_RCC_USB_CONFIG(RCC_USBCLKSOURCE_HSI48);
    __HAL_RCC_CRS_CLK_ENABLE();
    RCC_CRSInitTypeDef crs = {0};
    crs.Prescaler = RCC_CRS_SYNC_DIV1;
    crs.Source = RCC_CRS_SYNC_SOURCE_USB;
    crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000u,1000u);
    crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);
    MX_USB_Device_Init();
}
/* CDC init/deinit: old endpoint transfer is no longer usable. */
void logic_usb_session(void)
{
    head = tail = overflow = rx_paused = 0;
    __DMB(); ++generation;
}
uint32_t logic_usb_generation(void) { return generation; }
void logic_usb_rx(const uint8_t *buf, uint32_t len)
{
    while (len--) {
        uint32_t next = (head + 1u) & (RX_SIZE-1u);
        if (next == tail) { overflow = 1u; return; }
        rx[head] = *buf++;
        __DMB(); head = next;
    }
}
int logic_usb_rx_ready(void) {
    if (((tail-head-1u)&(RX_SIZE-1u))>=64u) return 1;
    rx_paused=1; return 0;
}
void logic_usb_rearm(void) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    if(rx_paused && hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED && ((tail-head-1u)&(RX_SIZE-1u))>=64u) {
        if(USBD_CDC_ReceivePacket(&hUsbDeviceFS)==USBD_OK) rx_paused=0;
    }
    __set_PRIMASK(mask);
}
int logic_usb_get(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    int c = -1;
    if (overflow) { tail = head; overflow = 0; c = -2; }
    else if (head != tail) { c = rx[tail]; tail = (tail+1u)&(RX_SIZE-1u); }
    __set_PRIMASK(mask); return c;
}
static int state_locked(void)
{
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || !cdc) return -1;
    return cdc->TxState ? 1 : 0;
}
int logic_usb_state(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    int s = state_locked(); __set_PRIMASK(mask); return s;
}
int logic_usb_try_tx(uint8_t *buf, uint16_t len, uint32_t expected_generation)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    int s = state_locked(), result = -1;
    if (generation != expected_generation) s = -1;
    if (s == 1) result = 0;
    else if (s == 0) {
        uint8_t r = CDC_Transmit_FS(buf,len);
        result = r == USBD_OK ? 1 : (r == USBD_BUSY ? 0 : -1);
    }
    __set_PRIMASK(mask); return result;
}

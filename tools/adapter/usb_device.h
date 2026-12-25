/* usb_device.h — stand-in for USB_DEVICE/App/usb_device.h on the computer */
#ifndef USB_DEVICE_SIM_H
#define USB_DEVICE_SIM_H

#include <stdint.h>

void MX_USB_DEVICE_Init(void);
typedef enum { USBD_OK = 0, USBD_BUSY = 1, USBD_FAIL = 2, USBD_TIMEOUT = 3 } USBD_StatusTypeDef;
/* Called by the USB library from its interrupt when a transfer is over */
void cdc_transmit_complete(void);
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);

#endif

/*
 * hal_live.h — the STM32F407 of the virtual adapter on a computer: the real clock, three CAN mailboxes,
 * the receive FIFO of a CAN bus, UART reception by interrupt, USB packets. See hal_live.c.
 */
#ifndef HAL_LIVE_H
#define HAL_LIVE_H

#include <stdint.h>

/* A USB packet as the library hands it to CDC_Receive_FS: in chunks of at most 64 bytes. */
void simUsbPacket(const uint8_t *data, uint16_t length);
/* Bytes on the RX line of a UART, one interrupt per byte. uart: 0 — USART1 (the Bluetooth module), 1 — USART2. */
void simUartBytes(int uart, const uint8_t *data, uint16_t length);
/* A frame of another node on the bus, received right now. bus: 0 — CAN1 (the car), 1 — CAN2 (the head unit side). */
void simCanFrame(int bus, uint32_t id, uint8_t dlc, const uint8_t *data);
/* Whether there is somebody on the bus who acknowledges. */
void simBus(int bus, int acked);
/* A computer or a telephone is attached to USB — or has gone. */
void simUsbHost(int attached);

#endif

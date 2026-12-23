/*
 * flash_bridge.h — модуль-проброс (мост) UART<->CAN для прошивки DIRECT_RX
 * Спецификация: CAN_FLASH_TUNNEL.md (команда 0x1B, CAN ID 0x102/0x220)
 * Отдельная конечная машина состояний; основной код не меняется по смыслу.
 */
#ifndef FLASH_BRIDGE_H_
#define FLASH_BRIDGE_H_

#include "driverlib.h"
#include "device.h"
#include <stdbool.h>
#include <stdint.h>

#define EXT_CMD_PASSTHROUGH     0x1B
#define CAN_ID_FLASH_TX         0x102   // кадры моста: инклинометр -> приемник
#define CAN_ID_FLASH_RX         0x220   // кадры ответов bootloader'а приемника
#define FB_CAN_TX_OBJ           29      // mailbox передачи 0x102
#define FB_CAN_RX_OBJ           30      // mailbox приема 0x220

#define FB_TARGET_RZX1          0x03    // = CAN-адрес Rzx1 (как в запросах 0x101)
#define FB_TARGET_RZX2          0x04    // = CAN-адрес Rzx2

// таймауты
#define FB_CAN_TX_TIMEOUT_US    2000    // на один CAN-кадр (как в can.c)
#define FB_RESP_TIMEOUT_MS      2000    // ожидание ответа bootloader'а на пакет
#define FB_IDLE_TIMEOUT_MS      30000   // самовыход из режима моста

extern volatile bool gFlashBridgeActive;

void FlashBridge_Init(void);            // настройка mailbox'ей, вызов из main
bool FlashBridge_OnUartPacket(void);    // вызов из ParseExtCmd при 0x1B
void FlashBridge_OnCanRx(void);         // вызов из INT_CAN_A_0_ISR (mailbox 30)
void FlashBridge_Tick(void);            // опрос таймаута, вызов из главного цикла

#endif /* FLASH_BRIDGE_H_ */

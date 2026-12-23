/*
 * flash_bridge.c — конечная машина моста прошивки DIRECT_RX
 * ПК -> UART(0x1B) -> инклинометр -> CAN(0x102) -> bootloader приемника
 * Ответ: CAN(0x220) -> UART(0x1B) -> ПК.
 * Спецификация: CAN_FLASH_TUNNEL.md
 */
#include "driverlib.h"
#include "device.h"
#include "board.h"
#include "_globals.h"
#include "uart.h"
#include "flash_bridge.h"
#include "CRC16ModBus.h"
#include <string.h>

volatile bool gFlashBridgeActive = false;

typedef enum
{
    FBS_IDLE = 0,
    FBS_WAIT_RESP        // пакет отправлен по CAN, ждем ответ bootloader'а
} EFBridgeState;

#define FB_MAX_PKT   1200   // максимум вложенного 0x18-пакета (до ~1КБ payload)
#define FB_MAX_RESP  1200   // максимум ответа bootloader'а
#define FB_RESP_ACK   0x01
#define FB_RESP_DATA  0x04

static EFBridgeState fbState = FBS_IDLE;
static uint16_t fbTarget = 0;
static uint32_t fbLastActivity = 0;      // GetNow(), мс
static uint32_t fbRespT0 = 0;

// сборка ответа bootloader'а
#define FB_RXQ 16 // глубина кольцевой очереди кадров 0x220 (быстрые серии кадров)
static uint16_t fbRxQ[FB_RXQ][8];        // принятые кадры 0x220 (ISR -> очередь)
static volatile uint16_t fbRxHead = 0;   // пишет ISR
static volatile uint16_t fbRxTail = 0;   // читает потребитель
static uint16_t fbRespBuf[FB_MAX_RESP];
static uint16_t fbRespLen = 0;
static uint16_t fbRespExpected = 0;

//-----------------------------------------------------------------------------
void FlashBridge_Init(void)
{
    CAN_setupMessageObject(CANA_BASE, FB_CAN_TX_OBJ, CAN_ID_FLASH_TX,
                           CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0,
                           CAN_MSG_OBJ_TX_INT_ENABLE, 8);
    CAN_setupMessageObject(CANA_BASE, FB_CAN_RX_OBJ, CAN_ID_FLASH_RX,
                           CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_RX, 0,
                           CAN_MSG_OBJ_RX_INT_ENABLE, 8);
}
//-----------------------------------------------------------------------------
static uint16_t FB_ExpectedRespLen(const uint16_t *inner, uint16_t innerLen)
{
    // inner: CMD=0x18, Len(1..2), Addr32(3..6), payload...
    uint32_t addr = (uint32_t)inner[3] | ((uint32_t)inner[4] << 8) |
                    ((uint32_t)inner[5] << 16) | ((uint32_t)inner[6] << 24);
    if(innerLen == 11 && (addr & 0x01000000UL))
    {
        // verify-read: запрос 11 байт, ответ = DataLen + 9
        uint16_t dataLen = inner[7] | (inner[8] << 8);
        return dataLen + 9;
    }
    return 5; // reset/write/run -> квитанция 5 байт
}
//-----------------------------------------------------------------------------
static bool FB_SendCan(uint16_t *data)
{
    uint32_t t0 = CPUTimer_getTimerCount(TIMER_US_BASE);
    CAN_sendMessage(CANA_BASE, FB_CAN_TX_OBJ, 8, data);
    while((HWREGH(CANA_BASE + CAN_O_ES) & CAN_ES_TXOK) != CAN_ES_TXOK)
    {
        if((t0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > FB_CAN_TX_TIMEOUT_US)
        {
            gCANError = CAN_ERROR_TX_FAILED;
            return false;
        }
    }
    return true;
}
//-----------------------------------------------------------------------------
static void FB_SendUartResp(const uint16_t *payload, uint16_t payloadLen)
{
    static uint16_t pkt[FB_MAX_RESP + 8]; //static: экономия стека (0x1000 слов)
    uint16_t idx = 3;
    pkt[0] = EXT_CMD_PASSTHROUGH;
    pkt[idx++] = fbTarget & 0x00FF;
    for(uint16_t i = 0; i < payloadLen; i++)
        pkt[idx++] = payload[i] & 0x00FF;
    uint16_t len = idx + 2;
    pkt[1] = len & 0x00FF;
    pkt[2] = (len >> 8) & 0x00FF;
    uint16_t crc = CRC16(pkt, idx);
    pkt[idx + 1] = crc & 0xFF;
    pkt[idx] = (crc >> 8) & 0xFF;
    for(uint16_t i = 0; i < idx + 2; i++)
        SCI_writeCharBlockingNonFIFO(SCIC_BASE, pkt[i]);
}
//-----------------------------------------------------------------------------
bool FlashBridge_OnUartPacket(void)
{
    // вложенный пакет 0x18: UartCmdExt.buf[4 .. len-3]
    uint16_t outerLen = UartCmdExt.len;
    if(outerLen < 15 || outerLen > (FB_MAX_PKT + 6)) //0x18-пакет минимум 9 байт
        return false;

    fbTarget = UartCmdExt.buf[3];
    if(fbTarget != FB_TARGET_RZX1 && fbTarget != FB_TARGET_RZX2)
        return false;

    static uint16_t inner[FB_MAX_PKT];
    uint16_t innerLen = outerLen - 6; // без cmd(1),len(2),target(1),crc(2)
    memcpy(inner, &UartCmdExt.buf[4], innerLen);
    if(CRC16(inner, innerLen) != 0 || inner[0] != 0x18)
    {
        // валидная обёртка 0x1B, но битый вложенный пакет: отвечаем пустым payload (ошибка)
        FB_SendUartResp(0, 0);
        return true;
    }

    gFlashBridgeActive = true;
    fbLastActivity = GetNow();

    // фрагментация на кадры 0x102: [target, seq|LAST<<7, до 6 байт]
    uint16_t nFrames = (innerLen + 5) / 6;
    for(uint16_t f = 0; f < nFrames; f++)
    {
        uint16_t data[8] = {0,0,0,0,0,0,0,0};
        data[0] = fbTarget;
        data[1] = f & 0x007F;
        uint16_t chunk = innerLen - f * 6;
        if(chunk > 6)
            chunk = 6;
        else
            data[1] |= 0x0080; // LAST
        for(uint16_t i = 0; i < chunk; i++)
            data[2 + i] = inner[f * 6 + i];
        if(!FB_SendCan(data))
        {
            FB_SendUartResp(0, 0); // пустой payload = ошибка канала
            return true;
        }
    }

    // ожидание ответа bootloader'а
    fbRespExpected = FB_ExpectedRespLen(inner, innerLen);
    fbRespLen = 0;
    fbRxHead = fbRxTail = 0;
    fbState = FBS_WAIT_RESP;
    fbRespT0 = GetNow();

    while(fbRespLen < fbRespExpected)
    {
        if(GetNow() - fbRespT0 > FB_RESP_TIMEOUT_MS)
        {
            fbState = FBS_IDLE;
            FB_SendUartResp(0, 0); // таймаут = пустой payload
            return true;
        }
        while(fbRxTail != fbRxHead)
        {
            uint16_t *fr = fbRxQ[fbRxTail];
            fbRxTail = (fbRxTail + 1) % FB_RXQ;
            if(fr[0] != fbTarget)
                continue; //кадр не от нашей цели
            uint16_t type = fr[1];
            if(type == FB_RESP_ACK || type == FB_RESP_DATA)
            {
                for(uint16_t i = 3; i < 8 && fbRespLen < FB_MAX_RESP; i++)
                    fbRespBuf[fbRespLen++] = fr[i];
            }
            else // NAK
            {
                fbState = FBS_IDLE;
                FB_SendUartResp(0, 0);
                return true;
            }
        }
    }
    fbState = FBS_IDLE;
    FB_SendUartResp(fbRespBuf, fbRespExpected);

    // пакет RUN (addr=0, len=9) завершает сессию моста
    uint32_t addr = (uint32_t)inner[3] | ((uint32_t)inner[4] << 8) |
                    ((uint32_t)inner[5] << 16) | ((uint32_t)inner[6] << 24);
    if(innerLen == 9 && addr == 0)
        gFlashBridgeActive = false;

    fbLastActivity = GetNow();
    return true;
}
//-----------------------------------------------------------------------------
void FlashBridge_OnCanRx(void)
{
    uint16_t next = (fbRxHead + 1) % FB_RXQ;
    if(next == fbRxTail)
    {
        uint16_t drop[8]; //очередь полна - вычитываем и роняем кадр
        CAN_readMessage(CANA_BASE, FB_CAN_RX_OBJ, drop);
        return;
    }
    if(CAN_readMessage(CANA_BASE, FB_CAN_RX_OBJ, fbRxQ[fbRxHead]) == true)
        fbRxHead = next;
}
//-----------------------------------------------------------------------------
void FlashBridge_Tick(void)
{
    if(gFlashBridgeActive && (GetNow() - fbLastActivity) > FB_IDLE_TIMEOUT_MS)
    {
        gFlashBridgeActive = false;
        fbState = FBS_IDLE;
        fbRxHead = fbRxTail = 0;
    }
}
//-----------------------------------------------------------------------------

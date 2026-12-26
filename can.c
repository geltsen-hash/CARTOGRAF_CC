/*
 * can.c
 *
 *  Created on: 22 февр. 2024 г.
 *      Author: user
 */


#include "driverlib.h"
#include "_globals.h"
#include "device.h"
#include "board.h"
#include "uart.h"
#include "flash_bridge.h"
#include <stdio.h>
#include "string.h"

#define CAN_ID_BROADCAST 1
#define CAN_ID_GETRXDATA 2
#define CAN_ID_WRITEDATATODEVICE 31
#define CAN_TX_TIMEOUT 2000 //us попытка передачи 2 байт
#define CAN_RX_TIMEOUT 60000 //us время на передачу 16 пакетов по 8 байт (5760)
//#define DEBUG_SKIP_RX_COLLECT // TEMP DEBUG: no receivers on bench

uint16_t gTxDataCAN[8];
uint16_t gRxDataCAN[8];
volatile uint16_t gCANError = CAN_ERROR_NOERROR;
volatile uint16_t gCANDiag = 0; // nibbles: [3:0]tx_to [7:4]rx_to маска по rxNum (бит0=rx1..бит3=rx4) [11:8]crc [15:12]bus_err
volatile uint16_t gCANRxPktCnt = 0;
uint16_t gCANBuffer[256]; //136

//-----------------------------------------------------------------------------
void CAN_Send(uint16_t *data)
{

}
//-----------------------------------------------------------------------------
/* src - исходные неупакованные данные
* dest - куда сохранять готовые упакованные данные
* n_words - размер dest в 16-битных словах
*/
void PackBuffer(uint16_t *src, uint16_t *dest, uint16_t n_words)
{
    for(int i=0;i<n_words;i++)
    {
       dest[i] = (src[i*2]&0x00FF)|(((src[i*2+1]&0x00FF)<<8)&0xFF00);
    }
}

void PackDirectRxBuffer(uint16_t *src, struct direct_RX *dest)
{
    PackBuffer(src, (uint16_t *)&dest->Tx_0, sizeof(dest->Tx_0));
    PackBuffer(src + sizeof(dest->Tx_0) * 2, (uint16_t *)dest->amp_Vzz,
               sizeof(struct direct_RX_CAN) - sizeof(dest->Tx_0));
}
//-----------------------------------------------------------------------------
void CAN_Send_Broadcast()
{
    uint16_t cmd = 0;
    uint16_t data[8];
    uint16_t angle_deg_x10;

    if(!wc.bFinishFlag && wc.currTx == 0)
    {
        memset(&gCycleTiming, 0, sizeof(gCycleTiming));
        gCycleTiming.seq = ++gCycleTimingSeq;
        gCycleTiming.start = CPUTimer_getTimerCount(TIMER_US_BASE);
        gCycleTiming.freq = wc.currFreq;
        gCycleTiming.mode = (wc.isDirectCycle ? 1UL : 0UL) | (IsRawMode() ? 2UL : 0UL);
    }
    if(wc.bFinishFlag)
    {
        gCycleTiming.finish = CPUTimer_getTimerCount(TIMER_US_BASE);
        gCycleTiming.series = wc.isDirectCycle ? N_sector_meas : 1U;
    }

    if(wc.currFreq>=1000)
    {
        cmd |= (1<<1);//freq
    }

    if(wc.isDirectCycle == true)
    {
        cmd |= (1<<2);//rxmode
    }

    cmd |= (wc.currTx & 0x0007)<<6; //tx number
    cmd |= (gQuantumCntr & 0x000F)<<9; //quantum (series) number

    if(wc.bFinishFlag)
        cmd |=(1<<13);//finish

    if(gEmulRotateMode != 0)
        cmd |= (1<<14);//1 - эмуляция вращения (угол синтетический), 0 - боевой режим

    //broadcast angle 0..3600 = 0.1deg units (MTF_deg 0..360)
    angle_deg_x10 = (uint16_t)(MTF_deg*10.0f + 0.5f);
    if(angle_deg_x10 > 3599) angle_deg_x10 = 0;

    data[0] = cmd&0x00FF;
    data[1] = (cmd>>8)&0x00FF;
    data[2] = angle_deg_x10&0x00FF;
    data[3] = (angle_deg_x10>>8)&0x00FF;
    /* DEBUG DLC8: bytes 4-5 = schedQuanta (sensor ISR quantum counter),
                    bytes 6-7 = gEmuLastDtUs (real dt between sensor ISRs, us) */
    data[4] = wc.schedQuanta&0x00FF;
    data[5] = (wc.schedQuanta>>8)&0x00FF;
    data[6] = gEmuLastDtUs&0x00FF;
    data[7] = (gEmuLastDtUs>>8)&0x00FF;

    //FLOATING: log angle for RAW and Wg (for all broadcasts - here only Tzz1)
    if(!wc.bFinishFlag && wc.currTx>=1 && wc.currTx<=5)
    {
        if(wc.burstCounter<16)
            gAngleLog[wc.currTx][wc.burstCounter] = angle_deg_x10;
        if(wc.currTx==1 && wc.burstCounter<sizeof(gWgLog)/sizeof(gWgLog[0]))
        {
            float wg_rpm = fabsf(Wg)*30.0f/PI;
            gWgLog[wc.burstCounter] = (uint8_t)(wg_rpm>255.0f ? 255 : (uint16_t)wg_rpm);
        }
    }

    uint32_t canT0 = CPUTimer_getTimerCount(TIMER_US_BASE);

    CAN_sendMessage(CANA_BASE, CAN_ID_BROADCAST, 8, data);
    while(((HWREGH(CANA_BASE + CAN_O_ES) & CAN_ES_TXOK)) !=  CAN_ES_TXOK)
    {
        if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_TX_TIMEOUT)
        {
            gCANError = CAN_ERROR_TX_FAILED;
            GPIO_writePin(led4, 1);
            if((gCANDiag&0x000F)<0x000F) gCANDiag++;
            break;
        }
    }

    if(wc.bFinishFlag)
        gQuantumCntr++;
}
//-----------------------------------------------------------------------------
uint16_t CAN_WriteDataToDevice(uint16_t targetdevice, uint32_t addr, uint32_t *value32)
{
    //byte 0: target
    //byte 1: address LSB
    //byte 2: -//-
    //byte 3: address MSB
    //byte 4: value LSB
    //byte 5: -//-
    //byte 6: -//-
    //byte 7: value MSB
    uint16_t data[8];
    uint32_t val = 0;
    memcpy(&val, value32, sizeof(uint32_t));

    data[0] = targetdevice & 0x00FF;

    data[1] = addr & 0x000000FF;
    data[2] = (addr >> 8) & 0x000000FF;
    data[3] = (addr >> 16) & 0x000000FF;

    data[4] = val & 0x000000FF;
    data[5] = (val >> 8) & 0x000000FF;
    data[6] = (val >> 16) & 0x000000FF;
    data[7] = (val >> 24) & 0x000000FF;

    uint32_t canT0 = CPUTimer_getTimerCount(TIMER_US_BASE);

    CAN_sendMessage(CANA_BASE, CAN_ID_WRITEDATATODEVICE, 8, data); // предаем команду
        while(((HWREGH(CANA_BASE + CAN_O_ES) & CAN_ES_TXOK)) !=  CAN_ES_TXOK)// ждем завершения передачи команды
        {
            if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_TX_TIMEOUT)
            {
                //CPUTimer_stopTimer(TIMER_US_BASE);
                gCANError = CAN_ERROR_TX_FAILED;
                GPIO_writePin(led4, 1);
                if((gCANDiag&0x000F)<0x000F) gCANDiag++;
                return false; //таймаут
            }
        }

    return true; //успешно
}
//-----------------------------------------------------------------------------
uint16_t CAN_GetRxdata(uint16_t rxNum) //получить данные с приемника по номеру в gCANBuffer
{
    uint16_t cmd = 1; //опрос
    uint16_t data[2];
    volatile uint16_t pktcnt = 0;//сколько пакетов ожидаем (сейчас 24+1 для ненапр. или 16+1 для напр.)
    memset(gCANBuffer, 0x00, sizeof(gCANBuffer));
#ifdef DEBUG_SKIP_RX_COLLECT
    return true; //no receivers on bench
#endif

    if(wc.currFreq>=1000)
    {
        cmd |= (1<<1);//freq
    }

    if(rxNum == 1 || rxNum == 2)
    {
        pktcnt = 12; //с ненаправленного
    }
    else
    {
        pktcnt = sizeof(struct direct_RX_CAN) * 2 / 8 + 1; //с направленного
        if(wc.isDirectCycle == true)
        {
           cmd |= (1<<2);//rxmode=direct
        }
    }

    cmd |= (rxNum & 0x0007)<<6; //номер приемника
    //cmd |= (gSectorIdx & 0x000F)<<9; //номер сектора

    data[0] = cmd&0x00FF;
    data[1] = (cmd>>8)&0x00FF;

    uint32_t canT0 = CPUTimer_getTimerCount(TIMER_US_BASE);

    gCANRxPktCnt = 0;
    CAN_sendMessage(CANA_BASE, CAN_ID_GETRXDATA, 2, data); // предаем команду
    while(((HWREGH(CANA_BASE + CAN_O_ES) & CAN_ES_TXOK)) !=  CAN_ES_TXOK)// ждем завершения передачи команды
    {
        if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_TX_TIMEOUT)
        {
            //CPUTimer_stopTimer(TIMER_US_BASE);
            gCANError = CAN_ERROR_TX_FAILED;
            GPIO_writePin(led4, 1);
            if((gCANDiag&0x000F)<0x000F) gCANDiag++;
            return false;
        }
    }

    while(gCANRxPktCnt < pktcnt) //ждем 12 или 17 пакетов от приемника
    {
       if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_RX_TIMEOUT)
       {
           //CPUTimer_stopTimer(TIMER_US_BASE);
           gCANError = CAN_ERROR_RX_DATA_TIMEOUT;
           GPIO_writePin(led4, 1);
           if(rxNum>=1 && rxNum<=4) gCANDiag |= (uint16_t)(0x0010 << (rxNum-1));
           return false;
       }
    }

    return true;
}
//-----------------------------------------------------------------------------
uint16_t CAN_GetRxdataRAW(uint16_t rxNum, uint16_t txNum) //получить RAW данные с приемника по номеру в gCANBuffer
{
    uint16_t cmd = 1;
    uint16_t data[2];
    memset(gCANBuffer, 0x00, sizeof(gCANBuffer));
#ifdef DEBUG_SKIP_RX_COLLECT
    return true; //no receivers on bench
#endif

    if(wc.currFreq>=1000)
    {
        cmd |= (1<<1);//freq
    }

    if(wc.isDirectCycle == true)
    {
        cmd |= (1<<3);//rxmode=raw
    }

    cmd |= (rxNum & 0x0007)<<6; //номер приемника
    cmd |= (txNum & 0x000F)<<9; //номер сектора

    data[0] = cmd&0x00FF;
    data[1] = (cmd>>8)&0x00FF;

    uint32_t canT0 = CPUTimer_getTimerCount(TIMER_US_BASE);

    gCANRxPktCnt = 0;
    CAN_sendMessage(CANA_BASE, CAN_ID_GETRXDATA, 2, data); // предаем команду
    while(((HWREGH(CANA_BASE + CAN_O_ES) & CAN_ES_TXOK)) !=  CAN_ES_TXOK)// ждем завершения передачи команды
    {
        if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_TX_TIMEOUT)
        {
            //CPUTimer_stopTimer(TIMER_US_BASE);
            gCANError = CAN_ERROR_TX_FAILED;
            GPIO_writePin(led4, 1);
            if((gCANDiag&0x000F)<0x000F) gCANDiag++;
            return false;
        }
    }

    while(gCANRxPktCnt < 17) //ждем 17 пакетов от приемника
    {
       if((canT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > CAN_RX_TIMEOUT)
       {
           //CPUTimer_stopTimer(TIMER_US_BASE);
           gCANError = CAN_ERROR_RX_DATA_TIMEOUT;
           GPIO_writePin(led4, 1);
           if(rxNum>=1 && rxNum<=4) gCANDiag |= (uint16_t)(0x0010 << (rxNum-1));
           return false;
       }
    }

    return true;
}
//-----------------------------------------------------------------------------
__interrupt void INT_CAN_A_1_ISR(void)
{
    //не исп.
    CAN_clearGlobalInterruptStatus(CAN_A_BASE, CAN_GLOBAL_INT_CANINT1); //Clear the global interrupt flag for the CAN interrupt line
    Interrupt_clearACKGroup(INT_CAN_A_1_INTERRUPT_ACK_GROUP); //Acknowledge this interrupt located in group 9
}
//-----------------------------------------------------------------------------
__interrupt void INT_CAN_A_0_ISR(void)
{
    volatile uint32_t status = CAN_getInterruptCause(CANA_BASE);
    if(status == CAN_INT_INT0ID_STATUS)
    {
        status = CAN_getStatus(CANA_BASE);
        if(((status  & ~(CAN_STATUS_TXOK | CAN_STATUS_RXOK)) != 7) &&
           ((status  & ~(CAN_STATUS_TXOK | CAN_STATUS_RXOK)) != 0))
        {
            gCANError = 1;
            if((gCANDiag&0xF000)<0xF000) gCANDiag+=0x1000;
        }
    }
    else if(status == 1)//TX - broadcast передано
    {
        CAN_clearInterruptStatus(CANA_BASE, 1);
        gCANError = 0;
    }
    else if(status == 2)//TX - get data передано
    {
        //gCANPktCount = 0; //начало приема 16 пакетов
        CAN_clearInterruptStatus(CANA_BASE, 2);//1
        gCANError = 0;
    }
    else if(status == 30) //кадр 0x220 - ответ bootloader'а приемника (мост прошивки)
    {
        FlashBridge_OnCanRx();
        CAN_clearInterruptStatus(CANA_BASE, 30);
    }
    else if(status == 32) //принят последний пакет с информацией
    {
        gCANRxPktCnt = 0;
        for(int i=0;i<24;i++)//информация
        {
            status = CAN_readMessage(CANA_BASE, 3+i, gCANBuffer+i*8);
            if(status == true)
                gCANRxPktCnt++;

        }

        status = CAN_readMessage(CANA_BASE, 32, gCANBuffer+8*29); //служебный
        if(status == true)
            gCANRxPktCnt++;

        CAN_clearInterruptStatus(CANA_BASE, 32);
    }
    else
    {
        CAN_clearInterruptStatus(CANA_BASE, status); //
    }


    CAN_clearGlobalInterruptStatus(CAN_A_BASE, CAN_GLOBAL_INT_CANINT0); //Clear the global interrupt flag for the CAN interrupt line
    Interrupt_clearACKGroup(INT_CAN_A_0_INTERRUPT_ACK_GROUP); //Acknowledge this interrupt located in group 9
}
//-----------------------------------------------------------------------------


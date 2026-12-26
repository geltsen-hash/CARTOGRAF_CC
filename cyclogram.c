/*
 * cyclogram.c
 *
 *  Created on: 19 февр. 2025 г.
 *      Author: user
 */
#include "_globals.h"
#include "driverlib.h"
#include "device.h"
#include "board.h"
#include "uart.h"
#include <stdio.h>
#include <string.h>
#include "CRC16ModBus.h"

#define DELAY_2ND_CYCLE 50
//#define DEBUG_SKIP_RX_UNDIRECT /* TEMP: rx1/rx2 (undirect) not emulated */

//uint16_t bIsCartograph = false;

//const uint16_t sectorsCount = 16; // общее число секторов
//const uint16_t prepareDataTimeMcs = 128; // время ожидания вычиления данных на контроллерах приемников в мкс,
                                         // кратно 64мкс, но можно указывать любые значения
uint16_t bc_cmd = 0;
uint16_t condition = 0;
uint32_t frame = 1;

float gWlim = 0.0;
float fWgAtStart = 0.0;

//===== FLOATING: параметры кванта (впоследствии из файла метрологии) =====
uint16_t T_active_q    = CYCLE_ACTIVE_QUANTA; /* 1280 quanta = 1600 ms */ // активная часть кванта, мс
uint16_t N_sector_meas = 16;                // число серий T1..T5 в кванте (>=16; при RAW всегда 16)
uint16_t Gap_units     = 0;                 // вычисляемая пауза между сериями, мс
uint16_t gAngleLog[6][16];                  // углы отправленных broadcast [tx][серия] -> RAW
uint8_t  gWgLog[48];                        // Wg, об/мин, по сериям -> Wg_burst (упаковка 2/слово)

// маппинг слотов 0..3 направленных приемников на номера передатчиков
static const uint16_t DirRx_TxMap[2][4] = {{1,2,4,5},{1,2,3,5}}; // Rzx1, Rzx2
struct TOneWorkCycle wc;
struct CycleTiming gCycleTiming;
struct CycleTiming gCycleTimingLog[CYCLE_TIMING_SAMPLES];
uint32_t gCycleTimingSeq;
/*const uint16_t constTx_undirect[6] = {1,2,3,4,5,7};
const uint16_t constTxWorkTime[7] = {4,4,4,8,8,4,0};*/

// GetWlim удалена: расписание оборотов отменено (старого понятия "оборот" нет).

// Конструктор по умолчанию
void TOneWorkCycle_Create()
{
  GPIO_writePin(led1, 0);
  GPIO_writePin(led2, 0);
  GPIO_writePin(led3, 0);
  GPIO_writePin(led4, 0);

  if(CheckMetroData() == 0)
  {
      GPIO_writePin(led3, 1); //ошибка в файле метрологии
  }
  fWgAtStart = (fabs(Wg)*30.0)/PI;

  if(gWorkType == TYPE_CARTOGRAPH) //======================================КАРТОГРАФ==================================
  {
    if(fabs(Wg)>=(PI*Metro.MinRotSpeed)/30.0) //2*pi
      wc.isDirectCycle = true;
    else
      wc.isDirectCycle = false;

    wc.freqMode = (FMode)((Metro.select_key >> 24) & 0x0003);

    if(wc.freqMode == FMODE_400_ONLY)//только 400
    {
        wc.currFreq = Metro.F[0];
    }
    else if(wc.freqMode == FMODE_2000_ONLY) //только 2000
    {
        wc.currFreq = Metro.F[1];
    }
    else if(wc.freqMode == FMODE_BOTH)
    {
        if(frame & 1) //по очереди: четный-нечетный фрейм
        {
            wc.currFreq = Metro.F[0];
        }
        else
        {
            wc.currFreq = Metro.F[1];
        }
    }
    else
    {
        GPIO_writePin(led3, 1); //ошибка в файле метрологии
    }

  }
  else if(gWorkType == TYPE_LWD_4TX) //======================================ИНДУКЦИОННИК==================================
  {
      //в этом режиме всегда ненапр. измерения 4 передатчика + молчащий по 4 мс
      wc.isDirectCycle = false;
      wc.currFreq = Metro.F[0];

      wc.Tx_undirect[0] = 1;
      wc.Tx_undirect[1] = 2;
      wc.Tx_undirect[2] = 3;
      wc.Tx_undirect[3] = 4;
      wc.Tx_undirect[4] = 7;
      wc.Tx_undirect[5] = 7;


      wc.delay2ndCycle = DELAY_2ND_CYCLE;
  }
  else
  {
      //неподдерживаемый тип
      GPIO_writePin(led3, 1);
      delay_ms(500);
  }

  wc.inclinoSector = 0;
  wc.sectorCounter = 0;
  wc.indexTxByTurn = 0; // для молчащих передатчиков это не важно
  wc.currTx = 0; // начинаем всегда с молчащих передатчиков
  wc.timeUnitCounter = 0;
  wc.allTimeUnits = TX_SLOT_QUANTA; // число тиков для молчащих передатчиков
  wc.prepareDataTimeMcsCounter = 0;
  wc.lastSchedQuanta = wc.schedQuanta;
  wc.bFinishFlag = false;
  wc.bTxActive = false;

  wc.currSubState = DMCSS_WaitForRequest;

  //AllData.frame = frame++;
}
//-------------------------------------------------------------------------------------------------------------
//volatile uint16_t crc_rx = 0;
volatile uint16_t bFreq = 0;
void WorkCyclogram()
{
  uint16_t crc = 0;
  volatile uint16_t crc_rx = 0;
  //volatile uint16_t bFreq = 0;
  if(wc.currFreq >= 1000)
    bFreq = 1;
  else
    bFreq = 0;

  if(wc.currSubState==DMCSS_WaitForRequest)
  {
    if(bExtCmdGetData)
    { // пришла команда от Олега на получение данных:
        bExtCmdGetData = false;
      //1. Отправляем данные Олегу - делаем это блокирующими посылками

      //2. Инициализируем счетчики и переменные и переходим в сбор данных для первого кванта:
        wc.indexTxByTurn = 0; // начинаем с начального передатчика
        wc.sectorCounter = 0; // это просто счетчик секторов, который начинается с нуля а заканчивается 15;
                         // собственно привязка к конкретному сектору заключается в inclinoSector

        wc.currTx = 0; // молчащий передатчик
        wc.allTimeUnits = TX_SLOT_QUANTA;
        wc.timeUnitCounter = 0;
        wc.bFinishFlag = false;
        wc.burstCounter = 0;
        memset(gAngleLog, 0, sizeof(gAngleLog));
        memset(gWgLog, 0, sizeof(gWgLog));
        T_active_q = IsRawMode() ? CYCLE_ACTIVE_QUANTA : CYCLE_NON_RAW_ACTIVE_QUANTA;
        N_sector_meas = Metro.N_sector_meas; // число серий из файла метрологии
        if(IsRawMode())
            N_sector_meas = 16; //режим Картограф+RAW - жестко 16 серий
        { //расчет паузы между сериями из бюджета T_active_ms
            uint16_t series_q = N_DIR_TX*TX_SLOT_QUANTA;
            uint32_t budget = T_active_q - TX_SLOT_QUANTA; //минус молчащий
            uint16_t max_series = GetMaxSectorMeasurements(T_active_q, MIN_SECTOR_GAP_QUANTA);
            if(N_sector_meas < 16) N_sector_meas = 16; //минимум для направленного цикла
            if(N_sector_meas > max_series)
                N_sector_meas = max_series; //clamp - N не влезает
            Gap_units = (uint16_t)((budget - (uint32_t)N_sector_meas*series_q)/N_sector_meas);
        }
        wc.cycleStartTime_ms = GetNow(); // здесь начали считать время цикла;
        GPIO_writePin(led1, 0);
        GPIO_writePin(led2, 1); //begin --------------------------
        //GPIO_writePin(led3, 0);
        GPIO_writePin(led4, 0);
#ifndef EMUL
        CAN_Send_Broadcast(); //0-й молчащий передатчик
#endif
        wc.bTxActive = true;
        wc.currSubState = DMCSS_SilentTxState;
    }
  }
  else if(wc.currSubState==DMCSS_SilentTxState)
  {
    uint16_t dQuanta = wc.schedQuanta - wc.lastSchedQuanta;
    if(dQuanta)
    {  // было прерывание от АЦП
        wc.lastSchedQuanta += dQuanta;
        wc.timeUnitCounter += dQuanta;
      if(wc.timeUnitCounter>=wc.allTimeUnits)
      { // переходим к следующему передатчику:
        wc.timeUnitCounter = 0;
        if(wc.isDirectCycle || gWorkType==TYPE_CARTOGRAPH) // направленный цикл (FLOATING: без секторов, сразу Tzz1)
        {
            wc.currTx = 1;
            wc.allTimeUnits = TX_SLOT_QUANTA;
            wc.timeUnitCounter = 0;
#ifndef EMUL
            CAN_Send_Broadcast();
#endif
            wc.bTxActive = true;
        }
        else //ненаправленный цикл
        {
            wc.currTx = wc.Tx_undirect[wc.indexTxByTurn];
            wc.allTimeUnits = TX_SLOT_QUANTA;
#ifndef EMUL
            CAN_Send_Broadcast(); //1-й передатчик
#endif
            wc.bTxActive = true;
        }
        wc.currSubState = DMCSS_IntermedialState;
      }
    }
  }

  else if(wc.currSubState==DMCSS_IntermedialState)
  {
        uint16_t dQuanta = wc.schedQuanta - wc.lastSchedQuanta;
        if(dQuanta)
        {  // было прерывание от АЦП (1 тик = 1 мс)
            wc.lastSchedQuanta += dQuanta;
            wc.timeUnitCounter += dQuanta;
            if(wc.timeUnitCounter>=wc.allTimeUnits)
            {
                wc.timeUnitCounter = 0;
                if(wc.isDirectCycle || gWorkType==TYPE_CARTOGRAPH)//---------------НАПРАВЛЕННЫЙ ЦИКЛ (FLOATING: без секторов)------------------------
                {
                    if(wc.bTxActive)//закончился бурст текущего передатчика
                    {
                        if(wc.currTx < N_DIR_TX)//в серии остались передатчики
                        {
                            wc.currTx++;
                            wc.allTimeUnits = TX_SLOT_QUANTA;
#ifndef EMUL
                            CAN_Send_Broadcast();
#endif
                        }
                        else//серия Tzz1..Tzz5 завершена - пауза между сериями
                        {
                            wc.bTxActive = false;
                            wc.allTimeUnits = Gap_units;
                        }
                    }
                    else//закончилась пауза между сериями - новая серия или конец кванта
                    {
                        wc.burstCounter++;
                        if(wc.burstCounter >= N_sector_meas || !wc.isDirectCycle)//квант завершен
                        {
                            wc.burstCounter = 0;
                            wc.bFinishFlag = true;
                            wc.bTxActive = false;
#ifndef EMUL
                            CAN_Send_Broadcast();
                            wc.currSubState = DMCSS_PreparingData;
                            wc.rxPrepT0 = CPUTimer_getTimerCount(TIMER_US_BASE);
#else
                            wc.currSubState = DMCSS_GettingData;
#endif
                        }
                        else//новая серия: снова с первого передатчика
                        {
                            wc.currTx = 1;
                            wc.allTimeUnits = TX_SLOT_QUANTA;
#ifndef EMUL
                            CAN_Send_Broadcast();
#endif
                            wc.bTxActive = true;
                        }
                    }
                }
                else //---------------НЕНАПРАВЛЕННЫЙ ЦИКЛ------------------------
                {
                    if(wc.bTxActive)
                    {
                        wc.bTxActive = false;
                        if(wc.indexTxByTurn<6)
                        {
                            wc.indexTxByTurn++;
                        }
                        if((wc.indexTxByTurn<6)&&(wc.Tx_undirect[wc.indexTxByTurn]!=7))
                        { // если новый передатчик существует:
                            wc.currTx = wc.Tx_undirect[wc.indexTxByTurn];
                            wc.allTimeUnits = TX_SLOT_QUANTA;
                            wc.bTxActive = true;
#ifndef EMUL
                            CAN_Send_Broadcast();
#endif
                        }
                        else
                        {
                            wc.bFinishFlag = true;
                            wc.bTxActive = false;
#ifndef EMUL
                            CAN_Send_Broadcast();
                            wc.currSubState = DMCSS_PreparingData;
                            wc.rxPrepT0 = CPUTimer_getTimerCount(TIMER_US_BASE);
#else
                            wc.currSubState = DMCSS_GettingData;
#endif
                        }
                    }
                }//endif isDirectCycle
            }//endif wc.timeUnitCounter>=wc.allTimeUnits
          }//endif wasadcint
    // Если вышло время максимальной длительности цикла, то вываливаемся:
    if((uint32_t)(GetNow() - wc.cycleStartTime_ms) >= ((uint32_t)T_active_q * 5U) / 4U)
    {
      // Здесь собственно вываливаемся на обработку:
      // Посылаем команду на окончание цикла:
        wc.bFinishFlag = true;
        wc.bTxActive = false;
#ifndef EMUL
        CAN_Send_Broadcast();
        // И переходим в состояние ожидания подготовки данных:
        wc.currSubState = DMCSS_PreparingData;
        wc.rxPrepT0 = CPUTimer_getTimerCount(TIMER_US_BASE);
#else
        wc.currSubState = DMCSS_GettingData;
#endif

    }
  }
  else if(wc.currSubState==DMCSS_PreparingData)
  {
    // ждем по времени и переходим в состояние приема данных из приемников :
    if((wc.rxPrepT0 - CPUTimer_getTimerCount(TIMER_US_BASE)) > RX_PREPARETIME_US)
    {
        wc.currSubState = DMCSS_GettingData;
        //CPUTimer_stopTimer(TIMER_US_BASE); //1.12.2025
    }
  }
  else if(wc.currSubState==DMCSS_GettingData)
  {
      gCycleTiming.can_begin = CPUTimer_getTimerCount(TIMER_US_BASE);
      memset(&AllData[bFreq], 0x00, sizeof(struct ALLDATA));
      memset(&AllRxDataRAW, 0x00, sizeof(AllRxDataRAW));
      memset(&GPData, 0x00, sizeof(GPData));

      if(gWorkType == TYPE_CARTOGRAPH)
          AllData[bFreq].frame = frame++; //для картографа инктементируем фрейм тут

      // TODO(FLOATING): start_sector removed; Wg_burst profile in stage 3
#ifndef EMUL
    // Принимаем последовательно данные со всех приемников:
      volatile uint16_t success;
      // В режиме эмуляции Metro.EmulRxMask разграничивает опрос: бит N = приёмник N, 0 = все.
      #define RX_POLL_ENABLED(rx) ((gEmulRotateMode == 0) || (Metro.EmulRxMask == 0) || ((Metro.EmulRxMask >> (rx)) & 1U))
#ifndef DEBUG_SKIP_RX_UNDIRECT
      success = RX_POLL_ENABLED(1) ? CAN_GetRxdata(1) : 0; //с 1 приемника получаем данные всегда
      if(success)
      {
          crc = CRC16(gCANBuffer, sizeof(struct undirect_RX)*2); //подсчет CRC
          crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
          if(crc == crc_rx)
              PackBuffer(gCANBuffer, (uint16_t *)&(AllData[bFreq].R_zz), sizeof(struct undirect_RX)); // было 40
          else
          {
              GPIO_writePin(led3, 1);
              if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
          }
      }
#endif

      if(wc.isDirectCycle)//если направленный цикл - забираем данные с 3 и 4 приемника
      {
          success = RX_POLL_ENABLED(3) ? CAN_GetRxdata(3) : 0;
          if(success)
          {
              crc = CRC16(gCANBuffer, sizeof(struct direct_RX_CAN)*2); //подсчет CRC
              crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
              if(crc == crc_rx)
                  PackDirectRxBuffer(gCANBuffer, &AllData[bFreq].R_zx[0]);
              else
              {
                  GPIO_writePin(led3, 1);
                  if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
              }
          }

          success = RX_POLL_ENABLED(4) ? CAN_GetRxdata(4) : 0;
          if(success)
          {
              crc = CRC16(gCANBuffer, sizeof(struct direct_RX_CAN)*2); //подсчет CRC
              crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение
              if(crc == crc_rx)
                  PackDirectRxBuffer(gCANBuffer, &AllData[bFreq].R_zx[1]);
              else
              {
                  GPIO_writePin(led3, 1);
                  if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
              }
          }

          //10.04.2026 DataValid - для телесистемы
          if(AllData[bFreq].R_zx[0].condition != 0 && AllData[bFreq].R_zx[1].condition != 0)
              AllData[bFreq].DataValid = 1;
          else
              AllData[bFreq].DataValid = 0;


          if(IsRawMode())//Получение RAW data со всех направленных приемников
          {
             //3 приемник
            success = RX_POLL_ENABLED(3) ? CAN_GetRxdataRAW(3, 1) : 0; //RX3 TX1
            if(success)
            {
              crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
              crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
              if(crc == crc_rx)
                  PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_L[0]), 64);
              else
              {
                  GPIO_writePin(led3, 1);
                  if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
              }

              //AllData[bFreq].TXSectorCondition[0] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }

            success = RX_POLL_ENABLED(3) ? CAN_GetRxdataRAW(3, 2) : 0; //RX3 TX2
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_L[1]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[1] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }

            success = RX_POLL_ENABLED(3) ? CAN_GetRxdataRAW(3, 4) : 0; //RX3 TX4
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_L[2]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[2] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }

            success = RX_POLL_ENABLED(3) ? CAN_GetRxdataRAW(3, 5) : 0; //RX3 TX5
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_L[3]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[3] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }

             //4 приемник
            success = RX_POLL_ENABLED(4) ? CAN_GetRxdataRAW(4, 1) : 0; //RX4 TX1
            if(success)
            {
              crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
              crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
              if(crc == crc_rx)
                  PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_R[0]), 64);
              else
              {
                  GPIO_writePin(led3, 1);
                  if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
              }

              //AllData[bFreq].TXSectorCondition[4] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }
            success = RX_POLL_ENABLED(4) ? CAN_GetRxdataRAW(4, 2) : 0; //RX4 TX2
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_R[1]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[5] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }
            success = RX_POLL_ENABLED(4) ? CAN_GetRxdataRAW(4, 3) : 0; //RX4 TX3
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_R[2]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[6] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }
            success = RX_POLL_ENABLED(4) ? CAN_GetRxdataRAW(4, 5) : 0; //RX4 TX5
            if(success)
            {
                crc = CRC16(gCANBuffer, 128 /* слов: блок I/Q от приёмника, протокол не менялся */); //подсчет CRC
                crc_rx = (gCANBuffer[233]&0x00FF)|((gCANBuffer[234]&0x00ff)<<8)&0xFF00; //принятое значение CRC
                if(crc == crc_rx)
                    PackBuffer(gCANBuffer, (uint16_t *)&(AllRxDataRAW.Rx_R[3]), 64);
                else
                {
                    GPIO_writePin(led3, 1);
                    if((gCANDiag&0x0F00)<0x0F00) gCANDiag+=0x0100;
                }

                //AllData[bFreq].TXSectorCondition[7] = (gCANBuffer[235] + gCANBuffer[236]*256 + gCANBuffer[237]*65536 + gCANBuffer[238]*16777216);
            }
          }
          //FLOATING: инклинометр вписывает углы, которые он же рассылал в broadcast
          {
              for(uint16_t j=0;j<4;j++)
              {
                  memcpy(AllRxDataRAW.Rx_L[j].angle_deg_x10, gAngleLog[DirRx_TxMap[0][j]], sizeof(uint16_t)*16);
                  memcpy(AllRxDataRAW.Rx_R[j].angle_deg_x10, gAngleLog[DirRx_TxMap[1][j]], sizeof(uint16_t)*16);
              }
          }
      }
#else
      //emul
              AllData[bFreq].R_zz.Rzz1[0] = 1.10 + I*1.10;
              AllData[bFreq].R_zz.Rzz1[1] = 1.11 + I*1.11;
              AllData[bFreq].R_zz.Rzz1[2] = 1.12 + I*1.12;
              AllData[bFreq].R_zz.Rzz1[3] = 1.13 + I*1.13;
              AllData[bFreq].R_zz.Rzz2[0] = 2.10 + I*2.10;
              AllData[bFreq].R_zz.Rzz2[1] = 2.11 + I*2.11;
              AllData[bFreq].R_zz.Rzz2[2] = 2.12 + I*2.12;
              AllData[bFreq].R_zz.Rzz2[3] = 2.13 + I*2.13;
              AllData[bFreq].R_zz.temperature = 36.6;

              AllData[bFreq].R_zx[0].Tx_0 = 1.23456;
              AllData[bFreq].R_zx[0].temperature = 36.6;
              AllData[bFreq].R_zx[0].amp_Vzx[0] = 0.1;
              AllData[bFreq].R_zx[0].amp_Vzx[1] = 0.2;
              AllData[bFreq].R_zx[0].amp_Vzx[2] = 0.3;
              AllData[bFreq].R_zx[0].amp_Vzx[3] = 0.4;
              AllData[bFreq].R_zx[0].amp_Vzz[0] = 1.1;
              AllData[bFreq].R_zx[0].amp_Vzz[1] = 1.2;
              AllData[bFreq].R_zx[0].amp_Vzz[2] = 1.3;
              AllData[bFreq].R_zx[0].amp_Vzz[3] = 1.4;
              AllData[bFreq].R_zx[0].border_angle[0] = 11.11;
              AllData[bFreq].R_zx[0].border_angle[1] = 22.11;
              AllData[bFreq].R_zx[0].border_angle[2] = 33.11;
              AllData[bFreq].R_zx[0].border_angle[3] = 44.11;
              AllData[bFreq].R_zx[0].ph_Vzx_Vzz[0] = 1.0;
              AllData[bFreq].R_zx[0].ph_Vzx_Vzz[1] = 2.0;
              AllData[bFreq].R_zx[0].ph_Vzx_Vzz[2] = 3.0;
              AllData[bFreq].R_zx[0].ph_Vzx_Vzz[3] = 4.0;
              AllData[bFreq].R_zx[0].dv[0] = 11.0;
              AllData[bFreq].R_zx[0].dv[1] = 12.0;
              AllData[bFreq].R_zx[0].dv[2] = 13.0;
              AllData[bFreq].R_zx[0].dv[3] = 14.0;
              AllData[bFreq].R_zx[0].Geo[0] = 11.11 + I*11.111;
              AllData[bFreq].R_zx[0].Geo[1] = 12.11 + I*21.111;
              AllData[bFreq].R_zx[0].Geo[2] = 13.11 + I*31.111;
              AllData[bFreq].R_zx[0].Geo[3] = 14.11 + I*41.111;
              AllData[bFreq].R_zx[0].condition = 1;

              AllData[bFreq].R_zx[1].Tx_0 = 1.23456;
              AllData[bFreq].R_zx[1].temperature = 36.6;
              AllData[bFreq].R_zx[1].amp_Vzx[0] = 0.1;
              AllData[bFreq].R_zx[1].amp_Vzx[1] = 0.2;
              AllData[bFreq].R_zx[1].amp_Vzx[2] = 0.3;
              AllData[bFreq].R_zx[1].amp_Vzx[3] = 0.4;
              AllData[bFreq].R_zx[1].amp_Vzz[0] = 1.1;
              AllData[bFreq].R_zx[1].amp_Vzz[1] = 1.2;
              AllData[bFreq].R_zx[1].amp_Vzz[2] = 1.3;
              AllData[bFreq].R_zx[1].amp_Vzz[3] = 1.4;
              AllData[bFreq].R_zx[1].border_angle[0] = 11.11;
              AllData[bFreq].R_zx[1].border_angle[1] = 22.11;
              AllData[bFreq].R_zx[1].border_angle[2] = 33.11;
              AllData[bFreq].R_zx[1].border_angle[3] = 44.11;
              AllData[bFreq].R_zx[1].ph_Vzx_Vzz[0] = 1.0;
              AllData[bFreq].R_zx[1].ph_Vzx_Vzz[1] = 2.0;
              AllData[bFreq].R_zx[1].ph_Vzx_Vzz[2] = 3.0;
              AllData[bFreq].R_zx[1].ph_Vzx_Vzz[3] = 4.0;
              AllData[bFreq].R_zx[1].dv[0] = 11.0;
              AllData[bFreq].R_zx[1].dv[1] = 12.0;
              AllData[bFreq].R_zx[1].dv[2] = 13.0;
              AllData[bFreq].R_zx[1].dv[3] = 14.0;
              AllData[bFreq].R_zx[1].Geo[0] = 11.21 + I*12.111;
              AllData[bFreq].R_zx[1].Geo[1] = 12.21 + I*22.111;
              AllData[bFreq].R_zx[1].Geo[2] = 13.21 + I*32.111;
              AllData[bFreq].R_zx[1].Geo[3] = 14.21 + I*42.111;
              AllData[bFreq].R_zx[1].condition = 1;

              AllData[bFreq].phase_smt[0] = 1.1;
              AllData[bFreq].phase_smt[1] = 2.1;
              AllData[bFreq].phase_smt[2] = 3.1;
              AllData[bFreq].phase_smt[3] = 4.1;

              AllData[bFreq].rho_smt[0] = 2.1;
              AllData[bFreq].rho_smt[1] = 2.2;
              AllData[bFreq].rho_smt[2] = 2.3;
              AllData[bFreq].rho_smt[3] = 2.4;
              AllData[bFreq].signature = Metro.signature;
              AllData[bFreq].INC.Aps = MTF_deg;
              AllData[bFreq].INC.Azm = angle_azm_deg;
              AllData[bFreq].INC.Zen = angle_zen_deg;
              AllData[bFreq].dds_freq = wc.currFreq;
              for(uint16_t i=0;i<24;i++)
                  AllData[bFreq].Wg_burst[i] = (uint16_t)gWgLog[2*i] | ((uint16_t)gWgLog[2*i+1]<<8);
              AllData[bFreq].reserved_tail = gCANDiag;
              gCANDiag = 0; // per-cycle: reset after packing

              AllData[bFreq].ATT_dB_geo_signal_smt[0] = 10.0;
              AllData[bFreq].ATT_dB_geo_signal_smt[1] = 20.0;
              AllData[bFreq].ATT_dB_geo_signal_smt[2] = 30.0;
              AllData[bFreq].ATT_dB_geo_signal_smt[3] = 40.0;

              AllData[bFreq].PH_deg_geo_signal_smt[0] = 11.1;
              AllData[bFreq].PH_deg_geo_signal_smt[1] = 22.2;
              AllData[bFreq].PH_deg_geo_signal_smt[2] = 33.3;
              AllData[bFreq].PH_deg_geo_signal_smt[3] = 44.4;

            //raw
            for(uint16_t i=0;i<16;i++)
            {
                for(uint16_t j=0;j<4; j++)
                {
                    AllRxDataRAW.Rx_L[j].Im_sector[i] = i*0.1;
                    AllRxDataRAW.Rx_L[j].Re_sector[i] = i*0.2;
                    AllRxDataRAW.Rx_R[j].Im_sector[i] = i*0.3;
                    AllRxDataRAW.Rx_R[j].Re_sector[i] = i*0.4;
                }
            }

            //gp_data


#endif
      gCycleTiming.can_end = CPUTimer_getTimerCount(TIMER_US_BASE);
      gCycleTiming.diag = gCANDiag;
      gCycleTiming.frame = AllData[bFreq].frame;
      AllData[bFreq].signature = Metro.signature;
      AllData[bFreq].INC.Aps = MTF_deg;
      AllData[bFreq].INC.Azm = angle_azm_deg;
      AllData[bFreq].INC.Zen = angle_zen_deg;
      AllData[bFreq].dds_freq = wc.currFreq;
      for(uint16_t i=0;i<24;i++)
          AllData[bFreq].Wg_burst[i] = (uint16_t)gWgLog[2*i] | ((uint16_t)gWgLog[2*i+1]<<8);
              AllData[bFreq].reserved_tail = gCANDiag;
              gCANDiag = 0; // per-cycle: reset after packing

      //condition = GetTXCondition(&AllData[bFreq], &Metro, bFreq);
      //AllData[bFreq].R_zz.condition = condition; //27.07.26
      //simmetry(&AllData[bFreq], &Metro, bFreq, condition, nTx);  //-?
      struct ID id = get_sonde_id(Metro.signature);
      condition = GetTXCondition(&AllData[bFreq], &Metro, bFreq);
      simmetry(&AllData[bFreq], &Metro, bFreq, condition, id.N_Tx);
      for(int Tx = 0; Tx < 4; Tx++)
      {
          RO_ARG(&Metro, &AllData[bFreq], Tx, bFreq);
          RO_ATT(&Metro, &AllData[bFreq], Tx, bFreq);
      }

      //calc_geo_smt(&AllData[bFreq]);
      calc_geo_signal_smt(&Metro, &AllData[bFreq], bFreq);
      //---------------------------------------------
      OutCompressedData(&AllData[0], &Metro);
      gCycleTiming.ready = CPUTimer_getTimerCount(TIMER_US_BASE);

      if(gWorkType == TYPE_CARTOGRAPH)
      {
           wc.currSubState = DMCSS_DONE;
           GPIO_writePin(led2, 0);
      }
      else if(gWorkType == TYPE_LWD_4TX)//в этом режиме 2 цикла на 2 частотах всегда
      {
          if(bFreq == 0) //будем делать еще 1 цикл на 2 частоте
              wc.currSubState = DMCSS_Perform2ndCycle;
          else //2 цикла завершено
          {
              transform_data(&AllData[0], &GPData);
              GPData.frame = frame;
              wc.currSubState = DMCSS_DONE;
              frame++;
              GPIO_writePin(led2, 0);
          }
      }
      else
      {
          // пока не поддерживаемый тип
      }
  }
  else if(wc.currSubState==DMCSS_Perform2ndCycle)
  {
      uint16_t dQuanta = wc.schedQuanta - wc.lastSchedQuanta;
      if(dQuanta)
      {
          wc.lastSchedQuanta += dQuanta;
          //задержка между частотами при LWD 4 TX
          if(wc.delay2ndCycle > 0)
          {
              wc.delay2ndCycle = (wc.delay2ndCycle > dQuanta) ? (wc.delay2ndCycle - dQuanta) : 0;
          }
          else
          {
              //в режиме простого индукционника начинаем еще 1 цикл измерений на 2 частоте
              wc.inclinoSector = 0;
              wc.sectorCounter = 0;
              wc.indexTxByTurn = 0; // для молчащих передатчиков это не важно
              wc.currTx = 0; // начинаем всегда с молчащих передатчиков
              wc.timeUnitCounter = 0;
              wc.prepareDataTimeMcsCounter = 0;
              wc.lastSchedQuanta = wc.schedQuanta;
              wc.bFinishFlag = false;
              wc.bTxActive = false;
              wc.currFreq = Metro.F[1];
              bFreq = 1;
              wc.allTimeUnits = TX_SLOT_QUANTA;
              wc.cycleStartTime_ms = GetNow(); // здесь начали считать время цикла;
#ifndef EMUL
              CAN_Send_Broadcast(); //0-й молчащий передатчик
#endif
              wc.bTxActive = true;
              wc.currSubState = DMCSS_SilentTxState;
          }
      }
  }
  else
  {
      // Ничего не делаем
  }
}

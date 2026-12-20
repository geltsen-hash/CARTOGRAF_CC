/*
 * int_data_ready.c
 *
 *  Created on: 19 февр. 2024 г.
 *      Author: user
 */

#include "driverlib.h"

#include "_globals.h"

#include "device.h"

#include "board.h"

#include "MMC5983_spi.h"

#include "spil3gd20.h"

#include "spiADXL355.h"

#include "math_angles.h"

#include "emu_speed_profile.h"

#include <math.h>

#include <stdio.h>

#include <complex.h>

//#include "sw_prioritized_isr_levels.h"



uint16_t dbgSkipSecorNum = 0; //какой сектор

uint16_t dbgSkipCnt = 0; //сколько раз пропускать



volatile float Wg;

float Wg_offset = 0;

float Wg_1000 = 0;









extern float aps_m_arr_deg[17];

extern uartPrintMode uPm;



volatile boolean bIsMoving = true;

extern bool bAPSPrinted;


int MA_WINDOW_SIZE;  //окно скользящего среднего для данных с АЦП 32

int MLD_WINDOW_SIZE ; //окно CЛО

int delta; //добавляется 1, если угловое расстояние до следующего индекса мало


uint64_t CORRECTION_TIME = 2000; //время без движения, по истечении которого применяется коррекция MTF = GTF (мс)

volatile float fMTFIntrvalBegin, fMTFIntervalEnd; //начало и конец "вилки MTF"

// для сырых, после скользящего среднего и калиброванных данных и скользящего среднего

int16_t Wxyz[3];    //буфер для чтения с датчика

long Mxyz[3];    //буфер для чтения с датчика

int32_t Gxyz[3];    //буфер для чтения с датчика

struct Vec G_raw, M_raw, W_raw, G_ma, M_ma, W_ma, G, M, W;

struct Vec GBuff, MBuff, WBuff; //для печати

struct Vec G_Summa = {0,0,0}, M_Summa = {0,0,0}, W_Summa = {0,0,0}, G_Data[64], M_Data[64], W_Data[64];



// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��� ����������

struct Cal G_offset_sens = { 3909340,  3912131,  3944069,1,0,0,0,1,0,0,0,1 },

           M_offset_sens = { -4910770, -3802600, -3421118,1,0,0,0,0.897,0,0,0,1 },

           W_offset_sens = { 0,0,0,0.001221726,0,0,0,0.001221726,0,0,0,0.001221726 },//rad per digit



           G_offset_sens_add = { 0,0,0,1,0,0,0,1,0,0,0,1 },

           M_offset_sens_add = { 0,0,0,1,0,0,0,1,0,0,0,1 },

           W_offset_sens_add = { 0,0,0,1,0,0,0,1,0,0,0,1 };

//установки

struct INC_SET *Settings = (struct INC_SET*)&Metro.inc_set;



// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ����

float angle_aps, angle_zen, angle_azm, angle_aps_m, MTF,MTF_m_p;

float angle_zen_deg, angle_aps_deg, angle_azm_deg, angle_aps_m_deg, MTF_deg;



//для следящего алгоритма и СЛО

float G_modul, M_modul, W_modul;

float omega;

float g_modul_buff[64], m_modul_buff[64], w_modul_buff[64], slo_modul_g, slo_modul_m, slo_modul_w;// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��� ���

float MTF_buff[128];//буфер для следящего алгоритма

float abc[3] = {0,};//коэфф. аппрох. полинома 2го порядка abc[0]*х*х + abc[1]*х + abc[2]

float history_angle = (20*PI) / 180; //угловая величина буфера аппрохимации

float prediction;// для предсказанного значения

int N = 128, K = 128;

float K_predict = 0.5;

extern float S_x[130][5];//предварительно посчитанные коэфф для прогноза




volatile float G_M_angle = -PI; //



float sector = PI/8;

float idx;

//float rot = 1;

volatile uint32_t  tim = 0, no_mov_delay_tim = 0;



volatile bool start_circle;

float MA_delay = 0;



volatile uint64_t NextCorrTime = 0;



//-----------------------------------------------------------------------------

__interrupt void INT_TIMER0_1MS_ISR(void) // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ����� ���� �������� � �������� 1��

{

   //==========================================================================

    // Nested interrupt preamble: allow TIMER1 (INT13) and group INT1 to

    // preempt this ISR so that the 1 ms Now counter stays real-time even

    // while the sensor processing body is long.

    //

    volatile uint16_t tempPIEIER = HWREGH(PIECTRL_BASE + PIE_O_IER1);

    volatile uint16_t tempIER = IER;



    IER |= 0x1000U;                    /* M_INT13 */

    IER &= 0x1000U;                    /* only INT13: TIMER0 cannot re-enter itself */



    //

    // Enable Interrupts

    //

    Interrupt_clearACKGroup(0xFFFFU);

    __asm("  NOP");

    EINT;

//==============================================================================


static uint16_t i_filter = 0;



  N = Settings->N;

  K = Settings->K;

  K_predict = Settings->K_predict;

  MA_WINDOW_SIZE = Settings->MA_WINDOW_SIZE;

  MLD_WINDOW_SIZE = Settings->MLD_WINDOW_SIZE;

  //WMIN = Settings.W_MIN;// rad/c

  //WMAX - удалён (старый алгоритм)

  history_angle = Settings->history_angle;



        //todo: получение данных в буфер

#ifdef EMUL



        G_raw.X = -6400;  //0

        G_raw.Y = 250000;  //2

        G_raw.Z = -3300;  //1



        M_raw.X = 4580;

        M_raw.Y = 8251; //-

        M_raw.Z = -908;



        W_raw.X = 3;

        W_raw.Y = 9;

        W_raw.Z = -14;

#else

        L3GD20_ReadXYZ(Wxyz); //читаем гироскоп

        ADXL355_ReadXYZ(Gxyz);

        MMC5983_ReadXYZ(Mxyz);

        MMC5983_StartAutoSR(); // Запуск следующего цикла Auto_SR на 1.25 мс вперед



        //пишем в ячейки для сырых данных

        G_raw.X = Gxyz[1];  //0

        G_raw.Y = Gxyz[2];  //2

        G_raw.Z = Gxyz[0];  //1



        M_raw.X = Mxyz[1];

        M_raw.Y = -Mxyz[2]; //-

        M_raw.Z = Mxyz[0];



        W_raw.X = Wxyz[0];

        W_raw.Y = Wxyz[2];

        W_raw.Z = Wxyz[1];

#endif



        //скользящее среднее

        //вычитаем  значение   i ячейки массива окна из суммы всех значений окна скользящего среднего

        G_Summa  = vctr_diff(G_Summa, G_Data[i_filter]);

        M_Summa  = vctr_diff(M_Summa, M_Data[i_filter]);

        W_Summa  = vctr_diff(W_Summa, W_Data[i_filter]);

        //обновляем i ячейку массива окна скользящего среднего

        G_Data[i_filter] = G_raw;

        M_Data[i_filter] = M_raw;

        W_Data[i_filter] = W_raw;

        // заносим сырые  G M

        G_Summa = vctr_summ(G_Summa, G_Data[i_filter]);

        M_Summa = vctr_summ(M_Summa, M_Data[i_filter]);

        W_Summa = vctr_summ(W_Summa, W_Data[i_filter]);

        // прибавляем обновленное  значениеi ячейки массива к сумме всех значений окна скользящего среднего

        G_ma = vctr_mltp_n(1.0/MA_WINDOW_SIZE, G_Summa);

        M_ma = vctr_mltp_n(-1.0/MA_WINDOW_SIZE, M_Summa);

        W_ma = vctr_mltp_n(1.0/MA_WINDOW_SIZE, W_Summa);



        G = G_ma;

        M = M_ma;

        W = W_ma;



       //окончательные калибровки

       //теперь вычитаем offset и умножаем на матрицу, где главная диагональ - это масштабы осей,

       //XY=YX,XZ=ZX,ZY=YZ - малые диагонали, отвечающие за неортогонaльность осей.

       G = callibrate(G, G_offset_sens);

       M = callibrate(M, M_offset_sens);

       W = callibrate(W, W_offset_sens);



       GBuff = G; //печать

       MBuff = M;

       WBuff = W;





       #ifdef EMU_ROTATION_PROFILE

       float emu_rpm = 0.0f;

       float emu_dt_ms = 0.0f;

       static uint32_t emuPrevUs = 0;

       {

           uint32_t emuNowUs = CPUTimer_getTimerCount(TIMER_US_BASE); /* free-running ~1MHz, no masking */

           if(emuPrevUs == 0) emuPrevUs = emuNowUs;

           emu_dt_ms = (float)(emuPrevUs - emuNowUs) / 1000.0f;

           gEmuLastDtUs = emuPrevUs - emuNowUs;

           emuPrevUs = emuNowUs;

       }

       gEmuCurRpmX100 = EmuProfileCurRpmX100();

       if(gEmulRotateMode == 1)      emu_rpm = (float)EmuProfileCurRpmX100()/100.0f;

       else if(gEmulRotateMode == 2) emu_rpm = (float)gEmulRotateSpeed;

       if(gEmulRotateMode != 0) //EMU

       {

           Wg = -(PI*emu_rpm/30.0);

       }

#else

       if(gEmulRotateSpeed > 0)

 // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��������

       {

           Wg = -(PI*gEmulRotateSpeed/30.0);

       }

#endif

       else // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ������

       {

           Wg = -W.Z;//rad/c

           Wg -= Wg_offset;

       }

       #define SENSOR_SAMPLE_RATE_HZ 800.0f

       Wg_1000 = Wg / SENSOR_SAMPLE_RATE_HZ; ///rad per 1 sample (T=1.25ms)

       G_modul = modul(G); M_modul = modul(M); W_modul = Wg;


       static uint16_t i_mld = 0;

       static uint16_t prev_mld_size = 0;

       static float mld_sum_m = 0.0f, mld_sum_g = 0.0f, mld_sum_w = 0.0f;


       if (MLD_WINDOW_SIZE > 64) MLD_WINDOW_SIZE = 64;

       if (MLD_WINDOW_SIZE < 1) MLD_WINDOW_SIZE = 1;

       if ((uint16_t)MLD_WINDOW_SIZE != prev_mld_size) {

           prev_mld_size = (uint16_t)MLD_WINDOW_SIZE;

           i_mld = 0;

           mld_sum_m = 0.0f; mld_sum_g = 0.0f; mld_sum_w = 0.0f;

           for (int i = 0; i < MLD_WINDOW_SIZE; i++) {

               m_modul_buff[i] = M_modul;

               g_modul_buff[i] = G_modul;

               w_modul_buff[i] = W_modul;

               mld_sum_m += M_modul;

               mld_sum_g += G_modul;

               mld_sum_w += W_modul;

           }

       }



       // Subtract oldest sample from running sum

       mld_sum_m -= m_modul_buff[i_mld];

       mld_sum_g -= g_modul_buff[i_mld];

       mld_sum_w -= w_modul_buff[i_mld];



       // Store new sample in ring buffer O(1)

       m_modul_buff[i_mld] = M_modul;

       g_modul_buff[i_mld] = G_modul;

       w_modul_buff[i_mld] = W_modul;



       // Add new sample to running sum

       mld_sum_m += M_modul;

       mld_sum_g += G_modul;

       mld_sum_w += W_modul;



       if (++i_mld >= (uint16_t)MLD_WINDOW_SIZE) {

           i_mld = 0;

           // Periodic re-sync to eliminate float epsilon accumulation

           mld_sum_m = 0.0f; mld_sum_g = 0.0f; mld_sum_w = 0.0f;

           for (int i = 0; i < MLD_WINDOW_SIZE; i++) {

               mld_sum_m += m_modul_buff[i];

               mld_sum_g += g_modul_buff[i];

               mld_sum_w += w_modul_buff[i];

           }

       }



       float inv_mld = 1.0f / (float)MLD_WINDOW_SIZE;

       float aver_modul_m = mld_sum_m * inv_mld;

       float aver_modul_g = mld_sum_g * inv_mld;

       float aver_modul_w = mld_sum_w * inv_mld;



       // Mean absolute deviation

       float summ_modul_m = 0.0f, summ_modul_g = 0.0f, summ_modul_w = 0.0f;

       for (int i = 0; i < MLD_WINDOW_SIZE; i++) {

           summ_modul_m += fabsf(m_modul_buff[i] - aver_modul_m);

           summ_modul_g += fabsf(g_modul_buff[i] - aver_modul_g);

           summ_modul_w += fabsf(w_modul_buff[i] - aver_modul_w);

       }

       slo_modul_m = summ_modul_m * inv_mld;

       slo_modul_g = summ_modul_g * inv_mld;

       slo_modul_w = summ_modul_w * inv_mld;



       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��������� ��� ��� �������� ��������

       if(slo_modul_g < MOVEMENT_CMP_VALUE){

           no_mov_delay_tim++;

       }

       else{

           no_mov_delay_tim = 0;

           bIsMoving = true;

       }



       if(no_mov_delay_tim > 1000){

           no_mov_delay_tim = 0;

           bIsMoving = false;

       }



#ifdef EMU_ROTATION_PROFILE

       if(gEmulRotateMode != 0)//

#else

       if(gEmulRotateSpeed > 0)//

#endif

       if(1)// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��������

           bIsMoving = true;



       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��������� ����

       angle_aps = atan2f(G.Y, G.X);

       angle_aps_m = atan2f(M.Y, M.X);



       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: �� �������

       if(!bIsMoving && (GetNow() > NextCorrTime))

       {

           //GPIO_writePin(led3, 0); //dbg

           NextCorrTime = GetNow() + CORRECTION_TIME;

           G_M_angle = angle_aps_m - angle_aps;//определяем разницу между магнитым и гравитационным апсидальными углами

           if(fabsf(W.Z) < 0.1f)

               //Wg_offset = W.Z;// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ���������� �������� ���� ���������

               Wg_offset = aver_modul_w;

       }

       else

       {

           //GPIO_writePin(led3, 1); //dbg

       }



#ifdef EMU_ROTATION_PROFILE

       if(gEmulRotateMode == 1) //табличный профиль: один вызов ISR = один квант 1.25 мс

       {

         //rpm_x100 * PI / 2400000 = rpm*PI/(30*800) рад за квант

         gEmuAccMs += 1;

         MTF = MTF-(((float)EmuProfileStepQuantum()*PI)/2400000.0f);

       }

       else if(gEmulRotateMode == 2) //ROTATE: константная скорость по реальному времени

       {

         MTF = MTF-((emu_rpm*PI*emu_dt_ms)/30000.0f);

       }

#else

       if(gEmulRotateSpeed > 0) //todo: ROTATE

       {

         MTF = MTF-((gEmulRotateSpeed*PI)/(30.0*SENSOR_SAMPLE_RATE_HZ));

       }

#endif

       else

       {

           MTF = angle_aps_m - G_M_angle;

       }

       while(MTF > PI) MTF -= 2*PI;

       while(MTF <= -PI)  MTF += 2*PI;



       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: �������� ����

       angle_zen = atan2f(sqrtf(G.X*G.X + G.Y * G.Y), G.Z);

       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ���� ���������� �� ��������� ��������� 6 ��������

       if (fabsf(angle_zen) >= 0.1f)//rad

           angle_azm = (float)PI - atan2f((M.Y*G.X - M.X*G.Y)*G_modul, (M.X*G.X*G.Z + M.Y*G.Y*G.Z - M.Z*G.X*G.X - M.Z*G.Y*G.Y)); //pi-

       // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ���� �����������, �� ������ ������� � ����������� ���������

       else angle_azm = angle_aps_m;



       angle_aps_deg =   (angle_aps*57.296);

       angle_aps_m_deg = (angle_aps_m*57.296);

       angle_zen_deg =   (angle_zen*57.296);

       angle_azm_deg =   (angle_azm*57.296);

       MTF_deg = (MTF*57.296); //-180...180

       if(MTF_deg < 0)

       {

           MTF_deg = MTF_deg + 360.0; //0...360

       }

       //gSectorIdx = (uint16_t)(MTF_deg/22.5); //в каком секторе находимся




//Аппроксимирует предыдущие К точек скорректированного MTF (MTF_C) AX2+BX+C

//и выдает прогноз для текущей точки. К вычисляется таким образом, чтобы

//в массиве[K] приблизительно одинаковое угловое изменение dFi rad

//(примем dFi = history_angle = 22 град = PI / 8), независимо от скорости вращения.

//Для этого находим уговую скорость omega в радианах на tick(у нас 1 мс).

//К определяется как целая часть модуля отношения dFi/omega. Если К превышает

//размер буфера (при omega < PI / 8*128 или < ~ 0.175 град/мс) то К принимаем =

//размеру буфера.

//Угловая скорость на оси Z прибора предполагается в пределах 30-180 об/мин,

//или 180-1080 град/с, или PI - 6*PI rad/c, или ~ 0.0031416-0,0188496 rad/tick

//для этого диапазона скоростей К будет лежать в пределах 128 - 22.



    // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ������������ ����� �� �������

    for (int i = 0; i < N-1; i++) {

        MTF_buff[i] = MTF_buff[i + 1];//??? откуда получаем MTF[N-1] MTF_C[N-2]

    }

    // если перескакивает через +_ PI смещяем весь буфер на 2PI

    if (MTF_buff[N - 1] -  MTF < - PI) {

        for (int i = 0; i < N - 1; i++) {

           MTF_buff[i] += 2 * PI;

        }

    }

    //пишем в хвост буфера текущий MTF_C

    MTF_buff[N-1] = MTF;



    //находим К

    omega = (MTF_buff[N-5] - MTF_buff[N-1]) / 4;

    //K = (int)fabs(history_angle / omega);

    K = (int)fabsf(history_angle / Wg_1000);//rad per 1mc

    MA_delay = Wg_1000*MA_WINDOW_SIZE/4.0; //rad угловая задержка на скользящем среднем зависит от скорости

    if (K < 1)K = 1;

    if (K > N)K = N-1;

    // подставляем хвост массива размера К в функцию для прогноза

    prediction = predict(abc, &MTF_buff[N-K-1], S_x[K], K);

 ///// ТРЕБУЕТСЯ КОММЕНТАРИЙ: ����� ��������� ��������� //////////////////////////////////////////////////////////////////////////////////////////////





    // ТРЕБУЕТСЯ КОММЕНТАРИЙ: ��������� ���������� � ����������������� ���� � ��������� � ����� K_predict

    // ТРЕБУЕТСЯ КОММЕНТАРИЙ: � �������� ������� ���������� �� �������

    // автовыбор K_predict по APS_DELTA удалён (старый алгоритм):
    // K_predict всегда берётся из файла метрологии
    MTF_m_p = (MTF*(1 - K_predict) + K_predict * prediction);

       // секторная APS-машина старого алгоритма удалена (apsMMode нигде не активировалась)

    if(i_filter < (MA_WINDOW_SIZE-1))

      i_filter++;

    else i_filter = 0;

    wc.schedQuanta++; //квант расписания циклограммы: 1 тик ISR = 1.25 мс



   //===============================================

    DINT;

    IER = tempIER;

    HWREGH(PIECTRL_BASE + PIE_O_IER1) = tempPIEIER;

   //===============================================

   Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1); //

}


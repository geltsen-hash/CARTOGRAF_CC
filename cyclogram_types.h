/*
 * cyclogram_types.h
 *
 *  Created for: kg_controller
 *  Description: States, modes and timing structures for geophysical cyclogram
 */

#ifndef CYCLOGRAM_TYPES_H_
#define CYCLOGRAM_TYPES_H_

#include <stdint.h>
#include <stdbool.h>

#define MAX_CYCLE_TIME_MS 1600
#define N_DIR_TX    5 // все 5 передатчиков излучают в каждой серии
#define TX_SLOT_QUANTA 5 /* TX slot: 5 quanta x 1.25 ms = 6.25 ms */ // длительность излучения одного Tx, таймерных единиц (1 ед.=1 мс)
#define CYCLE_OVERHEAD_QUANTA 320
#define CYCLE_NON_RAW_OVERHEAD_QUANTA 200
#define CYCLE_NON_RAW_ACTIVE_QUANTA (MAX_CYCLE_TIME_MS - CYCLE_NON_RAW_OVERHEAD_QUANTA)
#define MIN_SECTOR_GAP_QUANTA 0
#define MAX_SECTOR_MEASUREMENTS 48
#define CYCLE_ACTIVE_QUANTA (MAX_CYCLE_TIME_MS - CYCLE_OVERHEAD_QUANTA)
#define CYCLE_ACTIVE_MS ((CYCLE_ACTIVE_QUANTA * 5U) / 4U) // активная часть в мс (квант 1.25 мс): аварийный предел излучения

#if TX_SLOT_QUANTA == 0 || N_DIR_TX == 0
#error Invalid transmitter slot configuration
#elif CYCLE_OVERHEAD_QUANTA + TX_SLOT_QUANTA >= MAX_CYCLE_TIME_MS
#error Cyclogram has no active measurement budget
#elif (CYCLE_ACTIVE_QUANTA - TX_SLOT_QUANTA) / (N_DIR_TX * TX_SLOT_QUANTA + MIN_SECTOR_GAP_QUANTA) < 16
#error Cyclogram cannot fit 16 sector measurements
#elif CYCLE_NON_RAW_OVERHEAD_QUANTA + TX_SLOT_QUANTA >= MAX_CYCLE_TIME_MS
#error Non-RAW cyclogram has no active measurement budget
#elif (CYCLE_NON_RAW_ACTIVE_QUANTA - TX_SLOT_QUANTA) / (N_DIR_TX * TX_SLOT_QUANTA + MIN_SECTOR_GAP_QUANTA) < 16
#error Non-RAW cyclogram cannot fit 16 sector measurements
#endif

#ifdef __cplusplus
constexpr
#endif
static inline uint16_t GetMaxSectorMeasurements(uint16_t active_quanta, uint16_t min_gap_quanta)
{
    uint32_t period = (uint32_t)N_DIR_TX * TX_SLOT_QUANTA + min_gap_quanta;
    uint16_t maximum = active_quanta > TX_SLOT_QUANTA ? (uint16_t)((active_quanta - TX_SLOT_QUANTA) / period) : 0;
    return maximum > MAX_SECTOR_MEASUREMENTS ? MAX_SECTOR_MEASUREMENTS : maximum;
}

#ifndef CYCLOGRAM_TIMING_ONLY

typedef enum
{
    STATE_IDLE,
    STATE_NORMAL, //нормальный рабочий
    STATE_NOT_CALIBRATED //режим bluetooth
} TSTATE;

typedef enum E_DMC_SUBSTATES { // DMC = Direct Measurements Cycle
    DMCSS_WaitForRequest = 0x0000, // ожидаем команду начала от платы
    DMCSS_SilentTxState = 0x0001, // излучаем паузу переднего фронта, ждем ее отсчета
    DMCSS_IntermedialState = 0x0002, // излучаем следующий сектор, ждем ее отсчета
    DMCSS_PreparingData = 0x0003, // ждем время на подготовку данных по всему циклу
    DMCSS_GettingData = 0x0004, // забираем данные от приемников Rx
    DMCSS_Perform2ndCycle = 0x0005, //для повторного 2 сезона в автоматическом режиме
    DMCSS_DONE = 0x0006 //завершено
} EDMCSubStates;

typedef enum TFREQ_MODE
{
    FMODE_400_ONLY = 1,
    FMODE_2000_ONLY = 2,
    FMODE_BOTH = 3,
    FMODE_ERROR = 0
} FMode;

#define SECTORS_COUNT 16
#define RX_PREPARETIME_US 10000 // МНК DIRECT_RX (TMU) при N=48 = 5.8 мс + запас

//================== Взаимное расположение (ось z - ось прибора, точка отсчета z=0) ==================
// Каноническое описание: <корень репозитория>/геометрия картографа.txt
//  Rzx1(-1.440) Tzz3(-1.200) Tzz1(-0.480) Tzz5(+0.180) Tzz2(+0.840) Tzz4(+1.560) Rzx2(+1.800)
//  Rzz1(-0.120) / Rzz2(+0.120) - ненаправленные приемники zz-компоненты (CAN rx1 / rx2)
//  Tzz1..Tzz5 - осевые диполи (момент вдоль z), возможен наклон - паразитная x-составляющая.
//  Rzx1/Rzx2 - наклонные антенны, момент в плоскости XZ, угол наклона неизвестен
//  (находится калибровкой над металлической поверхностью, 5 высот).
//  Кто на кого работает:
//   Rzx1 <- Tzz1, Tzz2, Tzz4, Tzz5   (Tzz3 слишком близко: 0.240 м)
//   Rzx2 <- Tzz1, Tzz2, Tzz3, Tzz5   (Tzz4 слишком близко: 0.240 м)
//   Rzz  <- Tzz1, Tzz2, Tzz3, Tzz4   (Tzz5 не участвует: 0.06 м до Rzz2)
// Слоты 0..3 в direct_RX / RAW_DATA.R_zx[] заполняются по DirRx_TxMap (cyclogram.c).
// undirect_RX: Rzz1[0..3]/Rzz2[0..3] - комплексные замеры по Tzz1..Tzz4 (один сектор).
// Геосигнал S = conj((Vzz - Vzx)/(Vzz + Vzx)); прибор симметричен для направленных измерений.
// --- Расстояния Tx -> Rx по оси z, м (модуль разности координат) ---
//        Tzz1(-0.480)  Tzz2(+0.840)  Tzz3(-1.200)  Tzz4(+1.560)  Tzz5(+0.180)
// Rzx1:    0.960         2.280         0.240!        3.000         1.620
// Rzx2:    2.280         0.960         3.000         0.240!        1.620
// Rzz1:    0.360         0.960         1.080         1.680         0.300!
// Rzz2:    0.600         0.720         1.320         1.440         0.060!
//  (!) - пара исключена из измерений
// TURN_PRESETS удалена: расписание по оборотам и индивидуальные времена TX
// относятся к старому алгоритму; порядок рассылок зафиксирован (все 5 TX в серии).

#ifdef OLD_ALGORITHM
struct SET_OF_PRESETS
{
    uint16_t Signature; // 0x5AA5
    uint16_t DebugSession;
    uint64_t DateTime;
    // TBTIndex и MinRotSpeed удалены: MinRotSpeed переехал в METROLOGY_CARTOGRAPH
};
#endif

struct TOneWorkCycle
{
    uint32_t Tx_undirect[6]; // порядок рассылок только для TYPE_LWD_4TX

    bool isDirectCycle;
    uint16_t currFreq;
    uint16_t inclinoSector;
    uint16_t indexTxByTurn;
    uint16_t sectorCounter;
    volatile uint16_t timeUnitCounter;
    uint16_t allTimeUnits;
    volatile uint32_t cycleStartTime_ms;
    uint16_t currTx;
    uint16_t prepareDataTimeMcsCounter;
    bool bTxActive;
    bool bFinishFlag;
    uint16_t burstCounter; //FLOATING: номер текущей серии T1..T5 внутри кванта

    volatile uint16_t schedQuanta;   /* sensor ISR quantum counter, 1 tick = 1.25 ms */
    uint16_t lastSchedQuanta;        /* last value consumed by WorkCyclogram */

    EDMCSubStates currSubState;
    FMode freqMode;
    uint16_t delay2ndCycle;
    uint32_t rxPrepT0; // TIMER_US timestamp at DMCSS_PreparingData entry
};

#define CYCLE_TIMING_SAMPLES 32
struct CycleTiming
{
    uint32_t seq, frame, freq, mode, series, bytes;
    uint32_t start, finish, can_begin, can_end, ready, request;
    uint32_t uart_begin, queued, uart_end, diag, flags;
};
extern struct CycleTiming gCycleTiming;
extern struct CycleTiming gCycleTimingLog[CYCLE_TIMING_SAMPLES];
extern uint32_t gCycleTimingSeq;
extern volatile uint32_t gCycleRequestUs;
void CycleTimingPollUart(void);

enum
{
    CAN_ERROR_NOERROR,
    CAN_ERROR_TX_FAILED,
    CAN_ERROR_RX_DATA_TIMEOUT,
    CAN_ERROR_CRC
};

#endif

#endif /* CYCLOGRAM_TYPES_H_ */

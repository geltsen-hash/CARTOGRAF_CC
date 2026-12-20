/*
 * sensor_types.h
 *
 *  Created for: kg_controller
 *  Description: Data types for sensors, calibration matrices, vectors and inclinometry
 */

#ifndef SENSOR_TYPES_H_
#define SENSOR_TYPES_H_

#include <stdint.h>
#include <stdbool.h>

struct Vec
{
    float X;
    float Y;
    float Z;
};

struct MATRIX_3_3
{
    float XX; float YX; float ZX;
    float XY; float YY; float ZY;
    float XZ; float YZ; float ZZ;
};

struct Cal
{
    struct Vec offset;
    struct MATRIX_3_3 sens;
};

struct TGMW
{
    struct Vec G;
    struct Vec M;
    struct Vec W;
};

struct Inclinometer
{
    float Azm;
    float Zen;
    float Aps;
};

// FLOATING: параметры старого секторного алгоритма удалены
// (auto_delta, INTERRUPT_BY_ANGLE_PATH, W_MAX, APS_DELTA, K_delta).
// K_predict задаётся в файле метрологии и используется как есть
// (автовыбор по APS_DELTA удалён). Размер структуры прежний (48 байт).
struct INC_SET
{
    uint32_t MA_WINDOW_SIZE; //32
    uint32_t MLD_WINDOW_SIZE; //32
    uint32_t N; //128
    uint32_t K; //128
    float W_MIN; //3.14
    float K_predict; //0.5
    float history_angle; //(20*PI)/180
    uint32_t reserved[5]; // на месте удалённых auto_delta, INTERRUPT_BY_ANGLE_PATH, W_MAX, APS_DELTA, K_delta
};

// enum apsMeasState удалён вместе с мёртвой APS-машиной старого алгоритма

#endif /* SENSOR_TYPES_H_ */

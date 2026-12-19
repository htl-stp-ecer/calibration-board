#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Report-Intervall für Accel, Gyro und Game Rotation Vector: 100 Hz. */
#define BNO08X_REPORT_INTERVAL_US 10000u

typedef enum {
    BNO08X_OK = 0,
    BNO08X_ERR_IO = -1,
    BNO08X_ERR_TIMEOUT = -2,
    BNO08X_ERR_PROTO = -3,
} bno08x_status_t;

/* accuracy: 0 = unreliable, 1 = low, 2 = medium, 3 = high (SH-2 Status). */
typedef struct {
    float   ax_g, ay_g, az_g;
    float   gx_dps, gy_dps, gz_dps;
    uint8_t accel_accuracy;
    uint8_t gyro_accuracy;
} bno08x_imu_t;

typedef struct {
    float   w, x, y, z;
    uint8_t accuracy;
} bno08x_quat_t;

typedef struct {
    int8_t   stage;         /* g_bno_stage: 30 = läuft, negativ = Fehlerstelle */
    bool     int_asserted;
    uint32_t samples;
    uint32_t int_edges;
    uint32_t packets;
    uint16_t int_ms;        /* Reset → INT low in ms, 0 = kam nie */
    uint16_t resets;
    uint8_t  first_read[4]; /* erste SPI-Bytes, zur Verdrahtungs-Diagnose */
} bno08x_diag_t;

/* Resettet den Chip, aktiviert die Reports und wartet auf das erste Sample.
 * Blockiert im Fehlerfall bis zu ~2 s, hängt aber nie. */
bno08x_status_t bno08x_init(void);

/* Holt anstehende Pakete ab — in jeder Loop-Iteration aufrufen. */
void bno08x_service(void);

/* true + Daten, wenn seit dem letzten Aufruf ein neues Sample ankam. */
bool bno08x_read_imu(bno08x_imu_t *out);
bool bno08x_read_quat(bno08x_quat_t *out);

void bno08x_get_diag(bno08x_diag_t *out);

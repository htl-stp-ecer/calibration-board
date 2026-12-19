#include <stdio.h>
#include <string.h>

#include "main.h"
#include "stm32f7xx_hal.h"

#include "module.h"
#include "bno08x.h"
#include "framing.h"

/* BNO-Modul: schickt jedes Sample (100 Hz) als binäres Frame über USB-CDC,
 * mit derselben Skalierung wie das ICM-Frame.
 *   USER_LED konstant an  → BNO liefert Daten
 *   USER_LED blinkt       → BNO antwortet nicht
 *
 * Ein init() blockiert im Fehlerfall bis zu ~2 s.  Deshalb laufen die
 * Versuche im setup() (vor dem ICM) und im Betrieb nur begrenzt oft — sonst
 * würde ein defekter BNO den ICM-Stream und dessen Fusion dauernd anhalten. */
#define BNO_BOOT_ATTEMPTS    3u
#define BNO_MAX_REINITS      3u
#define BNO_SILENCE_MS       1000u
#define BNO_STATUS_PERIOD_MS 1000u
#define BNO_BLINK_MS         500u

#define GYRO_LSB_PER_DPS  16.384f
#define ACCEL_LSB_PER_G   8192.0f

static bno08x_status_t s_status = BNO08X_ERR_IO;
static uint8_t  s_attempts;
static uint8_t  s_reinits;
static uint32_t s_last_sample_tick;
static uint32_t s_last_status_tick;

volatile uint32_t g_bno_dropped_frames = 0;

static void try_init(void)
{
    s_attempts++;
    s_status = bno08x_init();
    s_last_sample_tick = HAL_GetTick();

    bno08x_diag_t d;
    bno08x_get_diag(&d);
    printf("[bno] init attempt %u -> %d (stage=%d, int after %u ms)\r\n",
           (unsigned)s_attempts, (int)s_status, (int)d.stage, (unsigned)d.int_ms);
}

static int16_t to_i16(float v)
{
    if (v >  32767.0f) return  32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

static void send_imu(const bno08x_imu_t *s)
{
    const int16_t raw[6] = {
        to_i16(s->ax_g   * ACCEL_LSB_PER_G),
        to_i16(s->ay_g   * ACCEL_LSB_PER_G),
        to_i16(s->az_g   * ACCEL_LSB_PER_G),
        to_i16(s->gx_dps * GYRO_LSB_PER_DPS),
        to_i16(s->gy_dps * GYRO_LSB_PER_DPS),
        to_i16(s->gz_dps * GYRO_LSB_PER_DPS),
    };
    uint8_t p[FRAME_PAYLOAD_BNO];
    memcpy(&p[0], raw, sizeof(raw));
    p[12] = s->accel_accuracy;
    p[13] = s->gyro_accuracy;
    if (!frame_send(FRAME_TYPE_BNO, p, FRAME_PAYLOAD_BNO)) g_bno_dropped_frames++;
}

static void send_quat(const bno08x_quat_t *q)
{
    uint8_t p[FRAME_PAYLOAD_BNO_ORIENTATION];
    memcpy(&p[0],  &q->w, 4);
    memcpy(&p[4],  &q->x, 4);
    memcpy(&p[8],  &q->y, 4);
    memcpy(&p[12], &q->z, 4);
    p[16] = q->accuracy;
    if (!frame_send(FRAME_TYPE_BNO_ORIENTATION, p, FRAME_PAYLOAD_BNO_ORIENTATION)) {
        g_bno_dropped_frames++;
    }
}

static void send_status(void)
{
    bno08x_diag_t d;
    bno08x_get_diag(&d);

    uint8_t p[FRAME_PAYLOAD_BNO_STATUS];
    p[0] = (uint8_t)(int8_t)s_status;
    p[1] = (uint8_t)d.stage;
    p[2] = s_attempts;
    p[3] = d.int_asserted ? 1u : 0u;
    memcpy(&p[4],  &d.samples,   4);
    memcpy(&p[8],  &d.int_edges, 4);
    memcpy(&p[12], &d.packets,   4);
    memcpy(&p[16], &d.int_ms,    2);
    memcpy(&p[18], &d.resets,    2);
    memcpy(&p[20], d.first_read, 4);
    (void)frame_send(FRAME_TYPE_BNO_STATUS, p, FRAME_PAYLOAD_BNO_STATUS);
}

static void bno_setup(void)
{
    HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin, GPIO_PIN_RESET);
    for (unsigned i = 0; i < BNO_BOOT_ATTEMPTS && s_status != BNO08X_OK; i++) {
        try_init();
    }
}

static void bno_loop(void)
{
    const uint32_t now = HAL_GetTick();

    if (s_status == BNO08X_OK) {
        bno08x_imu_t  imu;
        bno08x_quat_t quat;
        bno08x_service();
        if (bno08x_read_imu(&imu)) {
            s_last_sample_tick = now;
            send_imu(&imu);
        }
        if (bno08x_read_quat(&quat)) send_quat(&quat);

        if ((now - s_last_sample_tick) > BNO_SILENCE_MS) {
            printf("[bno] no samples for %u ms\r\n", (unsigned)BNO_SILENCE_MS);
            if (s_reinits < BNO_MAX_REINITS) {
                s_reinits++;
                try_init();
            } else {
                s_status = BNO08X_ERR_TIMEOUT;
            }
        }
    }

    const bool led = (s_status == BNO08X_OK) || ((now / BNO_BLINK_MS) & 1u);
    HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin,
                      led ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if ((now - s_last_status_tick) >= BNO_STATUS_PERIOD_MS) {
        s_last_status_tick = now;
        send_status();
    }
}

const module_t bno_module = {
    .name    = "bno",
    .setup   = bno_setup,
    .loop    = bno_loop,
    .enabled = true,
};

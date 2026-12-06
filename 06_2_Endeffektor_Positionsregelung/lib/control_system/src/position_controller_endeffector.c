/**
 * @file position_controller_endeffector.c
 * @brief Positionsregelung des TCP im globalen Koordinatensystem.
 */

#include "position_controller_endeffector.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <math.h>
#include <stddef.h>

static position_controller_endeffector_config_t cfg = {0};

static SemaphoreHandle_t target_mutex = NULL;
static float target[2] = {0.0f, 0.0f};
static bool target_reached = true;
static bool target_aborted = false;

esp_err_t position_controller_endeffector_init(
    const position_controller_endeffector_config_t *config)
{
    if (config == NULL ||
        !isfinite(config->kp) ||
        !isfinite(config->position_tolerance) ||
        !isfinite(config->max_tcp_velocity) ||
        config->kp <= 0.0f ||
        config->position_tolerance <= 0.0f ||
        config->max_tcp_velocity <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (target_mutex == NULL)
    {
        target_mutex = xSemaphoreCreateMutex();

        if (target_mutex == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(target_mutex, portMAX_DELAY);

    cfg = *config;
    target[0] = 0.0f;
    target[1] = 0.0f;
    target_reached = true;
    target_aborted = false;

    xSemaphoreGive(target_mutex);

    return ESP_OK;
}

bool position_controller_endeffector_set_target(
    const float p_d[2])
{
    if (target_mutex == NULL ||
        p_d == NULL ||
        !isfinite(p_d[0]) ||
        !isfinite(p_d[1]))
    {
        return false;
    }

    xSemaphoreTake(target_mutex, portMAX_DELAY);

    target[0] = p_d[0];
    target[1] = p_d[1];
    target_reached = false;
    target_aborted = false;

    xSemaphoreGive(target_mutex);

    return true;
}

bool position_controller_endeffector_is_target_reached(void)
{
    if (target_mutex == NULL)
    {
        return false;
    }

    xSemaphoreTake(target_mutex, portMAX_DELAY);
    const bool reached = target_reached;
    xSemaphoreGive(target_mutex);

    return reached;
}

void position_controller_endeffector_abort(void)
{
    if (target_mutex == NULL)
    {
        return;
    }

    xSemaphoreTake(target_mutex, portMAX_DELAY);
    target_aborted = true;
    xSemaphoreGive(target_mutex);
}

void position_controller_endeffector_run(
    const float p[2],
    float pd_d[2])
{
    if (pd_d == NULL)
    {
        return;
    }

    // Ohne aktiven Auftrag keine Bewegung vorgeben.
    pd_d[0] = 0.0f;
    pd_d[1] = 0.0f;

    if (target_mutex == NULL ||
        p == NULL ||
        !isfinite(p[0]) ||
        !isfinite(p[1]))
    {
        return;
    }

    xSemaphoreTake(target_mutex, portMAX_DELAY);

    if (target_reached || target_aborted)
    {
        xSemaphoreGive(target_mutex);
        return;
    }

    // Positionsfehler im globalen Koordinatensystem.
    const float ex = target[0] - p[0];
    const float ey = target[1] - p[1];
    const float distance = hypotf(ex, ey);

    if (distance <= cfg.position_tolerance)
    {
        target_reached = true;
        xSemaphoreGive(target_mutex);
        return;
    }

    // P-Regler: TCP-Sollgeschwindigkeit aus Positionsfehler.
    const float speed = fminf(
        cfg.kp * distance,
        cfg.max_tcp_velocity);

    // Betrag begrenzen, Richtung zum Ziel beibehalten.
    pd_d[0] = speed * (ex / distance);
    pd_d[1] = speed * (ey / distance);

    xSemaphoreGive(target_mutex);
}
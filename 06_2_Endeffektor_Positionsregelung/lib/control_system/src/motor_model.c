/**
 * @file motor_model.c
 * @brief Motor model implementation file.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "motor_model.h"
#include "common_math.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static motor_model_config_t cfg = {0}; /**< Configuration for the motor model */

static float *q_prev = NULL; /**< Pointer to the previous joint position for velocity calculation */

static bool has_previous_position = false;

esp_err_t motor_model_init(const motor_model_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.params == NULL ||
        cfg.nr_of_motors <= 0)
    {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0; i < cfg.nr_of_motors; i++)
    {
        if (cfg.params[i].transmission_ratio <= 0.0f ||
            cfg.params[i].armature_resistance <= 0.0f ||
            cfg.params[i].motor_constant <= 0.0f ||
            cfg.params[i].max_torque_intermittent <= 0.0f ||
            cfg.params[i].max_velocity <= 0.0f)
        {
            return ESP_FAIL;
        }
    }

    // Allocate memory for the previous joint positions based on the number of motors
    q_prev = malloc(sizeof(float) * cfg.nr_of_motors);
    if (q_prev == NULL)
    {
        return ESP_FAIL;
    }

    // Initialize the previous joint positions to zero
    memset(q_prev, 0, sizeof(float) * cfg.nr_of_motors);
    has_previous_position = false;

    return ESP_OK;
}

void motor_model_cleanup(void)
{
    if (q_prev != NULL)
    {
        free(q_prev);
        q_prev = NULL;
    }
}

void motor_model_calc_q(const float *shaft_angles, float *q)
{
    for (uint8_t motor = 0; motor < cfg.nr_of_motors; motor++)
    {
        const motor_model_params_t *params = &cfg.params[motor];
        const float direction = params->invert_direction ? -1.0f : 1.0f;

        q[motor] = direction * shaft_angles[motor]
                 / params->transmission_ratio;
    }
}

void motor_model_calc_qd(const float *q, float *qd)
{
    for (uint8_t motor = 0; motor < cfg.nr_of_motors; motor++)
    {
        if (has_previous_position)
        {
            qd[motor] = (q[motor] - q_prev[motor]) / cfg.dt;
        }
        else
        {
            qd[motor] = 0.0f;
        }

        q_prev[motor] = q[motor];
    }

    has_previous_position = true;
}

void motor_model_calc_voltage(const float *Q, const float *qd, float *U)
{
    for (uint8_t motor = 0; motor < cfg.nr_of_motors; motor++)
    {
        const motor_model_params_t *params = &cfg.params[motor];
        const float ratio = params->transmission_ratio;

        // Raddrehmoment und Radgeschwindigkeit auf die Motorwelle umrechnen
        float torque = Q[motor] / ratio;
        float omega = qd[motor] * ratio;

        // Beide Groessen in positiver und negativer Richtung begrenzen
        const float torque_max = params->max_torque_intermittent;
        const float omega_max = params->max_velocity;
        torque = fmaxf(-torque_max, fminf(torque, torque_max));
        omega = fmaxf(-omega_max, fminf(omega, omega_max));

        // Strom und Spannung berechnen
        const float current = torque / params->motor_constant;
        const float voltage = params->armature_resistance * current
                            + params->motor_constant * omega;

        // Spannung in die Vorzeichenkonvention des Motors umrechnen
        U[motor] = params->invert_direction ? -voltage : voltage;
    }
}

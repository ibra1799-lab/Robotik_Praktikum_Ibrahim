/**
 * @file kinematics.c
 * @brief Kinematics implementation for the robot system.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "kinematics.h"
#include "common_math.h"
#include <math.h>

static kinematics_config_t cfg = {0}; /**< Configuration for the kinematics module */

esp_err_t kinematics_init(const kinematics_config_t *config)
{
    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    // Validate the configuration parameters
    if (cfg.dt <= 0.0f ||
        cfg.wheel_distance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

void kinematics_calc_fw_kin_odom(const float qd[2],
                                 float xi[3],
                                 float xid[3])
{
    // Gemessener Radradius: 80 mm Durchmesser / 2
    const float wheel_radius = 0.040f;

    // Radwinkelgeschwindigkeiten [rad/s] in Fahrgeschwindigkeiten umrechnen
    const float v = 0.5f * wheel_radius * (qd[0] + qd[1]);
    const float omega =
        wheel_radius * (qd[1] - qd[0]) / cfg.wheel_distance;

    // Geschwindigkeit im globalen Koordinatensystem
    const float phi = xi[2];
    xid[0] = v * cosf(phi);
    xid[1] = v * sinf(phi);
    xid[2] = omega;

    // Odometrie: Position und Orientierung integrieren
    xi[0] += xid[0] * cfg.dt;
    xi[1] += xid[1] * cfg.dt;
    xi[2] += xid[2] * cfg.dt;
}

void kinematics_calc_inv_kin(const float xid_d[3], float qd_d[2])
{
    const float wheel_radius = 0.040f;

    const float v = xid_d[0];
    const float omega = xid_d[2];

    // Sollgeschwindigkeiten der Räder [rad/s]
    qd_d[0] = (v - 0.5f * cfg.wheel_distance * omega) / wheel_radius;
    qd_d[1] = (v + 0.5f * cfg.wheel_distance * omega) / wheel_radius;
}

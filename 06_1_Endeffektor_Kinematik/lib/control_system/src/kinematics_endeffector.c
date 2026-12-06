/**
 * @file kinematics_endeffector.c
 * @brief Kinematik eines TCP vor der Radachse.
 */

#include "kinematics_endeffector.h"
#include <math.h>
#include <stddef.h>

static kinematics_endeffector_config_t cfg = {0};

esp_err_t kinematics_endeffector_init(
    const kinematics_endeffector_config_t *config)
{
    if (config == NULL ||
        !isfinite(config->tcp_distance) ||
        config->tcp_distance <= 0.0f)
    {
        return ESP_ERR_INVALID_ARG;
    }

    cfg = *config;

    return ESP_OK;
}

void kinematics_endeffector_calc_fw(
    const float xi[3],
    const float xid[3],
    float p[2],
    float pd[2])
{
    const float c = cosf(xi[2]);
    const float s = sinf(xi[2]);
    const float a = cfg.tcp_distance;

    // Globale Position des TCP.
    p[0] = xi[0] + a * c;
    p[1] = xi[1] + a * s;

    // Globale Geschwindigkeit des TCP:
    // Translation der Radachse plus Bewegung durch Rotation.
    pd[0] = xid[0] - a * s * xid[2];
    pd[1] = xid[1] + a * c * xid[2];
}

void kinematics_endeffector_calc_inv(
    const float xi[3],
    const float pd_d[2],
    float xid_d[3])
{
    const float c = cosf(xi[2]);
    const float s = sinf(xi[2]);

    // TCP-Geschwindigkeit vom globalen ins Robotersystem drehen.
    const float vx_tcp = c * pd_d[0] + s * pd_d[1];
    const float vy_tcp = -s * pd_d[0] + c * pd_d[1];

    // Seitliche TCP-Bewegung entsteht durch Drehen des Roboters.
    xid_d[0] = vx_tcp;
    xid_d[1] = 0.0f;
    xid_d[2] = vy_tcp / cfg.tcp_distance;
}
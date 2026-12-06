/**
 * @file kinematics_endeffector.h
 * @brief Kinematik eines TCP vor der Radachse.
 */

#pragma once

#include <esp_err.h>

typedef struct
{
    float tcp_distance; /**< TCP-Abstand vor der Radachse [m] */
} kinematics_endeffector_config_t;

/**
 * @brief Initialisiert die Endeffektorkinematik.
 */
esp_err_t kinematics_endeffector_init(
    const kinematics_endeffector_config_t *config);

/**
 * @brief Berechnet die globale TCP-Position und -Geschwindigkeit.
 *
 * @param xi Roboterpose [x, y, phi] in [m, m, rad].
 * @param xid Globale Robotergeschwindigkeit [vx, vy, omega].
 * @param p TCP-Position [x, y] im globalen System [m].
 * @param pd TCP-Geschwindigkeit [vx, vy] im globalen System [m/s].
 */
void kinematics_endeffector_calc_fw(
    const float xi[3],
    const float xid[3],
    float p[2],
    float pd[2]);

/**
 * @brief Berechnet die Roboterbewegung für eine TCP-Geschwindigkeit.
 *
 * @param xi Aktuelle Roboterpose [x, y, phi].
 * @param pd_d Gewünschte globale TCP-Geschwindigkeit [vx, vy] [m/s].
 * @param xid_d Gewünschte Robotergeschwindigkeit im Roboter-
 *              koordinatensystem [v, 0, omega].
 */
void kinematics_endeffector_calc_inv(
    const float xi[3],
    const float pd_d[2],
    float xid_d[3]);
/**
 * @file position_controller_endeffector.h
 * @brief Positionsregelung des TCP im globalen Koordinatensystem.
 */

#pragma once

#include <esp_err.h>
#include <stdbool.h>

typedef struct
{
    float kp;                 /**< Positionsverstaerkung [1/s] */
    float position_tolerance; /**< Zulaessiger Abstand zum Ziel [m] */
    float max_tcp_velocity;   /**< Maximale TCP-Geschwindigkeit [m/s] */
} position_controller_endeffector_config_t;

/**
 * @brief Initialisiert den TCP-Positionsregler.
 */
esp_err_t position_controller_endeffector_init(
    const position_controller_endeffector_config_t *config);

/**
 * @brief Setzt die globale TCP-Zielposition [x, y] in Metern.
 *
 * Ein neues Ziel hebt einen vorherigen Abbruch auf.
 */
bool position_controller_endeffector_set_target(
    const float p_d[2]);

/**
 * @brief Meldet, ob die Zielposition erreicht wurde.
 */
bool position_controller_endeffector_is_target_reached(void);

/**
 * @brief Bricht den aktuellen Positionsauftrag ab.
 */
void position_controller_endeffector_abort(void);

/**
 * @brief Berechnet die gewuenschte globale TCP-Geschwindigkeit.
 *
 * @param p Aktuelle globale TCP-Position [x, y] [m].
 * @param pd_d Globale TCP-Sollgeschwindigkeit [vx, vy] [m/s].
 */
void position_controller_endeffector_run(
    const float p[2],
    float pd_d[2]);
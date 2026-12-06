/**
 * @file control_system.c
 * @brief Control system implementation.
 * @author Jonas Frei
 * @date 01.09.2026
 * @version 1.0
 */

#include "control_system.h"
#include "safety_system.h"
#include "udp_interface.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <math.h>
#include "encoder_driver.h"
#include "motor_model.h"
#include "pd_controller.h"
#include "pi_controller.h"
#include "kinematics.h"
#include "position_controller_diff_drive.h"
#include "kinematics_endeffector.h"
#include "position_controller_endeffector.h"

static const char *TAG = "Control System"; /**< Tag for logging purposes */

static control_system_config_t cfg = {0}; /**< Configuration for the control system */

static EventGroupHandle_t control_system_event_group = NULL; /**< Event group for control system events */
#define CONTROL_SYSTEM_INITIALIZED_BIT BIT0                  /**< Bit indicating control system is initialized in the event group */

esp_err_t control_system_init(const control_system_config_t *config)
{
    ESP_LOGI(TAG, "Initializing control system...");

    // Create control system event group if it doesn't exist
    if (control_system_event_group == NULL)
    {
        control_system_event_group = xEventGroupCreate();
        if (control_system_event_group == NULL)
        {
            ESP_LOGE(TAG, "Failed to create control system event group");
            return ESP_FAIL;
        }
    }
    else if (xEventGroupGetBits(control_system_event_group) & CONTROL_SYSTEM_INITIALIZED_BIT)
    {
        ESP_LOGW(TAG, "Control system already initialized.");
        return ESP_OK;
    }

    // Store the configuration
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    cfg = *config;

    ESP_ERROR_CHECK(encoder_driver_init(&cfg.encoder_config));
    ESP_ERROR_CHECK(motor_driver_init(&cfg.motor_driver_config));
    ESP_ERROR_CHECK(motor_model_init(&cfg.motor_model_config));
    const kinematics_config_t kinematics_config = {
        .dt = cfg.motor_model_config.dt,
        .wheel_distance = 0.155f,
    };
    ESP_ERROR_CHECK(kinematics_init(&kinematics_config));
    // TCP liegt 20 cm vor der Mitte der Radachse.
    const kinematics_endeffector_config_t tcp_config = {
        .tcp_distance = 0.20f,
    };

    ESP_ERROR_CHECK(kinematics_endeffector_init(&tcp_config));
    // Inverse TCP-Kinematik testen: keine Ausgabe an die Motoren.
    const float xi_test[3] = {0.0f, 0.0f, 0.0f};
    const float pd_test[2] = {0.0f, 0.02f};
    float xid_test[3] = {0.0f, 0.0f, 0.0f};

    kinematics_endeffector_calc_inv(xi_test, pd_test, xid_test);

    ESP_LOGI(TAG,
        "TCP-Test invers: v=%.3f m/s, vy=%.3f m/s, omega=%.3f rad/s",
        (double)xid_test[0],
        (double)xid_test[1],
        (double)xid_test[2]);

    // Ergebnis wieder vorwaerts umrechnen.
    float p_test[2] = {0.0f, 0.0f};
    float pd_check[2] = {0.0f, 0.0f};

    kinematics_endeffector_calc_fw(
        xi_test, xid_test, p_test, pd_check);

    ESP_LOGI(TAG,
        "TCP-Test vorwaerts: vx=%.3f m/s, vy=%.3f m/s",
        (double)pd_check[0],
        (double)pd_check[1]);
    static const float M[4] = {7.41e-5f, 0.0f, 0.0f, 7.41e-5f};
    const pi_controller_config_t controller_config = {
        .dt = cfg.motor_model_config.dt,
        .kp = 86.96f,
        .ki = 3857.88f, .integral_limit = 0.30f,
        .M = M,
        .dim = 2,
    };
    ESP_ERROR_CHECK(pi_controller_init(&controller_config));
    pi_controller_disable_integrator();
    pi_controller_reset_integrator();

        // TCP-Positionsregler initialisieren.
    const position_controller_endeffector_config_t tcp_controller_config = {
        .kp = 0.5f,
        .position_tolerance = 0.01f,
        .max_tcp_velocity = 0.04f,
    };

    ESP_ERROR_CHECK(position_controller_endeffector_init(
        &tcp_controller_config));
    // Set the control system initialized bit in the event group
    xEventGroupSetBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_LOGI(TAG, "Control system initialized.");
    return ESP_OK;
}

void control_system_task(void *arg)
{
    ESP_ERROR_CHECK(safety_system_register_task());
    xEventGroupWaitBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    float shaft_angles[2] = {0};
    float q[2] = {0}, qd[2] = {0};
    float xi[3] = {0}, xid[3] = {0};
    float p_tcp[2] = {0.0f, 0.0f};
    float pd_tcp[2] = {0.0f, 0.0f};
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_sample = last_wake;
    while (!safety_system_is_shutting_down()) {
        encoder_driver_get_angles(shaft_angles);
        float U_cmd[2] = {0.0f, 0.0f};
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);
        kinematics_calc_fw_kin_odom(qd, xi, xid);
        kinematics_endeffector_calc_fw(xi, xid, p_tcp, pd_tcp);
        float Q_cmd[2] = {0.0f, 0.0f};
        float xid_d[3] = {0.0f, 0.0f, 0.0f};
        float qd_d[2] = {0.0f, 0.0f};

        if (safety_system_get_level() == SL_ACTIVE)
        {
            float pd_tcp_d[2] = {0.0f, 0.0f};

            // Globale TCP-Sollgeschwindigkeit berechnen.
            position_controller_endeffector_run(p_tcp, pd_tcp_d);

            if (!position_controller_endeffector_is_target_reached())
            {
                // TCP-Sollgeschwindigkeit in Roboterbewegung umrechnen.
                kinematics_endeffector_calc_inv(
                    xi, pd_tcp_d, xid_d);

                // Roboterbewegung in Radgeschwindigkeiten umrechnen.
                kinematics_calc_inv_kin(xid_d, qd_d);

                pi_controller_enable_integrator();
                pi_controller_calc_Q(qd, qd_d, Q_cmd);
                motor_model_calc_voltage(Q_cmd, qd, U_cmd);
            }
            else
            {
                pi_controller_disable_integrator();
                pi_controller_reset_integrator();
            }
        }
        else
        {
            pi_controller_disable_integrator();
            pi_controller_reset_integrator();
        }
        motor_driver_set_voltage(U_cmd);
        const TickType_t now = xTaskGetTickCount();
        if (now - last_sample >= pdMS_TO_TICKS(100)) {
            last_sample = now;
            udp_interface_add_control_sample(q[0], q[1]);
            udp_interface_add_odometry_sample(xi[0], xi[1], xi[2], xid[0], xid[1], xid[2]);
            ESP_LOGI(TAG, "Odom: x=%.3f y=%.3f phi=%.3f vx=%.3f vy=%.3f omega=%.3f",
                (double)xi[0], (double)xi[1], (double)xi[2], (double)xid[0], (double)xid[1], (double)xid[2]);
            ESP_LOGI(TAG,
                "TCP: x=%.3f m, y=%.3f m, vx=%.3f m/s, vy=%.3f m/s",
                (double)p_tcp[0],
                (double)p_tcp[1],
                (double)pd_tcp[0],
                (double)pd_tcp[1]);
        }
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }
    const float zero[2] = {0};
    motor_driver_set_voltage(zero);
    pi_controller_cleanup();
    motor_model_cleanup();
    xEventGroupClearBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_ERROR_CHECK(safety_system_unregister_task());
    vTaskDelete(NULL);
}

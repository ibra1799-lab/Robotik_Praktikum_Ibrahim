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
    static const float M[4] = {7.41e-5f, 0.0f, 0.0f, 7.41e-5f};
    const pd_controller_config_t controller_config = {
        .dt = cfg.motor_model_config.dt,
        .kp = 3858.0f,
        .kd = 87.0f,
        .M = M,
        .dim = 2,
    };
    ESP_ERROR_CHECK(pd_controller_init(&controller_config));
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
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_sample = last_wake;
    while (!safety_system_is_shutting_down()) {
        encoder_driver_get_angles(shaft_angles);
        float U_cmd[2] = {0.0f, 0.0f};
        motor_model_calc_q(shaft_angles, q);
        motor_model_calc_qd(q, qd);
        float Q_cmd[2] = {0.0f, 0.0f};
        if (safety_system_get_level() == SL_ACTIVE) {
            const float q_desired[2] = {q[1], q[0]};
            pd_controller_calc_Q(q, q_desired, Q_cmd);
            motor_model_calc_voltage(Q_cmd, qd, U_cmd);
        }
        motor_driver_set_voltage(U_cmd);
        const TickType_t now = xTaskGetTickCount();
        if (now - last_sample >= pdMS_TO_TICKS(100)) {
            last_sample = now;
            udp_interface_add_control_sample(q[0], q[1]);
            ESP_LOGI(TAG, "Rad: qA=%.3f qB=%.3f qdA=%.3f qdB=%.3f UA=%.3f UB=%.3f",
                (double)q[0], (double)q[1], (double)qd[0], (double)qd[1], (double)U_cmd[0], (double)U_cmd[1]);
        }
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg.task_period_ms));
    }
    const float zero[2] = {0};
    motor_driver_set_voltage(zero);
    pd_controller_cleanup();
    motor_model_cleanup();
    xEventGroupClearBits(control_system_event_group, CONTROL_SYSTEM_INITIALIZED_BIT);
    ESP_ERROR_CHECK(safety_system_unregister_task());
    vTaskDelete(NULL);
}

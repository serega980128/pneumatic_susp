#include <stdio.h>
#include "esp_bt.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "services/gap/ble_svc_gap.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BLE_MIN";

static int adv_start(void)
{
    struct ble_gap_adv_params p = {0};
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    int rc = ble_gap_adv_start(BLE_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &p, NULL, NULL);
    ESP_LOGI(TAG, "adv_start rc=%d", rc);
    return rc;
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_nimble_init());
    ESP_ERROR_CHECK(esp_nimble_enable(xTaskGetCurrentTaskHandle()));
    ble_svc_gap_device_name_set("BLE_MIN");
    ESP_LOGI(TAG, "NimBLE enabled, starting advertising");
    vTaskDelay(pdMS_TO_TICKS(1000));
    adv_start();
    vTaskDelay(pdMS_TO_TICKS(1000));
    adv_start();
}
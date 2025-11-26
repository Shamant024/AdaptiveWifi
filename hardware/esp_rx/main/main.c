#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"

#define WIFI_SSID "ESP32_CSI_TX"
#define WIFI_PASS "12345678"
#define CSI_RAW_QUEUE_SIZE 10

static const char *TAG = "CSI_RX";
static QueueHandle_t csi_queue;

typedef struct {
    int8_t rssi;
    uint8_t rate;
    uint8_t sig_mode;
    uint8_t mcs;
    uint8_t cwb;
    uint8_t stbc;
    int len;
    int8_t data[384];
} csi_data_t;

static void csi_rx_callback(void *ctx, wifi_csi_info_t *data)
{
    if (!data || !data->buf || data->len == 0) {
        return;
    }

    wifi_csi_info_t *csi_info = data;
    
    csi_data_t csi_packet;
    csi_packet.rssi = csi_info->rx_ctrl.rssi;
    csi_packet.rate = csi_info->rx_ctrl.rate;
    csi_packet.sig_mode = csi_info->rx_ctrl.sig_mode;
    csi_packet.mcs = csi_info->rx_ctrl.mcs;
    csi_packet.cwb = csi_info->rx_ctrl.cwb;
    csi_packet.stbc = csi_info->rx_ctrl.stbc;
    csi_packet.len = csi_info->len;
    
    memcpy(csi_packet.data, csi_info->buf, csi_info->len);
    
    xQueueSend(csi_queue, &csi_packet, 0);
}

static void csi_processing_task(void *arg)
{
    csi_data_t csi;
    uint32_t packet_count = 0;
    
    while(1) {
        if (xQueueReceive(csi_queue, &csi, portMAX_DELAY)) {
            packet_count++;
            
            printf("PKT:%lu,RSSI:%d,RATE:%d,MODE:%d,MCS:%d,CWB:%d,STBC:%d,LEN:%d,CSI:",
                   packet_count, csi.rssi, csi.rate, csi.sig_mode, 
                   csi.mcs, csi.cwb, csi.stbc, csi.len);
            
            for (int i = 0; i < csi.len; i++) {
                printf("%d", csi.data[i]);
                if (i < csi.len - 1) printf(",");
            }
            printf("\n");
        }
    }
}

static void traffic_gen_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket");
        vTaskDelete(NULL);
        return;
    }
    
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = inet_addr("192.168.4.1");
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(3333);
    
    char payload[64] = "CSI_TEST_PACKET";
    
    ESP_LOGI(TAG, "Starting traffic generation for continuous CSI");
    
    while(1) {
        sendto(sock, payload, strlen(payload), 0, 
               (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGI(TAG, "Disconnected, reconnecting...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP:" IPSTR, IP2STR(&event->ip_info.ip));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, 
                                                &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, 
                                                &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = true,
        .ltf_merge_en = true,
        .channel_filter_en = false,
        .manu_scale = false,
    };
    
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(&csi_rx_callback, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    csi_queue = xQueueCreate(CSI_RAW_QUEUE_SIZE, sizeof(csi_data_t));
    xTaskCreate(csi_processing_task, "csi_task", 4096, NULL, 5, NULL);
    xTaskCreate(traffic_gen_task, "traffic_task", 4096, NULL, 3, NULL);

    ESP_LOGI(TAG, "CSI receiver started. Connecting to %s...", WIFI_SSID);
}
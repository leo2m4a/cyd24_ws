#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <nvs_flash.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <lwip/sockets.h>
#include "esp_camera.h"

// ================= Wi-Fi 與目標 CYD 設定 =================
#define TARGET_AP_SSID   "CYD_FPV_AP"
#define TARGET_AP_PASS   "12345678"
#define CYD_SERVER_IP    "192.168.4.1"
#define CYD_UDP_PORT     8888

// ================= 串流切片參數 (須與 CYD 端完全一致) =================
#define MAX_PAYLOAD      1400
#define MAX_JPEG_SIZE    (20 * 1024)   // 單幀超過 20KB 時略過或自動降畫質

// 4-Byte 輕量 UDP 幀頭結構
#pragma pack(push, 1)
typedef struct {
    uint8_t frame_id;     // 畫面流水號 (0~255)
    uint8_t pkt_idx;      // 當前分包序號 (0 ~ total_pkts-1)
    uint8_t total_pkts;   // 該幀總分包數 (上限 16 包)
    uint8_t magic;        // 同步檢查碼 0xAA
} UdpFrameHeader;
#pragma pack(pop)

// ================= AI-Thinker ESP32-CAM 硬體腳位定義 =================
#define CAM_PIN_PWDN     32
#define CAM_PIN_RESET    -1
#define CAM_PIN_XCLK      0
#define CAM_PIN_SIOD     26
#define CAM_PIN_SIOC     27
#define CAM_PIN_D7       35
#define CAM_PIN_D6       34
#define CAM_PIN_D5       39
#define CAM_PIN_D4       36
#define CAM_PIN_D3       21
#define CAM_PIN_D2       19
#define CAM_PIN_D1       18
#define CAM_PIN_D0        5
#define CAM_PIN_VSYNC    25
#define CAM_PIN_HREF     23
#define CAM_PIN_PCLK     22

static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0

// Wi-Fi 事件處理（自動斷線重連）
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        printf("Wi-Fi disconnected, reconnecting to %s...\n", TARGET_AP_SSID);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        printf("Connected to CYD AP! Assigned IP: " IPSTR "\n", IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

// 1. 初始化 Wi-Fi Station 連入 CYD SoftAP
void wifi_init_sta(void) {
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = TARGET_AP_SSID,
            .password = TARGET_AP_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); // 關閉 Wi-Fi 省電模式，消除發包延遲抖動
}

// 2. 初始化 OV2640 相機 (QVGA 320x240 雙緩衝)
esp_err_t init_camera(void) {
    camera_config_t config = {
        .pin_pwdn       = CAM_PIN_PWDN,
        .pin_reset      = CAM_PIN_RESET,
        .pin_xclk       = CAM_PIN_XCLK,
        .pin_sccb_sda   = CAM_PIN_SIOD,
        .pin_sccb_scl   = CAM_PIN_SIOC,
        .pin_d7         = CAM_PIN_D7,
        .pin_d6         = CAM_PIN_D6,
        .pin_d5         = CAM_PIN_D5,
        .pin_d4         = CAM_PIN_D4,
        .pin_d3         = CAM_PIN_D3,
        .pin_d2         = CAM_PIN_D2,
        .pin_d1         = CAM_PIN_D1,
        .pin_d0         = CAM_PIN_D0,
        .pin_vsync      = CAM_PIN_VSYNC,
        .pin_href       = CAM_PIN_HREF,
        .pin_pclk       = CAM_PIN_PCLK,

        .xclk_freq_hz   = 20000000,               // 20MHz XCLK 驅動 OV2640
        .ledc_timer     = LEDC_TIMER_0,
        .ledc_channel   = LEDC_CHANNEL_0,

        .pixel_format   = PIXFORMAT_JPEG,         // 硬件直接輸出 Baseline JPEG
        .frame_size     = FRAMESIZE_QVGA,         // 320x240 與 CYD 螢幕 1:1 匹配
        .jpeg_quality   = 14,                     // 數值越小畫質越高 (12~16 約佔 8~14KB，最適合無線串流)
        .fb_count       = 2,                      // PSRAM 雙緩衝，實現取像與發送並行
        .fb_location    = CAMERA_FB_IN_PSRAM,
        .grab_mode      = CAMERA_GRAB_LATEST      // 永遠抓取最新一幀，避免舊畫面堆積產生延遲
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        printf("Camera Init Failed with error 0x%x\n", err);
        return err;
    }

    // 微調 OV2640 感測器預設方向（依模組安裝方向可調整 vflip / hmirror）
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_vflip(s, 0);
        s->set_hmirror(s, 0);
    }
    return ESP_OK;
}

// 3. 高速 UDP 分包推流任務
void udp_stream_task(void *pvParameters) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        printf("ERROR: Failed to create UDP socket!\n");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in dest_addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(CYD_UDP_PORT),
        .sin_addr.s_addr = inet_addr(CYD_SERVER_IP),
    };

    uint8_t  tx_packet[sizeof(UdpFrameHeader) + MAX_PAYLOAD];
    uint8_t  frame_id    = 0;
    uint32_t sent_frames = 0;
    int64_t  last_stat   = esp_timer_get_time();

    while (1) {
        // 等待 Wi-Fi 連線就緒
        xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        // 檢查 JPEG 大小是否在 CYD 接收上限 (20KB) 內
        if (fb->len > 0 && fb->len <= MAX_JPEG_SIZE) {
            uint8_t total_pkts = (fb->len + MAX_PAYLOAD - 1) / MAX_PAYLOAD;

            for (uint8_t pkt_idx = 0; pkt_idx < total_pkts; pkt_idx++) {
                size_t offset    = pkt_idx * MAX_PAYLOAD;
                size_t chunk_len = fb->len - offset;
                if (chunk_len > MAX_PAYLOAD) chunk_len = MAX_PAYLOAD;

                UdpFrameHeader *hdr = (UdpFrameHeader *)tx_packet;
                hdr->frame_id   = frame_id;
                hdr->pkt_idx    = pkt_idx;
                hdr->total_pkts = total_pkts;
                hdr->magic      = 0xAA;

                memcpy(tx_packet + sizeof(UdpFrameHeader), fb->buf + offset, chunk_len);
                sendto(sock, tx_packet, sizeof(UdpFrameHeader) + chunk_len, 0,
                       (struct sockaddr *)&dest_addr, sizeof(dest_addr));

                // 極短微秒級間隔 (250us)，防止 lwIP TX 緩衝區瞬間擁塞掉包
                esp_rom_delay_us(250);
            }

            frame_id++;
            sent_frames++;
        } else {
            printf("WARN: Frame too large (%u bytes), skipped!\n", (unsigned int)fb->len);
        }

        esp_camera_fb_return(fb);

        // 每 2 秒印出推流 FPS 與單幀 JPEG 平均大小
        int64_t now = esp_timer_get_time();
        if (now - last_stat >= 2000000) {
            float fps = sent_frames * 1000000.0f / (now - last_stat);
            printf("[CAM TX] Stream FPS: %.1f | Last Frame Size: %u bytes\n",
                   fps, (unsigned int)fb->len);
            sent_frames = 0;
            last_stat   = now;
        }
    }
}

void app_main(void) {
    // 1. 初始化 NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. 初始化 OV2640 相機
    if (init_camera() != ESP_OK) {
        printf("System halted due to camera init failure.\n");
        return;
    }

    // 3. 連線至 CYD SoftAP
    wifi_init_sta();

    // 4. 啟動推流任務 (綁定 Core 1，與 Core 0 Wi-Fi 協議棧分離)
    xTaskCreatePinnedToCore(udp_stream_task, "udp_tx", 4096, NULL, 5, NULL, 1);
}
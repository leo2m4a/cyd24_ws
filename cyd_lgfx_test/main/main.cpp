#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <nvs_flash.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <lwip/sockets.h>

#include "LGFX_HW950.hpp"   // 必須放在 JPEGDEC.h 之前！
#include <JPEGDEC.h>        // 必須放在 LGFX_HW950.hpp 之後！

// ================= 系統與串流參數設定 =================
#define AP_SSID        "CYD_FPV_AP"
#define AP_PASS        "12345678"
#define AP_CHANNEL     6
#define UDP_PORT       8888

#define MAX_PAYLOAD    1400          // 單包最大 JPEG 切片大小 (避免 IP 分片)
#define MAX_JPEG_SIZE  (20 * 1024)   // 單張 QVGA JPEG 緩衝上限 20KB
#define STRIP_HEIGHT   16            // DMA 條帶高度 16 像素 (320*16*2 = 10,240 Bytes)
#define NUM_JPEG_BUFS  3             // 3 緩衝池 (Triple Buffer)

// 4-Byte 輕量 UDP 幀頭結構
#pragma pack(push, 1)
struct UdpFrameHeader {
    uint8_t frame_id;     // 畫面流水號 (0~255)
    uint8_t pkt_idx;      // 當前分包序號 (0 ~ total_pkts-1)
    uint8_t total_pkts;   // 該幀總分包數 (上限 16 包 = 22.4KB)
    uint8_t magic;        // 同步檢查碼 0xAA
};
#pragma pack(pop)

struct FramePacket {
    uint8_t idx;   // 傳遞緩衝區索引 (0, 1, 2)
    size_t  len;
};

static LGFX_HW950    tft;
static JPEGDEC       jpeg;
static QueueHandle_t frameQueue;

// 三緩衝池與鎖定旗標
static uint8_t*      jpegBuf[NUM_JPEG_BUFS];
static volatile bool bufBusy[NUM_JPEG_BUFS] = {false, false, false};

// DMA 雙條帶緩衝
static uint16_t* dmaStrip[2];
static uint8_t   stripIdx = 0;

// 狀態統計變數
static volatile uint32_t rxOkFrames   = 0;
static volatile uint32_t rxDropFrames = 0;
static volatile uint32_t rxBusyDrops  = 0;

// 1. 初始化 CYD 為 SoftAP (預設閘道 IP 固定為 192.168.4.1)
void wifi_init_softap(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {};
    strcpy((char*)wifi_config.ap.ssid, AP_SSID);
    strcpy((char*)wifi_config.ap.password, AP_PASS);
    wifi_config.ap.ssid_len       = strlen(AP_SSID);
    wifi_config.ap.channel        = AP_CHANNEL;
    wifi_config.ap.max_connection = 2;
    wifi_config.ap.authmode       = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); // 關閉 Wi-Fi 省電，確保低延遲

    printf("SoftAP Started! SSID: %s | Pass: %s | IP: 192.168.4.1 | UDP Port: %d\n",
           AP_SSID, AP_PASS, UDP_PORT);
}

// 2. JPEGDEC 解碼回呼：Ping-Pong 非阻塞 DMA 推屏
int jpegDrawCallback(JPEGDRAW *pDraw) {
    size_t pixelCount = pDraw->iWidth * pDraw->iHeight;
    if (pixelCount > 320 * STRIP_HEIGHT) return 0;

    tft.waitDMA(); // 確保前一輪 DMA 傳輸已釋放緩衝區，防止快速解碼時覆寫
    uint16_t* targetBuf = dmaStrip[stripIdx];
    memcpy(targetBuf, pDraw->pPixels, pixelCount * sizeof(uint16_t));

    tft.pushImageDMA(pDraw->x, pDraw->y, pDraw->iWidth, pDraw->iHeight, targetBuf);
    stripIdx ^= 1;
    return 1;
}

// 3. 【Core 0 任務】UDP 分包接收與重組
void udpReceiveTask(void *pvParameters) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        printf("ERROR: Failed to create UDP socket!\n");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in server_addr = {};
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port        = htons(UDP_PORT);
    bind(sock, (struct sockaddr *)&server_addr, sizeof(server_addr));

    // 加大 Socket 接收緩衝區至 32KB，避免連續分包溢出
    int rcvbuf = 32 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    uint8_t  rxPacket[sizeof(UdpFrameHeader) + MAX_PAYLOAD];
    int      writeIdx      = -1;  // 必須用有號 int，-1 代表目前無可用緩衝區
    uint8_t  curFrameId    = 255;
    uint8_t  curTotalPkts  = 0;
    uint16_t receivedMask  = 0;
    size_t   totalFrameLen = 0;

    while (1) {
        int len = recvfrom(sock, rxPacket, sizeof(rxPacket), 0, NULL, NULL);
        if (len <= (int)sizeof(UdpFrameHeader)) continue;

        UdpFrameHeader *hdr = (UdpFrameHeader *)rxPacket;
        if (hdr->magic != 0xAA || hdr->total_pkts == 0 || hdr->total_pkts > 16) continue;
        if (hdr->pkt_idx >= hdr->total_pkts) continue;

        // 偵測到新的一幀
        if (hdr->frame_id != curFrameId) {
            if (receivedMask != 0) {
                rxDropFrames++; // 上一幀未收齊即被新幀覆蓋，計入掉包
            }
            curFrameId    = hdr->frame_id;
            curTotalPkts  = hdr->total_pkts;
            receivedMask  = 0;
            totalFrameLen = 0;

            // 尋找一塊沒有正在被 Core 1 解碼的空閒緩衝區
            writeIdx = -1;
            for (int i = 0; i < NUM_JPEG_BUFS; i++) {
                if (!bufBusy[i]) {
                    writeIdx = i;
                    break;
                }
            }
            if (writeIdx == -1) {
                rxBusyDrops++;
            }
        }

        // 若沒有可用緩衝區或總包數不一致，略過此封包
        if (writeIdx < 0 || hdr->total_pkts != curTotalPkts) continue;

        size_t payloadLen = len - sizeof(UdpFrameHeader);
        size_t offset     = hdr->pkt_idx * MAX_PAYLOAD;
        if (offset + payloadLen > MAX_JPEG_SIZE) {
            writeIdx = -1;
            continue;
        }

        memcpy(jpegBuf[writeIdx] + offset, rxPacket + sizeof(UdpFrameHeader), payloadLen);
        receivedMask |= (1U << hdr->pkt_idx);

        // 最後一個分包決定整張 JPEG 總長度
        if (hdr->pkt_idx == curTotalPkts - 1) {
            totalFrameLen = offset + payloadLen;
        }

        // 所有分包到齊，且驗證 JPEG 頭尾標記 (0xFFD8 ... 0xFFD9)
        uint16_t expectedMask = (1U << curTotalPkts) - 1;
        if (receivedMask == expectedMask && totalFrameLen >= 4) {
            uint8_t* buf = jpegBuf[writeIdx];
            if (buf[0] == 0xFF && buf[1] == 0xD8 &&
                buf[totalFrameLen - 2] == 0xFF && buf[totalFrameLen - 1] == 0xD9) {

                bufBusy[writeIdx] = true; // 上鎖！防止 Core 0 覆蓋 Core 1 正在解碼的資料
                FramePacket pkt = { .idx = (uint8_t)writeIdx, .len = totalFrameLen };
                if (xQueueSend(frameQueue, &pkt, 0) == pdTRUE) {
                    rxOkFrames++;
                } else {
                    bufBusy[writeIdx] = false; // 佇列已滿，立即解鎖歸還
                    rxBusyDrops++;
                }
            }
            receivedMask = 0;
            writeIdx     = -1; // 等待下一幀重新分配空閒緩衝區
        }
    }
}

// 4. 【Core 1 任務】JPEG 解碼與非阻塞 DMA 推屏
void decodeDisplayTask(void *pvParameters) {
    FramePacket pkt;
    uint32_t displayedCount = 0;
    int64_t  lastStatTime   = esp_timer_get_time();

    while (1) {
        if (xQueueReceive(frameQueue, &pkt, portMAX_DELAY) == pdTRUE) {
            uint8_t idx = pkt.idx;

            if (jpeg.openRAM(jpegBuf[idx], pkt.len, jpegDrawCallback)) {
                jpeg.setPixelType(RGB565_BIG_ENDIAN);
                tft.startWrite();
                jpeg.decode(0, 0, 0);
                tft.waitDMA();
                tft.endWrite();
                jpeg.close();
                displayedCount++;
            }

            // 螢幕完全畫完且 DMA 結束後，才釋放這塊緩衝區給 Core 0 使用
            bufBusy[idx] = false;

            // 每 2 秒在終端機印出實際顯示 FPS 與掉幀統計
            int64_t now = esp_timer_get_time();
            if (now - lastStatTime >= 2000000) {
                float fps = displayedCount * 1000000.0f / (now - lastStatTime);
                printf("[CYD Stream] FPS: %.1f | OK: %lu | NetDrops: %lu | BusyDrops: %lu | Free SRAM: %lu\n",
                       fps, (unsigned long)rxOkFrames, (unsigned long)rxDropFrames,
                       (unsigned long)rxBusyDrops, (unsigned long)esp_get_free_heap_size());
                displayedCount = 0;
                lastStatTime   = now;
            }
        }
    }
}

extern "C" void app_main(void) {
    // 1. 初始化 NVS (Wi-Fi 驅動必要依賴)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. 初始化螢幕與隔離故障觸控腳位 (LGFX_HW950.hpp 中 setSwapBytes 須為 false)
    tft.initIsolated();
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(10, 10);
    tft.println("CYD FPV Receiver Ready");
    tft.setCursor(10, 35);
    tft.println("AP: CYD_FPV_AP (192.168.4.1)");
    tft.setCursor(10, 60);
    tft.println("Waiting UDP Port 8888...");

    // 3. 配置三緩衝記憶體池 (JPEG 三緩衝 60KB + DMA 條帶雙緩衝 20KB)
    for (int i = 0; i < NUM_JPEG_BUFS; i++) {
        jpegBuf[i] = (uint8_t*)heap_caps_malloc(MAX_JPEG_SIZE, MALLOC_CAP_8BIT);
        if (!jpegBuf[i]) {
            printf("ERROR: jpegBuf[%d] allocation failed!\n", i);
            return;
        }
    }
    for (int i = 0; i < 2; i++) {
        dmaStrip[i] = (uint16_t*)heap_caps_malloc(320 * STRIP_HEIGHT * sizeof(uint16_t), MALLOC_CAP_DMA);
        if (!dmaStrip[i]) {
            printf("ERROR: dmaStrip[%d] allocation failed!\n", i);
            return;
        }
    }
    frameQueue = xQueueCreate(2, sizeof(FramePacket));

    // 4. 啟動 SoftAP 熱點
    wifi_init_softap();

    // 5. 啟動雙核任務
    xTaskCreatePinnedToCore(udpReceiveTask,    "udp_rx",  4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(decodeDisplayTask, "disp_tx", 4096, NULL, 5, NULL, 1);
}
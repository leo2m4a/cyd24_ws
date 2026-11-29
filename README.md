# cyd24_ws — 腳踏車無線後照鏡

用一顆 **ESP32-CAM** 裝在車尾拍後方畫面，透過 Wi-Fi 即時傳到裝在龍頭上的 **CYD 2.4 吋螢幕**，騎車時不用回頭就能看到後方來車。

兩塊板子直接點對點連線，不需要手機、路由器或網路。

```mermaid
flowchart LR
    subgraph 車尾
        CAM["ESP32-CAM<br/>OV2640 鏡頭<br/>(cam_udp_tx)"]
    end
    subgraph 龍頭
        CYD["CYD 2.4吋 HW-950<br/>ILI9341 320×240<br/>(cyd_lgfx_test)"]
    end
    CAM -- "Wi-Fi 2.4GHz<br/>UDP 8888<br/>QVGA JPEG 分包" --> CYD
```

| 角色 | 專案 | 硬體 | Wi-Fi 角色 |
|---|---|---|---|
| 影像發送端（攝影機） | [`cam_udp_tx`](cam_udp_tx) | AI-Thinker ESP32-CAM（ESP32 + 4MB PSRAM + OV2640） | Station，連到 CYD |
| 影像接收端（螢幕） | [`cyd_lgfx_test`](cyd_lgfx_test) | CYD 2.4" ESP32-2432S024R / HW-950（ESP32，無 PSRAM） | SoftAP `CYD_FPV_AP`，IP `192.168.4.1` |

---

## 運作方式

### 發送端：`cam_udp_tx`（ESP32-CAM）

1. OV2640 直接以硬體輸出 **QVGA 320×240 Baseline JPEG**（`jpeg_quality = 14`，每幀約 8~14 KB），剛好對應 CYD 螢幕解析度，接收端不需縮放。
2. PSRAM 雙幀緩衝（`fb_count = 2`）+ `CAMERA_GRAB_LATEST`：永遠取最新一幀，舊畫面不會堆積造成延遲。
3. 以 Station 模式連上 CYD 的熱點，斷線會自動重連；關閉 Wi-Fi 省電模式以降低延遲抖動。
4. 每幀切成最多 16 包、每包 1400 bytes 的 UDP 封包（避免 IP 分片），每包間隔 250 µs 發送到 `192.168.4.1:8888`。超過 20 KB 的幀直接丟棄。
5. 推流任務綁在 Core 1，與 Core 0 的 Wi-Fi 協定堆疊分開。

### 接收端：`cyd_lgfx_test`（CYD）

1. 開機後建立 SoftAP（SSID `CYD_FPV_AP`，channel 6），螢幕顯示等待畫面。
2. **Core 0 — 接收重組**：收 UDP 封包，依幀頭把切片放回 JPEG 緩衝區；所有分包到齊、且檢查 JPEG 開頭 `FF D8` 與結尾 `FF D9` 都正確，才送進佇列。沒收齊就被下一幀蓋過的視為掉幀（不重傳，直接看下一張）。
3. **Core 1 — 解碼顯示**：用 JPEGDEC 解碼，每 16 行一條，以 Ping-Pong 雙緩衝 + SPI DMA（40 MHz）非阻塞推到 ILI9341。
4. 3 組 JPEG 緩衝區（Triple Buffer）讓「收下一張」和「畫這一張」同時進行，互不覆蓋。

### UDP 封包格式

每個封包 = 4 byte 幀頭 + 最多 1400 byte JPEG 資料。兩端的定義必須一致。

```c
#pragma pack(push, 1)
typedef struct {
    uint8_t frame_id;     // 畫面流水號 0~255
    uint8_t pkt_idx;      // 本包序號 0 ~ total_pkts-1
    uint8_t total_pkts;   // 本幀總包數（上限 16）
    uint8_t magic;        // 固定 0xAA
} UdpFrameHeader;
#pragma pack(pop)
```

---

## 硬體腳位

### ESP32-CAM（AI-Thinker，OV2640）

| 訊號 | GPIO | 訊號 | GPIO |
|---|---|---|---|
| PWDN | 32 | XCLK (20 MHz) | 0 |
| SIOD (SDA) | 26 | SIOC (SCL) | 27 |
| D7 / D6 / D5 / D4 | 35 / 34 / 39 / 36 | D3 / D2 / D1 / D0 | 21 / 19 / 18 / 5 |
| VSYNC | 25 | HREF | 23 |
| PCLK | 22 | RESET | 未使用 |

### CYD HW-950（ILI9341，SPI2/HSPI）

| 訊號 | GPIO |
|---|---|
| SCLK / MOSI / MISO | 14 / 13 / 12 |
| DC | 2 |
| CS | 15 |
| 背光 (PWM) | 27 |
| RST | 接板載 EN（不使用 GPIO） |
| 觸控 CS（停用，拉高） | 33 |
| SD 卡 CS（停用，拉高） | 5 |

> 觸控與 SD 卡和螢幕共用 HSPI，本專案將其 CS 拉高隔離，讓螢幕獨佔匯流排以取得最高 DMA 速度。螢幕設定在 [`LGFX_HW950.hpp`](cyd_lgfx_test/main/LGFX_HW950.hpp)。

---

## 編譯與燒錄

環境：**ESP-IDF v5.5**，兩個專案的目標都是 `esp32`。

```bash
git clone --recurse-submodules https://github.com/leo2m4a/cyd24_ws.git
cd cyd24_ws
```

已經 clone 但沒抓到子模組：

```bash
git submodule update --init --recursive
```

### 螢幕端（CYD）

```bash
cd cyd_lgfx_test
idf.py -p COMx flash monitor
```

### 攝影機端（ESP32-CAM）

`esp32-camera` 元件會由 IDF Component Manager 自動下載（見 `main/idf_component.yml`）。

```bash
cd cam_udp_tx
idf.py -p COMy flash monitor
```

> ESP32-CAM 本身沒有 USB，需外接 USB-TTL，燒錄時將 GPIO0 接地再上電/重置。

### 使用順序

1. 先開 CYD，螢幕顯示 `CYD FPV Receiver Ready`。
2. 再開 ESP32-CAM，連上熱點後畫面即開始更新。
3. 序列埠每 2 秒會印出統計：
   - CAM：`[CAM TX] Stream FPS | Last Frame Size`
   - CYD：`[CYD Stream] FPS | OK | NetDrops | BusyDrops | Free SRAM`

---

## 可調參數

| 參數 | 位置 | 說明 |
|---|---|---|
| `TARGET_AP_SSID` / `AP_SSID`、`..._PASS` | 兩端 `main` 原始碼 | 熱點名稱與密碼，兩端需一致。實際使用請改掉預設密碼 `12345678` |
| `jpeg_quality` | `cam_udp_tx.c` | 數字越小畫質越好、幀越大；超過 20 KB 會被丟棄 |
| `set_vflip` / `set_hmirror` | `cam_udp_tx.c` | 依鏡頭安裝方向翻轉/鏡像（後照鏡通常需要左右鏡像） |
| `MAX_PAYLOAD`、`MAX_JPEG_SIZE` | 兩端 | 封包大小與單幀上限，**兩端必須相同** |
| `esp_rom_delay_us(250)` | `cam_udp_tx.c` | 分包間隔；掉包多可加大，想更順可試著縮小 |
| `AP_CHANNEL` | `main.cpp` | Wi-Fi 頻道，環境干擾大時可換 1 / 6 / 11 |
| `freq_write` | `LGFX_HW950.hpp` | SPI 刷屏時脈，預設 40 MHz（體質好可試 60 MHz） |

---

## 目錄結構

```
cyd24_ws/
├── cam_udp_tx/                 # ESP32-CAM 發送端
│   ├── main/cam_udp_tx.c
│   └── main/idf_component.yml  # 依賴 espressif/esp32-camera
└── cyd_lgfx_test/              # CYD 接收端
    ├── main/main.cpp           # SoftAP、UDP 接收、解碼顯示
    ├── main/LGFX_HW950.hpp     # 螢幕腳位與 SPI 設定
    ├── main/test_image.h       # 測試用圖片
    └── components/
        ├── LovyanGFX/          # 子模組，v1.3.0
        └── JPEGDEC/
            ├── CMakeLists.txt  # 自訂包裝（移除 arduino-esp32 / esp-dsp 依賴）
            └── JPEGDEC/        # 子模組，bitbank2/JPEGDEC
```

## 使用的外部函式庫

本 repo 只放自己寫的程式碼，以下第三方實作都是引用其他 GitHub 專案，**不包含在本 repo 的原始碼中**。

### Git 子模組（`cyd_lgfx_test/components/`）

clone 時加 `--recurse-submodules` 會自動抓下來。

| 函式庫 | 來源 | 版本 | 用途 |
|---|---|---|---|
| LovyanGFX | [lovyan03/LovyanGFX](https://github.com/lovyan03/LovyanGFX) | `1.3.0` | ILI9341 螢幕驅動、SPI DMA 推屏 |
| JPEGDEC | [bitbank2/JPEGDEC](https://github.com/bitbank2/JPEGDEC) | commit `ff585f2`（1.8.5 之後的 master） | JPEG 解碼 |

> JPEGDEC 原本的 `CMakeLists.txt` 會依賴 `arduino-esp32` 與 `esp-dsp`，所以外層 `components/JPEGDEC/CMakeLists.txt` 自己包了一層，只編譯 `src/JPEGDEC.cpp`。

### ESP-IDF Managed Components（`cam_udp_tx/managed_components/`）

`managed_components/` 不放進 git，第一次 `idf.py build` 時由 IDF Component Manager 從 [Espressif Component Registry](https://components.espressif.com) 自動下載；版本鎖定在 [`cam_udp_tx/dependencies.lock`](cam_udp_tx/dependencies.lock)。

| 元件 | 來源 | 版本 | 用途 |
|---|---|---|---|
| `espressif/esp32-camera` | [espressif/esp32-camera](https://github.com/espressif/esp32-camera) | `2.2.0` | OV2640 相機驅動（`main/idf_component.yml` 直接依賴） |
| `espressif/esp_jpeg` | [espressif/idf-extra-components — esp_jpeg](https://github.com/espressif/idf-extra-components/tree/master/esp_jpeg) | `1.3.2` | esp32-camera 的間接依賴 |

### 開發環境

- [ESP-IDF](https://github.com/espressif/esp-idf) `v5.5.x`（lock 檔紀錄為 5.5.6）

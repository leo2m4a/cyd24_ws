#pragma once
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <driver/gpio.h>

class LGFX_HW950 : public lgfx::LGFX_Device {
    lgfx::Panel_ILI9341 _panel_instance;
    lgfx::Bus_SPI       _bus_instance;
    lgfx::Light_PWM     _light_instance;

public:
    LGFX_HW950(void) {
        { // 1. 配置 HSPI 匯流排與 DMA
            auto cfg = _bus_instance.config();
            cfg.spi_host    = SPI2_HOST;     // HW-950 使用 HSPI
            cfg.spi_mode    = 0;
            cfg.freq_write  = 40000000;      // 刷屏時脈 40MHz (體質好可試 60MHz)
            cfg.freq_read   = 16000000;
            cfg.spi_3wire   = false;
            cfg.use_lock    = true;
            cfg.dma_channel = SPI_DMA_CH_AUTO;
            cfg.pin_sclk    = 14;
            cfg.pin_mosi    = 13;
            cfg.pin_miso    = 12;
            cfg.pin_dc      = 2;
            _bus_instance.config(cfg);
            _panel_instance.setBus(&_bus_instance);
        }

        { // 2. 配置 ILI9341 面板
            auto cfg = _panel_instance.config();
            cfg.pin_cs           = 15;
            cfg.pin_rst          = -1;       // HW-950 螢幕 RST 接板載 EN
            cfg.pin_busy         = -1;
            cfg.panel_width      = 240;
            cfg.panel_height     = 320;
            cfg.offset_x         = 0;
            cfg.offset_y         = 0;
            cfg.offset_rotation  = 0;
            cfg.readable         = false;    // 停用讀取以提升 DMA 吞吐量
            cfg.invert           = false;
            cfg.rgb_order        = false;    // BGR 排列
            cfg.dlen_16bit       = false;
            cfg.bus_shared       = false;    // 已停用觸控與 SD，獨佔匯流排極速模式
            _panel_instance.config(cfg);
        }

        { // 3. 配置背光 PWM (GPIO 27)
            auto cfg = _light_instance.config();
            cfg.pin_bl      = 27;
            cfg.invert      = false;
            cfg.freq        = 44100;
            cfg.pwm_channel = 7;
            _light_instance.config(cfg);
            _panel_instance.setLight(&_light_instance);
        }

        setPanel(&_panel_instance);
    }

    void initIsolated(void) {
        // 隔離共用 HSPI 的故障觸控 (GPIO 33) 與 SD 卡 (GPIO 5)
        gpio_reset_pin(GPIO_NUM_33);
        gpio_set_direction(GPIO_NUM_33, GPIO_MODE_OUTPUT);
        gpio_set_level(GPIO_NUM_33, 1);

        gpio_reset_pin(GPIO_NUM_5);
        gpio_set_direction(GPIO_NUM_5, GPIO_MODE_OUTPUT);
        gpio_set_level(GPIO_NUM_5, 1);

        init();
        setRotation(1);      // 橫向 320x240 (對應 0x36 = 0x68)
        //setSwapBytes(true);  // 配合 JPEGDEC 輸出的 Big-Endian RGB565
		setSwapBytes(false); // 關閉重複翻轉，直接採用 JPEGDEC 的 Big-Endian 輸出
        setBrightness(255);
    }
};
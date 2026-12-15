#pragma once

// Per-board settings: the camera's pins, the SD card's, and the frame size clips
// are recorded at. The board is picked by a build flag in platformio.ini; without
// one it's the AI Thinker ESP32-CAM.

#if defined(CAMERA_MODEL_XIAO_ESP32S3)

// Seeed XIAO ESP32S3 Sense (camera and SD slot on the expansion board).
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

// The slot is wired for SPI; these are the same lines in 1-bit SD mode. The
// card's chip select (its DAT3) has to be high or it starts up in SPI mode.
#define SD_CLK_GPIO_NUM    7
#define SD_CMD_GPIO_NUM    9
#define SD_D0_GPIO_NUM     8
#define SD_CS_GPIO_NUM    21

#define BOARD_CLIP_FRAMESIZE   FRAMESIZE_HD   // 1280x720
#define BOARD_MEM_CLIP_MAX_KB  5120           // of 8 MB PSRAM
// The only LED is on the SD card's chip select, so there's none to flash.
#define BOARD_WIFI_FAIL_LED_PIN -1
#define BOARD_WIFI_FAIL_LED_ON  LOW

#else

// AI Thinker ESP32-CAM pinout.
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define BOARD_CLIP_FRAMESIZE   FRAMESIZE_XGA  // 1024x768
#define BOARD_MEM_CLIP_MAX_KB  2560           // of 4 MB PSRAM
#define BOARD_WIFI_FAIL_LED_PIN 4             // the white flash LED
#define BOARD_WIFI_FAIL_LED_ON  HIGH

#endif

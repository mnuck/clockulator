#ifndef CLOCKULATOR_TFT_SETUP_H
#define CLOCKULATOR_TFT_SETUP_H

// Waveshare ESP32-S3-LCD-1.3 (240x240 ST7789) configuration for TFT_eSPI.
//
// Injected into both sketch and library translation units via -include from
// tools/flash.sh and tools/check.sh. Defining USER_SETUP_LOADED tells
// TFT_eSPI's User_Setup_Select.h to skip the library's unversioned
// User_Setup.h, keeping the pinout and USE_FSPI_PORT in git.
//
// NOTE: TFT_eSPI 2.5.0 still needs one one-line fix inside the library's
// Processors/TFT_eSPI_ESP32_S3.h (removing CONFIG_IDF_TARGET_ESP32S3 from the
// block that aliases TFT_MISO == -1 onto TFT_MOSI). display.cpp checks
// (TFT_MISO == -1) after <TFT_eSPI.h> so an unpatched library fails at compile
// time instead of hanging at boot.

#define USER_SETUP_LOADED

#define USE_FSPI_PORT
#define ST7789_DRIVER
#define TFT_RGB_ORDER TFT_RGB
#define TFT_WIDTH  240
#define TFT_HEIGHT 240
#define TFT_INVERSION_ON

#define TFT_MISO -1
#define TFT_MOSI 41
#define TFT_SCLK 40
#define TFT_CS   39
#define TFT_DC   38
#define TFT_RST  42

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT

#define SPI_FREQUENCY       40000000
#define SPI_READ_FREQUENCY  20000000
#define SPI_TOUCH_FREQUENCY  2500000

#endif

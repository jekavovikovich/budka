// Конфиг TFT_eSPI для BUDKA (ILI9341 2.8"). Лежит в папке скетча: TFT_eSPI.h
// подхватывает его сам через __has_include(<tft_setup.h>), поэтому User_Setup.h
// библиотеки НЕ редактируется и на результат сборки не влияет.
#define USER_SETUP_ID 9341
#define ILI9341_DRIVER
#define TFT_MISO 19
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS   15
#define TFT_DC    4
#define TFT_RST  16
#define TFT_BL   21
#define TFT_BACKLIGHT_ON HIGH
// Только встроенный шрифт: скетч выводит текст через tft.print() + setTextSize().
// LOAD_FONT2..8, LOAD_GFXFF, SMOOTH_FONT не используются (экономия ~26 КБ flash).
#define LOAD_GLCD
#define SPI_FREQUENCY       27000000
#define SPI_READ_FREQUENCY  20000000
#define SPI_TOUCH_FREQUENCY  2500000

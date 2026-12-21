// --- CORRECTED SETUP FOR YOUR ROBOT TRANSMITTER ---

#define ST7789_DRIVER      // This is the CRITICAL change for your screen
#define TFT_RGB_ORDER TFT_BGR // Corrects color swapping if needed

#define TFT_WIDTH  240
#define TFT_HEIGHT 320

// Ensure offsets are ZERO to use the full screen
#define TFT_OFFSET_X 0
#define TFT_OFFSET_Y 0

#define TFT_CS    5
#define TFT_DC    2
#define TFT_RST   4
#define TFT_MOSI  23
#define TFT_SCLK  18
#define TFT_MISO  19

#define SPI_FREQUENCY       27000000
#define SPI_READ_FREQUENCY   6000000
#define SPI_TOUCH_FREQUENCY  2500000

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT
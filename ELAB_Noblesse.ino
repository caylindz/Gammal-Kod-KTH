#include <Adafruit_GFX.h>    
#include <Adafruit_ST7735.h> 
#include <SPI.h>

// Define pins for the ST7735 display
#define TFT_CS     10
#define TFT_RST    8  
#define TFT_DC     9  

// Initialize ST7735 display
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

void setup() {
  // Initialize the display
  tft.initR(INITR_BLACKTAB); 
  tft.setRotation(3);        // Rotated 180 degrees (upside-down)
  tft.fillScreen(ST7735_BLACK); 

  // Draw a star (now upside-down)
  drawStar(98, 64, 20, ST7735_YELLOW); 

  // Display text upside-down
  tft.setCursor(40, 50); 
  tft.setTextColor(ST7735_WHITE, ST7735_BLACK); 
  tft.setTextSize(2); 
  tft.print("God");   
  tft.setCursor(40, 70); 
  tft.print("Morgon!");  
}

void loop() {
  // Nothing to do here
}

// Function to draw a symmetrical star
void drawStar(int x, int y, int size, uint16_t color) {
  float angle = 2 * PI / 5; 
  for (int i = 0; i < 5; i++) {
    int x0 = x + size * cos(i * angle - HALF_PI);
    int y0 = y + size * sin(i * angle - HALF_PI);
    int x1 = x + (size / 2) * cos((i + 0.5) * angle - HALF_PI);
    int y1 = y + (size / 2) * sin((i + 0.5) * angle - HALF_PI);
    tft.drawLine(x0, y0, x1, y1, color);
    tft.drawLine(x1, y1, x + size * cos((i + 1) * angle - HALF_PI), y + size * sin((i + 1) * angle - HALF_PI), color);
  }
}

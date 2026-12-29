#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Arduino_GFX_Library.h>

#define IMG_W            160
#define IMG_H            120
#define SCALE            2
#define CHUNK            240
#define FRAME_BYTES      (IMG_W * IMG_H / 2)     // 9600 (4 bits per pixel)
#define NUM_CHUNKS       (FRAME_BYTES / CHUNK)   // 40

// Reserve top 24 screen px (12 camera rows) for flicker-free HUD
#define HUD_H_CAM        12
#define HUD_H_PX         (HUD_H_CAM * SCALE)     // 24 px

// Onboard BOOT button on ESP32-S3 (active LOW)
#define BTN_PIN          0
#define DEBOUNCE_MS      40
#define DOUBLE_CLICK_MS  320
#define LONG_PRESS_MS    600

// Potentiometer pins
#define POT_PWR_PIN      7   // Configured as 3.3V OUTPUT HIGH for pot outer leg
#define POT_ADC_PIN      6   // Potentiometer middle pin (wiper) -> ADC1_CH5

// Motion tracking grid (16x12 blocks of 10x10 px)
#define GRID_W           16
#define GRID_H           12
#define BLK_W            (IMG_W / GRID_W)        // 10
#define BLK_H            (IMG_H / GRID_H)        // 10

#ifndef BLACK
#define BLACK 0x0000
#endif
#ifndef WHITE
#define WHITE 0xFFFF
#endif

Arduino_DataBus *bus = new Arduino_ESP32SPI(9, 10, 12, 11, 13, FSPI);
Arduino_GFX *tft = new Arduino_ILI9342(bus, 8, 0);   // 320 x 240
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

struct __attribute__((packed)) Packet {
  uint8_t frame_id;
  uint8_t chunk_id;
  uint8_t len;
  uint8_t payload[CHUNK];
};

uint8_t bitmap[3][FRAME_BYTES];
volatile int  writeBuf   = 0;
volatile int  readyBuf   = -1;
volatile int  drawingBuf = -1;
volatile bool frameReady = false;

volatile uint32_t rxPackets   = 0;
volatile uint32_t rxFrames    = 0;
volatile uint32_t badLenPkts  = 0;

uint32_t drawnFrames = 0;
uint32_t lastFps     = 0;
uint32_t lastPkts    = 0;
uint32_t lastFrameMs = 0;

// UI / Modes
enum PaletteMode { PAL_GREEN = 0, PAL_CYAN, PAL_AMBER, PAL_RED, PAL_COUNT };
const char *palNames[PAL_COUNT] = {"GRN", "CYN", "AMB", "RED"};
int  curPalette = PAL_GREEN;
bool edgeMode   = false;
bool zoomMode   = false;
bool showHud    = true;
bool hudDirty   = true;

// Potentiometer-driven controls
float   potSmooth     = 4095.0f;
uint8_t brightnessPct = 100;
int     edgeThreshold = 2;

// Motion-tracking state
uint8_t  prevGray[IMG_W * IMG_H];
bool     hasPrevFrame = false;
bool     motionActive = false;
uint32_t motionHoldMs = 0;
int      trkX0 = 0, trkY0 = 0, trkX1 = 0, trkY1 = 0;

uint8_t  custom_mac[] = {0x7C, 0x4F, 0xAD, 0xB9, 0xB2, 0x1C};
uint16_t palette[16];
uint16_t rowBuffer[IMG_W * SCALE * SCALE];   // 2 screen rows of 320 px
uint8_t  curGray[IMG_W * IMG_H];             // unpacked 4-bit pixels (0..15)

static int pickFreeBuf(int a, int b) {
  for (int i = 0; i < 3; i++) if (i != a && i != b) return i;
  return 0;
}

void buildPalette(int mode, uint8_t brtPct) {
  for (int i = 0; i < 16; i++) {
    int v = (i * 17 * brtPct) / 100; // 0..255 scaled by brightness %
    switch (mode) {
      case PAL_GREEN: palette[i] = tft->color565(0, v, 0);         break;
      case PAL_CYAN:  palette[i] = tft->color565(0, v, v);         break;
      case PAL_AMBER: palette[i] = tft->color565(v, v * 2 / 3, 0); break;
      case PAL_RED:   palette[i] = tft->color565(v, 0, 0);         break;
    }
  }
}

void readPotentiometer() {
  int raw = analogRead(POT_ADC_PIN);
  potSmooth = potSmooth * 0.8f + raw * 0.2f;
  int val = constrain((int)potSmooth, 0, 4095);

  if (edgeMode) {
    int newThr = map(val, 0, 4095, 1, 8);
    if (newThr != edgeThreshold) {
      edgeThreshold = newThr;
      hudDirty = true;
    }
    if (brightnessPct != 100) {
      brightnessPct = 100;
      buildPalette(curPalette, brightnessPct);
      hudDirty = true;
    }
  } else {
    uint8_t newBrt = (uint8_t)map(val, 0, 4095, 20, 100);
    if (abs((int)newBrt - (int)brightnessPct) >= 2) {
      brightnessPct = newBrt;
      buildPalette(curPalette, brightnessPct);
      hudDirty = true;
    }
  }
}

void handleButton() {
  static bool     lastState     = HIGH;
  static uint32_t pressStart    = 0;
  static uint32_t lastReleaseMs = 0;
  static bool     longHandled   = false;
  static bool     pendingSingle = false;

  bool state = digitalRead(BTN_PIN);
  uint32_t now = millis();

  if (state == LOW && lastState == HIGH) {
    // Button pressed
    pressStart = now;
    longHandled = false;
  } else if (state == LOW && lastState == LOW) {
    // Button held
    if (!longHandled && (now - pressStart) > LONG_PRESS_MS) {
      edgeMode = !edgeMode;
      longHandled = true;
      pendingSingle = false;
      hudDirty = true;
      Serial.printf("[WRIST] Edge mode: %s\n", edgeMode ? "ON" : "OFF");
    }
  } else if (state == HIGH && lastState == LOW) {
    // Button released
    if (!longHandled && (now - pressStart) > DEBOUNCE_MS) {
      if (pendingSingle && (now - lastReleaseMs) <= DOUBLE_CLICK_MS) {
        zoomMode = !zoomMode;
        pendingSingle = false;
        hudDirty = true;
        Serial.printf("[WRIST] Zoom: %s\n", zoomMode ? "2X" : "1X");
      } else {
        pendingSingle = true;
        lastReleaseMs = now;
      }
    }
  } else if (pendingSingle && (now - lastReleaseMs) > DOUBLE_CLICK_MS) {
    // Single-click timer expired -> cycle palette
    curPalette = (curPalette + 1) % PAL_COUNT;
    buildPalette(curPalette, brightnessPct);
    hudDirty = true;
    pendingSingle = false;
    Serial.printf("[WRIST] Palette: %s\n", palNames[curPalette]);
  }

  lastState = state;
}

void updateMotionTracker() {
  if (!hasPrevFrame) {
    memcpy(prevGray, curGray, sizeof(prevGray));
    hasPrevFrame = true;
    return;
  }

  int minBx = GRID_W, minBy = GRID_H;
  int maxBx = -1,     maxBy = -1;
  int activeBlocks = 0;

  for (int by = 0; by < GRID_H; by++) {
    for (int bx = 0; bx < GRID_W; bx++) {
      int sumDiff = 0;
      int startX = bx * BLK_W;
      int startY = by * BLK_H;

      for (int y = startY; y < startY + BLK_H; y += 2) {
        int rowOff = y * IMG_W;
        for (int x = startX; x < startX + BLK_W; x += 2) {
          sumDiff += abs((int)curGray[rowOff + x] - (int)prevGray[rowOff + x]);
        }
      }

      if (sumDiff > 55) {
        activeBlocks++;
        if (bx < minBx) minBx = bx;
        if (bx > maxBx) maxBx = bx;
        if (by < minBy) minBy = by;
        if (by > maxBy) maxBy = by;
      }
    }
  }

  memcpy(prevGray, curGray, sizeof(prevGray));

  uint32_t now = millis();
  if (activeBlocks >= 2 && activeBlocks < (GRID_W * GRID_H * 3) / 4) {
    trkX0 = minBx * BLK_W * SCALE;
    trkY0 = max(HUD_H_PX + 1, minBy * BLK_H * SCALE);
    trkX1 = (maxBx + 1) * BLK_W * SCALE - 1;
    trkY1 = max(trkY0 + 8, (maxBy + 1) * BLK_H * SCALE - 1);
    motionActive = true;
    motionHoldMs = now;
  } else if (motionActive && (now - motionHoldMs) > 350) {
    motionActive = false;
  }
}

void drawMotionBracket() {
  if (!motionActive || zoomMode) return;

  uint16_t color = palette[15];
  int w = trkX1 - trkX0;
  int h = trkY1 - trkY0;
  int len = min(14, min(w, h) / 2);
  if (len < 4) len = 4;

  tft->drawFastHLine(trkX0, trkY0, len, color);
  tft->drawFastVLine(trkX0, trkY0, len, color);
  tft->drawFastHLine(trkX1 - len + 1, trkY0, len, color);
  tft->drawFastVLine(trkX1, trkY0, len, color);
  tft->drawFastHLine(trkX0, trkY1, len, color);
  tft->drawFastVLine(trkX0, trkY1 - len + 1, len, color);
  tft->drawFastHLine(trkX1 - len + 1, trkY1, len, color);
  tft->drawFastVLine(trkX1, trkY1 - len + 1, len, color);

  int labelY = (trkY0 > HUD_H_PX + 10) ? (trkY0 - 9) : (trkY0 + 2);
  int labelX = constrain(trkX0, 2, 298);
  tft->setTextSize(1);
  tft->setTextColor(color, BLACK);
  tft->setCursor(labelX, labelY);
  tft->print("TRK");
}

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) {
    badLenPkts++;
    return;
  }
  const Packet *pkt = (const Packet *)data;
  if (pkt->chunk_id >= NUM_CHUNKS || pkt->len != CHUNK) {
    badLenPkts++;
    return;
  }

  rxPackets++;

  static uint8_t  curFrame = 255;
  static uint64_t mask = 0;

  if (pkt->frame_id != curFrame) {
    // Discard incomplete previous frame instead of showing torn/black strips
    curFrame = pkt->frame_id;
    mask = 0;
  }

  memcpy(&bitmap[writeBuf][pkt->chunk_id * CHUNK], pkt->payload, CHUNK);
  mask |= (1ULL << pkt->chunk_id);

  if (mask == ((1ULL << NUM_CHUNKS) - 1)) {
    mask = 0;
    portENTER_CRITICAL(&mux);
    readyBuf   = writeBuf;
    writeBuf   = pickFreeBuf(readyBuf, drawingBuf);
    frameReady = true;
    portEXIT_CRITICAL(&mux);
    rxFrames++;
  }
}

// Redrawn ONLY when hudDirty is true (never overwritten by video)
void drawTopHud() {
  if (!showHud || !hudDirty) return;
  hudDirty = false;

  uint16_t accent = palette[15];
  uint16_t dim    = palette[8];

  tft->fillRect(0, 0, tft->width(), HUD_H_PX, BLACK);
  tft->drawFastHLine(0, HUD_H_PX - 1, tft->width(), dim);

  // Left: FPS, Palette, Mode, Zoom, and Pot value
  tft->setTextSize(1);
  tft->setTextColor(accent, BLACK);
  tft->setCursor(6, 7);
  if (edgeMode) {
    tft->printf("FPS:%lu %s EDG %s T:%d",
                (unsigned long)lastFps, palNames[curPalette],
                zoomMode ? "2X" : "1X", edgeThreshold);
  } else {
    tft->printf("FPS:%lu %s RAW %s B:%3u%%",
                (unsigned long)lastFps, palNames[curPalette],
                zoomMode ? "2X" : "1X", brightnessPct);
  }

  // Right: Link health % + bar (0..320 pkts/s expected at 8 FPS)
  uint32_t expectedPkts = max(1UL, lastFps * NUM_CHUNKS);
  int pct = constrain((int)(lastPkts * 100 / expectedPkts), 0, 100);
  tft->setCursor(208, 7);
  tft->printf("LNK:%3d%%", pct);

  int barW = (pct * 48) / 100;
  tft->drawRect(264, 8, 50, 7, dim);
  if (barW > 0) tft->fillRect(265, 9, barW, 5, accent);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(BTN_PIN, INPUT_PULLUP);

  pinMode(POT_PWR_PIN, OUTPUT);
  digitalWrite(POT_PWR_PIN, HIGH);
  analogReadResolution(12);
  analogSetPinAttenuation(POT_ADC_PIN, ADC_11db);

  if (!tft->begin(40000000)) Serial.println("Display init failed!");

  // Un-mirror horizontal scan direction (MADCTL MX bit).
  bus->beginWrite();
  bus->writeC8D8(0x36, 0x48);
  bus->endWrite();

  tft->fillScreen(BLACK);
  buildPalette(curPalette, brightnessPct);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_mac(WIFI_IF_STA, custom_mac);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  delay(100);
  tft->fillScreen(BLACK);
  drawTopHud();
  tft->setTextSize(1);
  tft->setTextColor(palette[15], BLACK);
  tft->setCursor(96, 124);
  tft->print("WAITING FOR LINK...");
  Serial.printf("%d x %d | mac=%s\n", tft->width(), tft->height(), WiFi.macAddress().c_str());
  Serial.println("RX ready (1x BOOT=palette, 2x BOOT=2x zoom, Hold BOOT=edge mode, Pot on GPIO6/7)");
}

void loop() {
  handleButton();
  readPotentiometer();

  static uint32_t lastLog = 0;
  if (millis() - lastLog > 1000) {
    lastLog = millis();
    if (drawnFrames != lastFps || rxPackets != lastPkts) {
      lastFps  = drawnFrames;
      lastPkts = rxPackets;
      hudDirty = true;
    }
    Serial.printf("[WRIST] fps=%lu | pkts=%lu | mode=%s/%s/%s | brt=%u%% | thr=%d | pot=%d | trk=%d\n",
                  (unsigned long)lastFps, (unsigned long)lastPkts,
                  palNames[curPalette], edgeMode ? "EDG" : "RAW",
                  zoomMode ? "2X" : "1X", brightnessPct, edgeThreshold,
                  (int)potSmooth, motionActive ? 1 : 0);
    rxPackets = 0;
    badLenPkts = 0;
    rxFrames = 0;
    drawnFrames = 0;
  }

  drawTopHud();

  if (!frameReady) return;
  int rb;
  portENTER_CRITICAL(&mux);
  rb = readyBuf;
  drawingBuf = rb;
  frameReady = false;
  portEXIT_CRITICAL(&mux);

  const uint8_t *packed = bitmap[rb];
  for (int i = 0; i < FRAME_BYTES; i++) {
    curGray[i * 2]     = packed[i] >> 4;
    curGray[i * 2 + 1] = packed[i] & 15;
  }

  updateMotionTracker();

  if (!zoomMode) {
    // 1x view: draw only below the static HUD bar
    for (int y = HUD_H_CAM; y < IMG_H; y++) {
      for (int x = 0; x < IMG_W; x++) {
        uint8_t px = curGray[y * IMG_W + x];
        if (edgeMode && x > 0 && x < IMG_W - 1 && y > 0 && y < IMG_H - 1) {
          int gx = abs((int)curGray[y * IMG_W + (x + 1)] - (int)curGray[y * IMG_W + (x - 1)]);
          int gy = abs((int)curGray[(y + 1) * IMG_W + x] - (int)curGray[(y - 1) * IMG_W + x]);
          int edge = gx + gy;
          px = constrain((px >> 2) + (edge > edgeThreshold ? edge * 2 : 0), 0, 15);
        }
        uint16_t c = palette[px];
        rowBuffer[x * 2]     = c;
        rowBuffer[x * 2 + 1] = c;
      }
      memcpy(&rowBuffer[IMG_W * SCALE], rowBuffer, IMG_W * SCALE * sizeof(uint16_t));
      tft->draw16bitRGBBitmap(0, y * SCALE, rowBuffer, IMG_W * SCALE, SCALE);
    }
    drawMotionBracket();
  } else {
    // 2x center zoom: crop 80x60 from center (x: 40..119, y: 30..89), draw each pixel as 4x4
    const int startX = 40;
    const int startY = 30 + (HUD_H_CAM / 2); // 36 -> starts right at y = 24 px below HUD
    for (int sy = startY; sy < 90; sy++) {
      for (int sx = 0; sx < 80; sx++) {
        int x = startX + sx;
        int y = sy;
        uint8_t px = curGray[y * IMG_W + x];
        if (edgeMode && x > 0 && x < IMG_W - 1 && y > 0 && y < IMG_H - 1) {
          int gx = abs((int)curGray[y * IMG_W + (x + 1)] - (int)curGray[y * IMG_W + (x - 1)]);
          int gy = abs((int)curGray[(y + 1) * IMG_W + x] - (int)curGray[(y - 1) * IMG_W + x]);
          int edge = gx + gy;
          px = constrain((px >> 2) + (edge > edgeThreshold ? edge * 2 : 0), 0, 15);
        }
        uint16_t c = palette[px];
        int ox = sx * 4;
        rowBuffer[ox] = rowBuffer[ox + 1] = rowBuffer[ox + 2] = rowBuffer[ox + 3] = c;
      }
      int outY = (sy - 30) * 4;
      memcpy(&rowBuffer[320], rowBuffer, 320 * sizeof(uint16_t));
      tft->draw16bitRGBBitmap(0, outY,     rowBuffer, 320, 2);
      tft->draw16bitRGBBitmap(0, outY + 2, rowBuffer, 320, 2);
    }
  }

  drawingBuf = -1;
  drawnFrames++;
  lastFrameMs = millis();
}
#include <riss_inferencing.h>
#include "esp_camera.h"
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_NeoMatrix.h>

// ============================================================
// Edge Impulse – minimum confidence threshold for detections
// ============================================================
#define CONFIDENCE_THRESHOLD 0.1f

namespace {
  static float ei_image_buffer[EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3];
}

// ── OLED ──────────────────────────────────────────────────────────────────
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define PIN_QWIIC_SDA   2
#define PIN_QWIIC_SCL   1

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ── LED-Matrix ────────────────────────────────────────────────────────────
#define MATRIX_PIN     14
#define MATRIX_WIDTH   12
#define MATRIX_HEIGHT   8
#define MATRIX_BRIGHTNESS 20

Adafruit_NeoMatrix matrix = Adafruit_NeoMatrix(
  MATRIX_WIDTH, MATRIX_HEIGHT, MATRIX_PIN,
  NEO_MATRIX_TOP + NEO_MATRIX_LEFT + NEO_MATRIX_ROWS + NEO_MATRIX_ZIGZAG,
  NEO_GRB + NEO_KHZ800
);

// ── Tunable settings ──────────────────────────────────────────────────────
#define SIGN_HOLD_DURATION_MS     3000
#define SIGN_ROTATION_INTERVAL_MS 1200

// ── Serial frame header (optional downstream logging) ────────────────────
const uint8_t FRAME_HEADER[] = {0x46, 0x52, 0x41, 0x4D};

// ── Bitmaps ───────────────────────────────────────────────────────────────
const uint16_t bitmap_sign_stopp[] = {
  0x0,    0x0,    0x0,    0x0,    0x0,    0xce79, 0xce79, 0x0,    0x0,    0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xce79, 0x0,    0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xf800, 0xf800, 0xce79, 0x0,    0x0,    0x0,
  0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xce79, 0x0,    0x0,
  0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xce79, 0x0,    0x0,
  0x0,    0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xf800, 0xf800, 0xce79, 0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0xce79, 0xf800, 0xf800, 0xce79, 0x0,    0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0x0,    0xce79, 0xce79, 0x0,    0x0,    0x0,    0x0,    0x0,
};

const uint16_t bitmap_sign_yield[] = {
  0x0,    0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0x0,
  0x0,    0x0,    0xf800, 0xce79, 0xce79, 0xce79, 0xce79, 0xce79, 0xce79, 0xf800, 0x0,    0x0,
  0x0,    0x0,    0xf800, 0xce79, 0xce79, 0xce79, 0xce79, 0xce79, 0xce79, 0xf800, 0x0,    0x0,
  0x0,    0x0,    0x0,    0xf800, 0xce79, 0xce79, 0xce79, 0xce79, 0xf800, 0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0xf800, 0xf800, 0xce79, 0xce79, 0xf800, 0xf800, 0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0xf800, 0xce79, 0xce79, 0xf800, 0x0,    0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0x0,    0xf800, 0xf800, 0x0,    0x0,    0x0,    0x0,    0x0,
  0x0,    0x0,    0x0,    0x0,    0x0,    0xf800, 0xf800, 0x0,    0x0,    0x0,    0x0,    0x0,
};

const uint16_t bitmap_sign_pedestrian_crossing[] = {
  0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,   0x13,   0xffff, 0xffff, 0x13,
  0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,   0x13,
};

const uint16_t bitmap_idle[] = {
  0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000,
  0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010,
  0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000,
  0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010,
  0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000,
  0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010,
  0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000,
  0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010, 0x0000, 0x0010,
};

// ── Sign registry ─────────────────────────────────────────────────────────
// Order: stop | give_way | pedestrian_crossing
#define NUM_SIGNS 3

const uint16_t* signBitmaps[NUM_SIGNS] = {
  bitmap_sign_stopp,
  bitmap_sign_yield,
  bitmap_sign_pedestrian_crossing,
};

// ── Detection flags (reset each inference cycle) ─────────────────────────
bool detectedFlags[NUM_SIGNS] = {false, false, false};

// Must match Edge Impulse model class names exactly
const char* signLabels[NUM_SIGNS] = {
  "stop",
  "give_way",
  "pedestrian_crossing",
};

// ── Hold timers & rotation state ──────────────────────────────────────────
unsigned long lastDetectedAt[NUM_SIGNS]  = {0, 0, 0};
int           currentRotationSlot        = 0;
unsigned long lastRotationSwitchAt       = 0;

// ============================================================
// setup
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("\n\n--- ESP32-CAM + Edge Impulse + LED Matrix ---");

  // Init OLED display via I2C
  Wire.begin(PIN_QWIIC_SDA, PIN_QWIIC_SCL);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  display.setRotation(2);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.println("Initializing...");
  display.display();

  // Init LED matrix
  matrix.begin();
  matrix.setBrightness(MATRIX_BRIGHTNESS);
  matrix.setTextWrap(false);
  matrix.clear();
  matrix.show();

  // Check PSRAM (required for camera framebuffer)
  if (!psramFound()) {
    Serial.println("[ERROR] No PSRAM!");
    display.println("No PSRAM!");
    display.display();
    while (true) delay(1000);
  }

  // Configure camera (96x96 RGB565, PSRAM framebuffer)
  camera_config_t config;
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sccb_sda  = SIOD_GPIO_NUM;
  config.pin_sccb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_RGB565;
  config.frame_size    = FRAMESIZE_96X96;
  config.jpeg_quality  = 12;
  config.fb_count      = 2;
  config.fb_location   = CAMERA_FB_IN_PSRAM;
  config.grab_mode     = CAMERA_GRAB_WHEN_EMPTY;

  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("[ERROR] Camera init failed!");
    display.println("Camera error!");
    display.display();
    return;
  }

  display.println("Ready.");
  display.display();
  Serial.println("Setup complete.");
}

// ============================================================
// Helper functions – Camera & Inference
// ============================================================

// Callback for Edge Impulse signal: copies pixel data from buffer
static int get_signal_data(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    out_ptr[i] = ei_image_buffer[offset + i];
  }
  return EIDSP_OK;
}

// Convert camera RGB565 frame to normalized float array for EI model (with 90° rotation fix)
void feedImageToModel(camera_fb_t* fb) {
  uint16_t *buf = (uint16_t *)fb->buf;
  const int W = 96, H = 96;

  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      int source_x  = (H - 1) - y;
      int source_y  = x;
      int i         = y * W + x;
      int source_ix = source_y * W + source_x;

      uint16_t pixel = buf[source_ix];
      pixel = (pixel >> 8) | (pixel << 8);

      uint8_t r = (pixel >> 8) & 0xF8;
      uint8_t g = (pixel >> 3) & 0xFC;
      uint8_t b = (pixel << 3) & 0xF8;

      ei_image_buffer[i * 3 + 0] = r / 255.0f;
      ei_image_buffer[i * 3 + 1] = g / 255.0f;
      ei_image_buffer[i * 3 + 2] = b / 255.0f;
    }
  }
}

// ============================================================
// Helper functions – OLED display
// ============================================================

// Draw downscaled camera preview (96x96 → 64x64) on OLED left side
void drawImage(camera_fb_t* fb) {
  const int srcW = 96, srcH = 96, tgtW = 64, tgtH = 64;
  for (int y = 0; y < tgtH; y++) {
    for (int x = 0; x < tgtW; x++) {
      int sx = x * srcW / tgtW;
      int sy = y * srcH / tgtH;
      uint16_t *buf = (uint16_t *)fb->buf;
      uint16_t pixel = buf[sy * srcW + sx];
      pixel = (pixel >> 8) | (pixel << 8);
      uint8_t brightness = (pixel >> 8) & 0xF8;
      display.drawPixel(x, y, brightness > 128 ? WHITE : BLACK);
    }
  }
}

// Overlay bounding boxes on the OLED camera preview
void drawBoundingBoxes(ei_impulse_result_t& result) {
  for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
    auto bb = result.bounding_boxes[ix];
    if (bb.value < CONFIDENCE_THRESHOLD) continue;
    int x = bb.x     * 64 / EI_CLASSIFIER_INPUT_WIDTH;
    int y = bb.y     * 64 / EI_CLASSIFIER_INPUT_HEIGHT;
    int w = bb.width  * 64 / EI_CLASSIFIER_INPUT_WIDTH;
    int h = bb.height * 64 / EI_CLASSIFIER_INPUT_HEIGHT;
    display.drawRect(x, y, w, h, WHITE);
    display.setTextSize(1);
    display.setTextColor(WHITE, BLACK);
    display.setCursor(x, y > 8 ? y - 8 : y + 1);
    display.print(bb.label);
  }
}

// Show detection labels + confidence bars on the OLED right side
void drawDetectionList(ei_impulse_result_t& result) {
  display.setTextSize(1);
  display.setTextColor(WHITE, BLACK);
  int yPos = 0, shown = 0;

  for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
    auto bb = result.bounding_boxes[ix];
    if (bb.value < CONFIDENCE_THRESHOLD) continue;
    if (yPos > 44) break;

    display.setCursor(66, yPos);
    display.print(bb.label);

    int barWidth = (int)(bb.value * 48);
    display.fillRect(66, yPos + 8, barWidth, 6, WHITE);
    display.drawRect(66, yPos + 8, 48,       6, WHITE);
    yPos += 19;
    shown++;
  }

  if (shown == 0) {
    display.setCursor(66, 24); display.print("No");
    display.setCursor(66, 34); display.print("detection");
  }
}

// ============================================================
// Map inference bounding boxes to per-sign detection flags
// ============================================================
void updateDetectionFlags(ei_impulse_result_t& result) {
  // Reset all flags
  for (int i = 0; i < NUM_SIGNS; i++) detectedFlags[i] = false;

  for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
    auto bb = result.bounding_boxes[ix];
    if (bb.value < CONFIDENCE_THRESHOLD) continue;

    for (int i = 0; i < NUM_SIGNS; i++) {
      if (strcmp(bb.label, signLabels[i]) == 0) {
        detectedFlags[i] = true;
        break;
      }
    }
  }
}

// ============================================================
// LED matrix rotation: show active signs, cycle if multiple
// ============================================================
void updateMatrix() {
  unsigned long now = millis();

  // Refresh hold timers for detected signs
  for (int i = 0; i < NUM_SIGNS; i++) {
    if (detectedFlags[i]) lastDetectedAt[i] = now;
  }

  // Build list of currently active signs (detected within hold window)
  int activeSigns[NUM_SIGNS];
  int activeSignCount = 0;

  for (int i = 0; i < NUM_SIGNS; i++) {
    bool wasEverDetected       = (lastDetectedAt[i] > 0);
    bool holdTimerStillRunning = (now - lastDetectedAt[i]) < SIGN_HOLD_DURATION_MS;
    if (wasEverDetected && holdTimerStillRunning) {
      activeSigns[activeSignCount++] = i;
    }
  }

  // No active sign → show idle pattern
  if (activeSignCount == 0) {
    matrix.drawRGBBitmap(0, 0, bitmap_idle, MATRIX_WIDTH, MATRIX_HEIGHT);
    matrix.show();
    return;
  }

  // Advance rotation slot if interval elapsed
  if (activeSignCount > 1) {
    if ((now - lastRotationSwitchAt) >= SIGN_ROTATION_INTERVAL_MS) {
      currentRotationSlot  = (currentRotationSlot + 1) % activeSignCount;
      lastRotationSwitchAt = now;
    }
  } else {
    currentRotationSlot  = 0;
    lastRotationSwitchAt = now;
  }

  // Display current sign bitmap
  int idx = activeSigns[currentRotationSlot];
  matrix.drawRGBBitmap(0, 0, signBitmaps[idx], MATRIX_WIDTH, MATRIX_HEIGHT);
  matrix.show();
}

// ============================================================
// loop
// ============================================================
void loop() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("[ERROR] No camera frame");
    return;
  }

  // Feed camera frame into EI input buffer
  feedImageToModel(fb);

  // Prepare signal and run inference
  signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3;
  signal.get_data     = &get_signal_data;

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);

  if (err == EI_IMPULSE_OK) {
    // Update detection flags (drives LED matrix)
    updateDetectionFlags(result);

    // Print detections to serial
    for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
      auto bb = result.bounding_boxes[ix];
      if (bb.value < CONFIDENCE_THRESHOLD) continue;
      Serial.printf("Label: %s | Confidence: %.2f | x:%u y:%u w:%u h:%u\n",
        bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
    }
  } else {
    Serial.printf("[ERROR] Inference failed: %d\n", err);
  }

  // Update OLED: camera preview + bounding boxes + detection list
  display.clearDisplay();
  drawImage(fb);
  drawBoundingBoxes(result);
  drawDetectionList(result);
  display.display();

  // Update LED matrix sign display
  updateMatrix();

  // Send frame marker and release camera buffer
  Serial.write(FRAME_HEADER, 4);
  esp_camera_fb_return(fb);
}
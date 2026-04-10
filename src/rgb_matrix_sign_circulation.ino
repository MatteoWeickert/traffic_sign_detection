#include <Adafruit_NeoPixel.h>
#include <Adafruit_NeoMatrix.h>
#include <Adafruit_GFX.h>

// ── Edge Impulse model & camera ────────────────────────────────────────────
#include <riss_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"

// ── senseBox Eye camera pins (ESP32-S3) ────────────────────────────────────
#define PWDN_GPIO_NUM   46
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5
#define Y9_GPIO_NUM     16
#define Y8_GPIO_NUM     17
#define Y7_GPIO_NUM     18
#define Y6_GPIO_NUM     12
#define Y5_GPIO_NUM     10
#define Y4_GPIO_NUM      8
#define Y3_GPIO_NUM      9
#define Y2_GPIO_NUM     11
#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define PCLK_GPIO_NUM   13

// ── Pin & matrix config ────────────────────────────────────────────────────
#define MATRIX_PIN    14
#define MATRIX_WIDTH  12
#define MATRIX_HEIGHT  8

Adafruit_NeoMatrix matrix = Adafruit_NeoMatrix(
  MATRIX_WIDTH, MATRIX_HEIGHT, MATRIX_PIN,
  NEO_MATRIX_TOP + NEO_MATRIX_LEFT + NEO_MATRIX_ROWS + NEO_MATRIX_ZIGZAG,
  NEO_GRB + NEO_KHZ800
);

// ── Tunable settings ───────────────────────────────────────────────────────

// How long a sign stays displayed after the last positive detection (ms).
// Covers brief occlusion and the sign leaving the camera frame.
#define SIGN_HOLD_DURATION_MS     3000

// How long each sign is shown before rotating to the next (ms).
// Only relevant when multiple signs are active at the same time.
// All signs get the same display time — no priority.
#define SIGN_ROTATION_INTERVAL_MS 1200

// Matrix brightness (0–255). Keep low to save power on a bike.
#define MATRIX_BRIGHTNESS 20

// Inference interval (ms). 1000 = 1 FPS. Decrease for faster detection.
#define INFERENCE_INTERVAL_MS 1000

// ── Bitmaps ────────────────────────────────────────────────────────────────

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

// Idle image shown when no signs are active — for debugging only.
// Dim blue checkerboard: clearly not a sign, confirms the matrix is alive.
// For production: remove this bitmap and replace step 4 with matrix.clear().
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

// ── Sign registry ──────────────────────────────────────────────────────────
// To add a new sign: add its bitmap above, then add one entry in each array below.
// Order here does not imply any priority — all active signs rotate equally.
#define NUM_SIGNS 3

const uint16_t* signBitmaps[NUM_SIGNS] = {
  bitmap_sign_stopp,
  bitmap_sign_yield,
  bitmap_sign_pedestrian_crossing,
};

// ── Detection state ────────────────────────────────────────────────────────
// Set by the LLM each cycle. true = sign was detected in the latest camera image.
bool llmDetected_stopp              = false;
bool llmDetected_yield              = false;
bool llmDetected_pedestrianCrossing = false;

// Parallel array matching signBitmaps[] — points to each LLM detection boolean.
// Keeps the loop generic: adding a new sign needs no logic changes, only new entries above.
bool* llmDetectionFlags[NUM_SIGNS] = {
  &llmDetected_stopp,
  &llmDetected_yield,
  &llmDetected_pedestrianCrossing,
};

// Timestamp of the last positive detection per sign (ms since boot).
// A sign stays active while: now - lastDetectedAt[i] < SIGN_HOLD_DURATION_MS.
// Initialised to 0 — the wasEverDetected guard below prevents false activation on boot.
unsigned long lastDetectedAt[NUM_SIGNS] = {0, 0, 0};

// ── Rotation state ─────────────────────────────────────────────────────────
// Which slot in the current activeSigns[] list is on screen right now.
int currentRotationSlot = 0;

// Timestamp of the last rotation switch, used to enforce equal display intervals.
unsigned long lastRotationSwitchAt = 0;

// ── Camera config ──────────────────────────────────────────────────────────
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS  320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS  240
#define EI_CAMERA_FRAME_BYTE_SIZE        3

static bool ei_camera_initialized = false;
static uint8_t *snapshot_buf = nullptr;
static unsigned long lastInferenceAt = 0;

static camera_config_t camera_config = {
    .pin_pwdn  = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk  = XCLK_GPIO_NUM,
    .pin_sccb_sda = SIOD_GPIO_NUM,
    .pin_sccb_scl = SIOC_GPIO_NUM,
    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href  = HREF_GPIO_NUM,
    .pin_pclk  = PCLK_GPIO_NUM,
    .xclk_freq_hz = 20000000,
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size   = FRAMESIZE_QVGA,   // 320×240
    .jpeg_quality = 12,
    .fb_count     = 1,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_WHEN_EMPTY,
};

bool ei_camera_init(void) {
    if (ei_camera_initialized) return true;

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x\n", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);

    ei_camera_initialized = true;
    return true;
}

bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    if (!ei_camera_initialized) {
        Serial.println("ERR: Camera not initialized");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("ERR: Camera capture failed");
        return false;
    }

    bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, out_buf);
    esp_camera_fb_return(fb);

    if (!converted) {
        Serial.println("ERR: JPEG to RGB888 conversion failed");
        return false;
    }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS)
        || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        ei::image::processing::crop_and_interpolate_rgb888(
            out_buf,
            EI_CAMERA_RAW_FRAME_BUFFER_COLS,
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
            out_buf,
            img_width,
            img_height);
    }

    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        // Swap BGR to RGB (esp32-camera quirk)
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16)
                            + (snapshot_buf[pixel_ix + 1] << 8)
                            + snapshot_buf[pixel_ix];
        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
    return 0;
}

// ── setup ──────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(5000);  // Give USB-CDC time to enumerate before doing anything else
  Serial.println("=== senseBox Eye starting ===");
  Serial.printf("Free heap: %u bytes\n", ESP.getFreeHeap());
  Serial.printf("PSRAM size: %u bytes\n", ESP.getPsramSize());
  Serial.printf("Free PSRAM: %u bytes\n", ESP.getFreePsram());

  // Matrix first — this is safe and gives visual feedback
  matrix.setBrightness(MATRIX_BRIGHTNESS);
  matrix.setTextWrap(false);
  matrix.begin();
  matrix.clear();
  matrix.show();
  Serial.println("Matrix initialized.");

  // Initialize camera for inference
  if (ESP.getPsramSize() == 0) {
    Serial.println("WARNING: No PSRAM detected! Camera needs PSRAM.");
    Serial.println("Skipping camera init — running without detections.");
  } else {
    Serial.println("Initializing camera...");
    if (!ei_camera_init()) {
      Serial.println("ERR: Camera init failed — detections disabled");
    } else {
      Serial.println("Camera initialized successfully.");
    }
  }

  Serial.println("Setup complete. Entering loop...");
}

// ── Model inference ─────────────────────────────────────────────────────────
// Captures a camera frame, runs Edge Impulse object detection, and sets
// the llmDetected_* flags based on detected bounding boxes.
// Only runs at INFERENCE_INTERVAL_MS cadence; between calls the previous
// detection flags are kept unchanged so the display loop stays smooth.
void readLLMDetections() {
  unsigned long now = millis();

  // Only run inference at the configured frame rate (default 1 FPS)
  if (now - lastInferenceAt < INFERENCE_INTERVAL_MS) {
    return;  // keep previous flags
  }
  lastInferenceAt = now;

  // Reset flags for this inference cycle
  llmDetected_stopp              = false;
  llmDetected_yield              = false;
  llmDetected_pedestrianCrossing = false;

  if (!ei_camera_initialized) return;

  // Allocate RGB888 buffer for the captured frame
  snapshot_buf = (uint8_t *)malloc(
      EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE);
  if (snapshot_buf == nullptr) {
    Serial.println("ERR: Failed to allocate snapshot buffer");
    return;
  }

  // Capture and resize to model input dimensions
  if (!ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH,
                         (size_t)EI_CLASSIFIER_INPUT_HEIGHT,
                         snapshot_buf)) {
    free(snapshot_buf);
    snapshot_buf = nullptr;
    return;
  }

  // Build signal from the captured image
  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  // Run the classifier
  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  if (err != EI_IMPULSE_OK) {
    Serial.printf("ERR: Classifier failed (%d)\n", err);
    free(snapshot_buf);
    snapshot_buf = nullptr;
    return;
  }

  // Map detected bounding boxes to sign flags
  int detectionCount = 0;
  for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
    if (bb.value == 0) continue;
    detectionCount++;

    if (strcmp(bb.label, "stop") == 0) {
      llmDetected_stopp = true;
    } else if (strcmp(bb.label, "give_way") == 0) {
      llmDetected_yield = true;
    } else if (strcmp(bb.label, "pedestrian_crossing") == 0) {
      llmDetected_pedestrianCrossing = true;
    }
  }

  // Print inference summary every cycle
  Serial.printf("[%lums] Inference done (%d ms) — %d object(s) detected",
                now, result.timing.classification, detectionCount);
  if (detectionCount == 0) {
    Serial.println(": (none)");
  } else {
    Serial.println(":");
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
      ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
      if (bb.value == 0) continue;
      Serial.printf("  -> %s  conf=%.2f  [x:%u y:%u w:%u h:%u]\n",
                    bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
    }
  }

  free(snapshot_buf);
  snapshot_buf = nullptr;
}

// ── loop ───────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── Step 1: Get latest detections from the LLM ──────────────────────────
  readLLMDetections();

  // ── Step 2: Refresh hold timers for any sign detected this cycle ─────────
  // Each positive detection resets that sign's countdown to the full hold duration.
  for (int i = 0; i < NUM_SIGNS; i++) {
    if (*llmDetectionFlags[i]) {
      lastDetectedAt[i] = now;
    }
  }

  // ── Step 3: Build a list of currently active signs ───────────────────────
  // A sign is active if it has been seen at least once AND its hold timer
  // has not yet expired. All qualifying signs are included — no cap, no priority.
  int activeSigns[NUM_SIGNS];
  int activeSignCount = 0;

  for (int i = 0; i < NUM_SIGNS; i++) {
    bool wasEverDetected       = (lastDetectedAt[i] > 0);
    bool holdTimerStillRunning = (now - lastDetectedAt[i]) < SIGN_HOLD_DURATION_MS;

    if (wasEverDetected && holdTimerStillRunning) {
      activeSigns[activeSignCount] = i;
      activeSignCount++;
    }
  }

  // ── Step 4: No active signs — show idle image ────────────────────────────
  // For production: replace the drawRGBBitmap call with matrix.clear().
  if (activeSignCount == 0) {
    matrix.drawRGBBitmap(0, 0, bitmap_idle, MATRIX_WIDTH, MATRIX_HEIGHT);
    matrix.show();
    return;
  }

  // ── Step 5: Advance rotation if the display interval has elapsed ─────────
  // Every sign gets the same SIGN_ROTATION_INTERVAL_MS on screen — no priority.
  // With only one active sign the slot stays at 0 and never advances.
  if (activeSignCount > 1) {
    bool intervalElapsed = (now - lastRotationSwitchAt) >= SIGN_ROTATION_INTERVAL_MS;

    if (intervalElapsed) {
      // Wrap within however many signs are currently active.
      currentRotationSlot  = (currentRotationSlot + 1) % activeSignCount;
      lastRotationSwitchAt = now;
    }
  } else {
    // Single active sign — reset so rotation starts cleanly if a second sign appears.
    currentRotationSlot  = 0;
    lastRotationSwitchAt = now;
  }

  // ── Step 6: Draw the sign currently in the rotation slot ─────────────────
  int signIndexToDisplay = activeSigns[currentRotationSlot];
  matrix.drawRGBBitmap(0, 0, signBitmaps[signIndexToDisplay], MATRIX_WIDTH, MATRIX_HEIGHT);
  matrix.show();
}

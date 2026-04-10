#include <Adafruit_NeoPixel.h>
#include <Adafruit_NeoMatrix.h>
#include <Adafruit_GFX.h>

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

// ── setup ──────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  matrix.setBrightness(MATRIX_BRIGHTNESS);
  matrix.setTextWrap(false);
  matrix.begin();
  matrix.clear();
  matrix.show();
}

// ── loop ───────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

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

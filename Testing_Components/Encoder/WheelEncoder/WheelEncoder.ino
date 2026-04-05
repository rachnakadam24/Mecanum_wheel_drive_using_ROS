// ============================================================
//  WheelEncoder.ino
//  AS5600 Magnetic Encoder — Distance & Speed Tracker
//  Target: ESP32-S3-WROOM-1
//  Library: AS5600 by Rob Tillaart (install via Library Manager)
// ============================================================

#include <Wire.h>
#include <AS5600.h>

// ============================================================
//  CONFIGURATION — Edit these to match your setup
// ============================================================

// I2C Pins (ESP32-S3 defaults)
#define SDA_PIN         8
#define SCL_PIN         9

// Wheel
#define WHEEL_DIAMETER_MM   96.0f      // mm

// Polling
#define POLL_INTERVAL_MS    10         // ms — how often we read the sensor

// Direction
// Set to 1 if forward is increasing angle, -1 to flip
#define DIRECTION_SIGN      1

// Speed smoothing — number of samples for rolling average (1 = no smoothing)
#define SPEED_SMOOTH_SAMPLES  5

// ============================================================
//  WheelOdometry Class
// ============================================================

class WheelOdometry {
public:

  // ---- Constants derived from config ----------------------
  const float WHEEL_CIRCUMFERENCE_MM = PI * WHEEL_DIAMETER_MM;
  const float MM_PER_STEP            = (PI * WHEEL_DIAMETER_MM) / 4096.0f;
  const float M_PER_STEP             = MM_PER_STEP / 1000.0f;

  // ---- State ----------------------------------------------
  float  totalDistanceM   = 0.0f;   // meters, +ve forward / -ve backward
  float  speedMps         = 0.0f;   // meters per second
  float  speedKph         = 0.0f;   // km/h
  int16_t lastDelta        = 0;      // last raw step delta (for debug)

  // ---------------------------------------------------------
  void begin() {
    _previousAngle   = -1;
    _totalDistanceM  = 0.0f;
    _smoothIdx       = 0;
    _smoothCount     = 0;
    for (int i = 0; i < SPEED_SMOOTH_SAMPLES; i++) _speedBuffer[i] = 0.0f;
  }

  // Call this every POLL_INTERVAL_MS with the raw angle (0–4095)
  void update(uint16_t rawAngle) {
    if (_previousAngle < 0) {
      // First reading — just store, no delta yet
      _previousAngle = rawAngle;
      return;
    }

    // --- Step 1: Compute raw delta -----------------------
    int16_t delta = (int16_t)rawAngle - (int16_t)_previousAngle;

    // --- Step 2: Wraparound correction -------------------
    if (delta >  2048) delta -= 4096;
    if (delta < -2048) delta += 4096;\

    // Ignore tiny noise when wheel is stationary
    if (abs(delta) < 2) delta = 0;

    // --- Step 3: Apply direction sign --------------------
    delta *= DIRECTION_SIGN;

    lastDelta = delta;

    // --- Step 4: Accumulate distance ---------------------
    float incrementM  = delta * M_PER_STEP;
    _totalDistanceM  += incrementM;
    totalDistanceM    = _totalDistanceM;

    // --- Step 5: Compute instantaneous speed -------------
    // distance this tick (m) / time per tick (s)
    float instantSpeedMps = (delta * M_PER_STEP) / (POLL_INTERVAL_MS / 1000.0f);

    // Rolling average for smoothing
    _speedBuffer[_smoothIdx] = instantSpeedMps;
    _smoothIdx = (_smoothIdx + 1) % SPEED_SMOOTH_SAMPLES;
    if (_smoothCount < SPEED_SMOOTH_SAMPLES) _smoothCount++;

    float sum = 0.0f;
    for (int i = 0; i < _smoothCount; i++) sum += _speedBuffer[i];
    speedMps = sum / _smoothCount;
    speedKph = speedMps * 3.6f;

    // --- Step 6: Store for next iteration ----------------
    _previousAngle = rawAngle;
  }

  // Reset distance only (keeps speed running)
  void resetDistance() {
    _totalDistanceM = 0.0f;
    totalDistanceM  = 0.0f;
  }

  // Full reset
  void reset() {
    begin();
    totalDistanceM = 0.0f;
    speedMps       = 0.0f;
    speedKph       = 0.0f;
  }

private:
  int32_t _previousAngle    = -1;
  float   _totalDistanceM   = 0.0f;
  float   _speedBuffer[SPEED_SMOOTH_SAMPLES];
  int     _smoothIdx        = 0;
  int     _smoothCount      = 0;
};

// ============================================================
//  Globals
// ============================================================

AS5600      encoder;
WheelOdometry odometry;

unsigned long lastPollTime    = 0;
unsigned long lastPrintTime   = 0;
#define PRINT_INTERVAL_MS  200   // Print to Serial every 200ms

// ============================================================
//  Setup
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);   // 400kHz Fast Mode I2C

  encoder.begin();
  encoder.setDirection(AS5600_CLOCK_WISE);  // adjust if needed

  if (!encoder.isConnected()) {
    Serial.println("[ERROR] AS5600 not detected! Check wiring.");
    while (true) delay(1000);
  }

  odometry.begin();

  Serial.println("====================================");
  Serial.println("  AS5600 Wheel Odometry — Ready");
  Serial.printf ("  Wheel diameter  : %.1f mm\n", WHEEL_DIAMETER_MM);
  Serial.printf ("  Circumference   : %.2f mm\n", (float)(PI * WHEEL_DIAMETER_MM));
  Serial.printf ("  mm per step     : %.5f mm\n", (float)(PI * WHEEL_DIAMETER_MM / 4096.0f));
  Serial.printf ("  Poll interval   : %d ms\n",   POLL_INTERVAL_MS);
  Serial.println("====================================\n");
}

// ============================================================
//  Loop
// ============================================================

void loop() {
  unsigned long now = millis();

  // ---- Poll encoder every POLL_INTERVAL_MS ---------------
  if (now - lastPollTime >= POLL_INTERVAL_MS) {
    lastPollTime = now;

    uint16_t raw = encoder.rawAngle();   // 0–4095
    odometry.update(raw);
  }

  // ---- Print results every PRINT_INTERVAL_MS -------------
  if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
    lastPrintTime = now;

    Serial.printf("Distance: %+.4f m  |  Speed: %+.3f m/s  (%+.2f km/h)  |  Delta: %+d steps\n",
      odometry.totalDistanceM,
      odometry.speedMps,
      odometry.speedKph,
      odometry.lastDelta
    );
  }

  // ---- Optional: Reset distance on 'r' in Serial ---------
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      odometry.resetDistance();
      Serial.println("[RESET] Distance reset to 0.");
    }
  }
}

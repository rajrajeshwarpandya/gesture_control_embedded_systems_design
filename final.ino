/*
 * ============================================================================
 * ESP32 Gesture Glove - BLE AirMouse (Heavily Commented Beginner Edition)
 * ============================================================================
 *
 * HOW IT WORKS:
 *   - 3 Flex Sensors (Thumb, Index, Middle) act as variable resistors:
 *     bending a finger increases its resistance, which the ESP32 reads as a
 *     voltage change via its Analog-to-Digital Converter (ADC).
 *   - 1 MPU6050 Motion Sensor (IMU) communicates over I2C to measure hand
 *     rotation (gyroscope -> cursor movement) and tilt angle (accelerometer -> scroll).
 *   - The ESP32 sends standard Bluetooth Low Energy (BLE) Mouse commands
 *     to your PC/Mac/Phone just like a wireless mouse.
 *
 * GESTURE CHEAT SHEET:
 *   - Move Cursor:   Move hand with all fingers relaxed
 *   - Left Click:    Bend Index finger (> 140 kOhm); quick double-tap = double click
 *   - Right Click:   Bend Middle finger (> 170 kOhm)
 *   - Double Click:  Bend Thumb + Index together
 *   - Middle Drag:   Bend Index + Middle together (holds Middle Mouse Button)
 *   - Scroll:        Bend Thumb + Middle together and tilt hand up/down
 *   - Right Drag:    Bend Thumb + Index + Middle into a fist (holds Right Mouse Button)
 *
 * WIRING:
 *   - MPU6050: SDA -> GPIO 21, SCL -> GPIO 22, VCC -> 3.3V, GND -> GND
 *   - Flex Sensor Voltage Divider (for each finger):
 *       3.3V ---> [Flex Sensor] ---> GPIO Pin ---> [68kOhm Resistor] ---> GND
 *       Thumb:  GPIO 35 (active)
 *       Index:  GPIO 32 (active)
 *       Middle: GPIO 33 (active)
 *       Ring:   GPIO 25 (wired/declared, unused in gestures)
 *       Pinky:  GPIO 26 (wired/declared, unused in gestures)
 *   - Status LED: GPIO 2 (built-in blue LED: blinks = waiting, solid = connected)
 */

#include <Wire.h>      // Arduino library for I2C communication (talks to MPU6050)
#include <BleMouse.h>  // Library that turns the ESP32 into a Bluetooth LE Mouse

// ============================================================================
// 1. PIN CONFIGURATION
// ============================================================================
// Default hardware I2C pins on most ESP32 development boards:
#define I2C_SDA_PIN             21  // Serial Data line (carries data between ESP32 & MPU6050)
#define I2C_SCL_PIN             22  // Serial Clock line (synchronizes I2C data timing)

#define NUM_FLEX_SENSORS        5   // Total number of flex sensor slots defined in arrays
#define PIN_FLEX_THUMB          35  // Finger 0: Thumb  (ADC1_CH7 - input-only analog pin, active)
#define PIN_FLEX_INDEX          32  // Finger 1: Index  (ADC1_CH4 - analog pin, active)
#define PIN_FLEX_MIDDLE         33  // Finger 2: Middle (ADC1_CH5 - analog pin, active)
#define PIN_FLEX_RING           25  // Finger 3: Ring   (ADC2_CH8 - declared, not used in gestures)
#define PIN_FLEX_PINKY          26  // Finger 4: Pinky  (ADC2_CH9 - declared, not used in gestures)
// Note: Active sensors use ADC1 pins (32, 33, 35) because ADC1 works reliably alongside wireless radios.

// Lookup array mapping finger index (0..4) to its GPIO pin number
const int flexPins[NUM_FLEX_SENSORS] = {
  PIN_FLEX_THUMB,   // Index 0
  PIN_FLEX_INDEX,   // Index 1
  PIN_FLEX_MIDDLE,  // Index 2
  PIN_FLEX_RING,    // Index 3
  PIN_FLEX_PINKY    // Index 4
};

// Human-readable names used when printing sensor calibration values to Serial Monitor
const char* fingerNames[NUM_FLEX_SENSORS] = {
  "Thumb ",
  "Index ",
  "Middle",
  "Ring  ",
  "Pinky "
};

#define LED_PIN                 2   // GPIO 2 controls the built-in onboard blue LED on most ESP32 boards

// ============================================================================
// 2. FLEX SENSOR VOLTAGE DIVIDER CONSTANTS (ADC READING MATH)
// ============================================================================
// Wiring: 3.3V ---> [Flex Sensor (R_flex)] ---> GPIO ---> [68kOhm (R_FIXED)] ---> GND
const float VCC                 = 3.3;      // Supply voltage & ESP32 ADC reference voltage (3.3 Volts)
const float R_FIXED             = 68000.0;  // Fixed pull-down resistor value in Ohms (68 kOhm = 68,000 Ohms)

// ============================================================================
// 3. MPU6050 I2C REGISTER ADDRESSES (HEX VALUES EXPLAINED)
// ============================================================================
// Hex numbers (starting with 0x) are memory addresses inside the MPU6050 chip,
// taken directly from the official MPU-6050 Register Map datasheet.
#define MPU_ADDR                0x68  // Default 7-bit I2C address of MPU6050 when AD0 pin is GND (0x69 if AD0 is 3.3V)
#define PWR_MGMT_1              0x6B  // Power Management 1 register (dec 107): controls sleep mode & clock source
#define ACCEL_CONFIG            0x1C  // Accelerometer Config register (dec 28): sets +/-g measurement range
#define GYRO_CONFIG             0x1B  // Gyroscope Config register (dec 27): sets +/-degrees-per-second range
#define ACCEL_XOUT_H            0x3B  // First data register (dec 59): start of 14 consecutive sensor bytes (Accel, Temp, Gyro)

// ============================================================================
// 4. AIRMOUSE CURSOR TUNING PARAMETERS
// ============================================================================
// Multiplies raw gyroscope speed to convert hand rotation into mouse pixels per loop.
// (0.008-0.010 = slower/more precise, 0.012-0.016 = balanced/faster)
float SENSITIVITY_X             = 0.012;
float SENSITIVITY_Y             = 0.012;

// Flip cursor direction if your MPU6050 board is mounted upside down or rotated
const bool INVERT_X             = true;   // Reverses left/right cursor direction
const bool INVERT_Y             = false;  // Keeps up/down cursor direction normal

// Deadzone in raw gyroscope LSB units (with +/-500 dps range, 1 deg/s ~= 65.5 units, so 200 ~= 3.05 deg/s).
// Any tiny rotation smaller than 200 raw units is treated as 0 to ignore natural hand tremor.
const float GYRO_DEADZONE       = 200.0;

// Exponential Moving Average (EMA) smoothing factor (0.0 = frozen, 1.0 = no smoothing/raw).
// 0.65 means 65% new speed + 35% previous speed: responsive while smoothing jitter.
const float SMOOTHING_FACTOR    = 0.65;

// Which mouse button gets held down when making a 3-finger fist (MOUSE_RIGHT or MOUSE_MIDDLE)
#define FUSION_ORBIT_BUTTON     MOUSE_RIGHT

// ============================================================================
// 5. FLEX SENSOR BEND & RELEASE THRESHOLDS (IN OHMS)
// ============================================================================
// When a flex sensor bends, its resistance goes UP.
// Thresholds are in Ohms (e.g., 160000.0 Ohms = 160 kOhm).
float BEND_THRESHOLD[NUM_FLEX_SENSORS] = {
  160000.0, // Thumb  (GPIO 35) - triggers "bent" above 160 kOhm
  140000.0, // Index  (GPIO 32) - triggers "bent" above 140 kOhm
  170000.0, // Middle (GPIO 33) - triggers "bent" above 170 kOhm
  130000.0, // Ring   (GPIO 25 - unused)
  130000.0  // Pinky  (GPIO 26 - unused)
};

// Resistance must drop below RELEASE_THRESHOLD (or raw reading below 95% of BEND_THRESHOLD)
// to count as straight/unbent again (hysteresis prevents flickering right on the threshold).
float RELEASE_THRESHOLD[NUM_FLEX_SENSORS] = {
  160000.0, // Thumb  (GPIO 35) - relies on the 95% raw fast-release rule in updateFlexSensors()
  140000.0, // Index  (GPIO 32)
  170000.0, // Middle (GPIO 33)
  100000.0, // Ring   (GPIO 25 - unused) - classic lower release threshold (100 kOhm)
  100000.0  // Pinky  (GPIO 26 - unused)
};

// ============================================================================
// 6. GESTURE TIMING & CLICK-STABILIZATION PARAMETERS (MILLISECONDS / CYCLES)
// ============================================================================
const unsigned long GESTURE_HOLD_TIME_MS      = 50;   // Must hold a pose for 50 ms so noisy transitions don't misfire
const unsigned long RIGHT_CLICK_SETTLE_MS     = 150;  // Wait 150 ms before Middle-only hold triggers Right Click (gives other fingers time to curl into a drag)
const unsigned long DOUBLE_CLICK_WINDOW_MS    = 450;  // Max 450 ms between two rapid Index taps to count as a double click
const unsigned long DOUBLE_CLICK_CONFIRM_MS   = 15;   // Fast 15 ms debounce for the 2nd tap so fast double-taps aren't missed

// Thumb + Index dedicated double-click gesture timing
const unsigned long THUMB_INDEX_HOLD_MS       = 100;  // Must hold 100 ms so passing through Thumb+Index while closing a 3-finger fist doesn't double-click
const unsigned long THUMB_INDEX_CLICK_GAP_MS  = 40;   // 40 ms pause between the 1st and 2nd simulated click so the OS registers a double click

// Click cursor freeze: pauses cursor movement briefly after clicking so the finger-bend motion doesn't nudge the mouse off an icon/folder.
// Note: loop() runs roughly once every 12 ms (~80 Hz).
const int CLICK_FREEZE_CYCLES                 = 20;   // 20 loops * 12 ms ~= 240 ms cursor lock after single click
const int DOUBLE_CLICK_FREEZE_CYCLES          = 15;   // 15 loops * 12 ms ~= 180 ms cursor lock after double click

// Scroll mode parameters (Thumb + Middle bent together)
const float SCROLL_ANGLE_THRESHOLD_DEG        = 8.0;  // Must tilt hand more than +/-8 degrees from starting pitch to scroll (acts as tilt deadzone)
const unsigned long SCROLL_TICK_RATE_MS       = 120;  // Sends at most 1 scroll wheel tick every 120 ms (~8 ticks/sec)

// ============================================================================
// 7. GLOBAL STATE VARIABLES & BLE INSTANCE
// ============================================================================
// Creates BLE mouse: Device Name = "Glove AirMouse", Manufacturer = "ESP32-Gesture", Initial Battery Level = 100%
BleMouse bleMouse("Glove AirMouse", "ESP32-Gesture", 100);

float currentResistance[NUM_FLEX_SENSORS];                       // Smoothed resistance (Ohms) for each finger
bool  fingerBent[NUM_FLEX_SENSORS] = { false, false, false, false, false }; // Current bent/straight state per finger

float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0; // Stationary zero-offset (drift) measured during startup calibration
float mpuFlatPitch = 0.0;                          // Resting hand pitch angle (degrees) measured during calibration

// Smoothed cursor movement speed carried from one loop to the next
float filteredDX = 0.0;
float filteredDY = 0.0;

// List of all possible finger poses the state machine can detect
enum GestureType {
  GESTURE_IDLE = 0,       // 0: No gesture (normal cursor movement)
  GESTURE_LEFT_CLICK,     // 1: Index bent alone -> Left Click
  GESTURE_RIGHT_CLICK,    // 2: Middle bent alone -> Right Click
  GESTURE_DOUBLE_CLICK,   // 3: Thumb + Index bent -> Double Click
  GESTURE_PAN,            // 4: Index + Middle bent -> Middle Mouse Drag
  GESTURE_SCROLL_ZOOM,    // 5: Thumb + Middle bent -> Tilt to Scroll Up / Down
  GESTURE_ORBIT           // 6: Thumb + Index + Middle bent (Fist) -> Right Mouse Drag
};

GestureType activeCandidate      = GESTURE_IDLE; // Pose currently being evaluated
unsigned long candidateStartTime = 0;            // Timestamp (ms) when activeCandidate first started

// Latches ensure a single-action gesture (like a click) fires ONCE per bend instead of repeating 80 times/sec
bool leftClickDispatched         = false;
bool rightClickDispatched        = false;
bool doubleClickDispatched       = false;
bool isPanning                   = false; // True while Middle Mouse Button is held down
bool isOrbiting                  = false; // True while Right Mouse Button is held down
bool isZooming                   = false; // True while Scroll Mode is active

float scrollBasePitch            = 0.0;   // Hand pitch angle saved at the moment Scroll Mode started
unsigned long lastScrollTickTime = 0;     // Timestamp of the last sent scroll wheel event

// Double-click & cursor-freeze tracking
unsigned long lastLeftClickTime  = 0;     // Timestamp of previous Index-finger click
int leftClickCount               = 0;     // Declared click counter (currently unused; double-tap uses lastLeftClickTime)
int cursorFreezeCounter          = 0;     // Counts down from CLICK_FREEZE_CYCLES to 0 while cursor is locked

// Optional Serial debug output (toggled by sending 'd' over USB Serial Monitor)
bool debugMode                   = false;
unsigned long lastDebugPrint     = 0;     // Timestamp of last debug print

// ============================================================================
// 8. MPU6050 I2C HELPER FUNCTIONS
// ============================================================================

// Writes a single 8-bit configuration value into one MPU6050 register over I2C
void mpuWrite(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR); // Start talking to MPU6050 at address 0x68
  Wire.write(reg);                  // Select the target register address inside the chip
  Wire.write(data);                 // Write the configuration byte into that register
  Wire.endTransmission();           // Finish transmission and release the I2C bus
}

// Initializes the I2C bus, checks if MPU6050 is connected, and configures its ranges
bool initMPU() {
  // Start I2C on pins 21 (SDA) & 22 (SCL) at 400000 Hz (400 kHz = I2C Fast Mode)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  Wire.setTimeOut(50);  // Abort I2C wait after 50 ms so a loose wire doesn't freeze the ESP32
  delay(100);           // Wait 100 ms for the MPU6050 power rails to stabilize

  // Ping address 0x68: endTransmission() returns 0 if the chip acknowledged (ACK)
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("ERROR: MPU6050 not detected at 0x68! Check SDA (21) & SCL (22).");
    return false;
  }

  // Wake up MPU6050: by default it powers on in Sleep Mode (SLEEP bit = 1 in register 0x6B).
  // Writing 0x00 clears all bits, waking the sensor and selecting its internal 8 MHz clock.
  mpuWrite(PWR_MGMT_1, 0x00);
  delay(30); // Wait 30 ms for internal oscillator & sensors to wake up

  // Configure Accelerometer full-scale range in ACCEL_CONFIG (0x1C):
  // Bits [4:3] set range: 0x00 = +/-2g, 0x08 (binary 00001000) = +/-4g, 0x10 = +/-8g, 0x18 = +/-16g
  mpuWrite(ACCEL_CONFIG, 0x08);
  delay(15);

  // Configure Gyroscope full-scale range in GYRO_CONFIG (0x1B):
  // Bits [4:3] set range: 0x00 = +/-250 dps, 0x08 (binary 00001000) = +/-500 dps, 0x10 = +/-1000 dps, 0x18 = +/-2000 dps
  mpuWrite(GYRO_CONFIG, 0x08);
  delay(15);

  Serial.println("MPU6050 initialized.");
  return true;
}

// Reads all 3 accelerometer axes (ax, ay, az) and 3 gyroscope axes (gx, gy, gz) in one burst
bool readMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  ax = ay = az = gx = gy = gz = 0; // Zero out values in case read fails

  // Tell MPU6050 we want to start reading at register 0x3B (ACCEL_XOUT_H)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACCEL_XOUT_H);
  // false = send "Repeated START" instead of STOP, keeping bus ownership to immediately read bytes
  if (Wire.endTransmission(false) != 0) return false;

  // Request 14 consecutive bytes starting at 0x3B:
  //   Bytes 0..5:   Accel X, Y, Z (2 bytes each: High byte then Low byte)
  //   Bytes 6..7:   On-chip Temperature (2 bytes - skipped below)
  //   Bytes 8..13:  Gyro  X, Y, Z (2 bytes each: High byte then Low byte)
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) == 14) {
    // Each measurement is a signed 16-bit number split into 2 bytes (Big-Endian).
    // Shift the High byte left by 8 bits (<< 8) and combine with Low byte using bitwise OR (|).
    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read(); // Read and discard the 2 temperature bytes (0x41, 0x42)
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
    return true;
  }
  return false; // Fewer than 14 bytes arrived
}

// ============================================================================
// 9. ADC READING & FLEX SENSOR RESISTANCE CONVERSION
// ============================================================================

// Converts a raw 12-bit ESP32 ADC reading (0 to 4095) into Flex Sensor resistance in Ohms.
// Circuit: 3.3V ---> [R_flex] ---> GPIO (vOut) ---> [R_FIXED = 68k] ---> GND
// Voltage divider equation: vOut = VCC * (R_FIXED / (R_flex + R_FIXED))
// Rearranged for R_flex:   R_flex = R_FIXED * ((VCC / vOut) - 1)
// Note: Bending increases R_flex, which causes vOut and adcVal to go DOWN!
float calculateFlexResistance(int adcVal) {
  // Safety guard 1: If adcVal is <= 5 (near 0V), vOut is practically 0.
  // Dividing by zero would crash/produce infinity, so cap resistance at ~1 MOhm (999999.0).
  if (adcVal <= 5) return 999999.0;

  // Safety guard 2: If adcVal is >= 4090 (saturated near 3.3V max 4095),
  // flex sensor resistance is nearly zero; return a safe minimum floor of 100.0 Ohms.
  if (adcVal >= 4090) return 100.0;

  // Convert raw 12-bit ADC count (0..4095) to actual pin voltage (0.0V..3.3V).
  // 4095.0 = (2^12 - 1), the maximum value of a 12-bit ADC.
  float vOut = ((float)adcVal / 4095.0) * VCC;

  // Compute unknown flex resistance in Ohms using the voltage divider formula
  float rFlex = R_FIXED * ((VCC / vOut) - 1.0);
  return rFlex;
}

// Measures stationary gyro drift (bias), flat pitch, and initial flex resistance at startup or on 'c' command
void calibrateAllSensors() {
  Serial.println("\nCalibrating MPU6050... Keep glove flat on table.");
  digitalWrite(LED_PIN, HIGH); // Turn LED solid ON to indicate calibration is in progress

  long sumGX = 0, sumGY = 0, sumGZ = 0; // Accumulators for gyro zero-offsets
  float sumPitch = 0.0;                 // Accumulator for resting pitch angle
  int mpuSamples = 0;

  // Try up to 250 times to gather 120 valid MPU6050 readings (~1.2 seconds at 10 ms/sample)
  for (int attempt = 0; attempt < 250 && mpuSamples < 120; attempt++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      sumGX += gx; sumGY += gy; sumGZ += gz;
      // Compute tilt pitch angle from gravity vector (ax, az): atan2 returns radians, * 180/PI converts to degrees
      sumPitch += (atan2((float)ax, (float)az) * 180.0 / PI);
      mpuSamples++;
    }
    delay(10); // Wait 10 ms between calibration samples
  }

  // Average the samples to obtain baseline offsets (note: gyroBiasX is roll, unused in 2D cursor math)
  if (mpuSamples > 0) {
    gyroBiasX    = (float)sumGX / mpuSamples;
    gyroBiasY    = (float)sumGY / mpuSamples;
    gyroBiasZ    = (float)sumGZ / mpuSamples;
    mpuFlatPitch = sumPitch / mpuSamples;
  }

  // --- ADC INITIAL CALIBRATION READ FOR FLEX SENSORS ---
  // Take 20 raw analogRead() samples (5 ms apart = 100 ms per finger) and average them
  for (int f = 0; f < NUM_FLEX_SENSORS; f++) {
    float sumR = 0;
    for (int i = 0; i < 20; i++) {
      int adc = analogRead(flexPins[f]);          // Read raw 12-bit ADC value (0..4095) from finger's GPIO pin
      sumR += calculateFlexResistance(adc);       // Convert raw ADC reading to Ohms and add to sum
      delay(5);                                   // Short 5 ms settling delay between ADC readings
    }
    currentResistance[f] = sumR / 20.0;           // Store average starting resistance (Ohms)
    fingerBent[f] = (currentResistance[f] > BEND_THRESHOLD[f]); // Set initial bent/unbent state

    // Divide by 1000.0 to display resistance in kOhm instead of Ohms
    Serial.printf("  %s (Pin %d) Current: %5.1f kOhm  [Fold Trigger: > %.0f kOhm]\n",
                  fingerNames[f], flexPins[f], currentResistance[f] / 1000.0, BEND_THRESHOLD[f] / 1000.0);
  }

  // Reset all gesture latches so no stuck clicks/drags carry over after recalibration
  leftClickDispatched   = false;
  rightClickDispatched  = false;
  doubleClickDispatched = false;
  isPanning             = false;
  isOrbiting            = false;
  isZooming             = false;
  activeCandidate       = GESTURE_IDLE;

  digitalWrite(LED_PIN, LOW); // Calibration finished -> turn LED OFF
  Serial.println("\nSensors calibrated.");
  Serial.printf("  Flat Pitch: %.1f deg | Mouse Inversions: X=%s, Y=%s\n",
                mpuFlatPitch, INVERT_X ? "INV" : "NORM", INVERT_Y ? "INV" : "NORM");
  Serial.println("-----------------------------------------------------------------------");
}

// --- LIVE ADC READING & SMOOTHING LOOP FOR FLEX SENSORS ---
void updateFlexSensors() {
  for (int i = 0; i < NUM_FLEX_SENSORS; i++) {
    // Step 1: Read raw 12-bit voltage level (0..4095) from the ESP32 ADC pin
    int adc = analogRead(flexPins[i]);

    // Step 2: Convert raw ADC value into resistance in Ohms
    float r = calculateFlexResistance(adc);

    // Step 3: Exponential Moving Average (EMA) filter to smooth electrical ADC noise:
    // 70% previous smoothed value + 30% newest measurement
    currentResistance[i] = (currentResistance[i] * 0.70) + (r * 0.30);

    // Step 4: Schmitt-trigger hysteresis (prevents state jitter near the threshold) + fast release
    if (!fingerBent[i]) {
      // Finger is currently straight: require smoothed resistance to rise above BEND_THRESHOLD
      if (currentResistance[i] > BEND_THRESHOLD[i]) {
        fingerBent[i] = true;
      }
    } else {
      // Finger is currently bent: mark as straight if smoothed drops below RELEASE_THRESHOLD
      // OR if raw unsmoothed reading 'r' drops below 95% (0.95) of BEND_THRESHOLD (makes rapid double-taps snappy)
      if (currentResistance[i] < RELEASE_THRESHOLD[i] || r < (BEND_THRESHOLD[i] * 0.95)) {
        fingerBent[i] = false;
      }
    }
  }
}

// ============================================================================
// 10. SETUP (RUNS ONCE ON POWER-ON OR RESET)
// ============================================================================
void setup() {
  Serial.begin(115200); // Start USB Serial Monitor communication at 115,200 baud (bits/sec)
  delay(1500);          // Wait 1500 ms (1.5s) so Serial Monitor catches the first printed lines

  Serial.println("\nESP32 Glove AirMouse");
  Serial.println("Active fingers: Thumb(35), Index(32), Middle(33)");

  pinMode(LED_PIN, OUTPUT);   // Set onboard LED GPIO 2 as a digital output
  digitalWrite(LED_PIN, LOW); // Start with LED OFF

  // Explicitly configure ESP32 ADC resolution to 12 bits (values 0 to 4095, matching calculateFlexResistance)
  analogReadResolution(12);

  // Initialize MPU6050; if wiring is broken, blink LED rapidly (every 300 ms) forever
  if (!initMPU()) {
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // Toggle LED state
      delay(300);                                   // 300 ms error-blink interval
    }
  }

  calibrateAllSensors(); // Calibrate gyro offsets & read initial finger resistances

  Serial.println("Starting BLE Mouse service (Glove AirMouse)...");
  bleMouse.begin();      // Start Bluetooth Low Energy HID Mouse service & begin advertising
  Serial.println("Bluetooth advertising. Connect to 'Glove AirMouse' on your PC/Mac.\n");
}

// ============================================================================
// 11. MAIN LOOP (RUNS CONTINUOUSLY AT ~80 Hz)
// ============================================================================
void loop() {
  // --- A. Check Bluetooth Connection ---
  if (!bleMouse.isConnected()) {
    static unsigned long lastBlink = 0; // 'static' remembers value across loop() calls
    if (millis() - lastBlink > 800) {   // Blink status LED every 800 ms while waiting to pair/connect
      lastBlink = millis();
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      Serial.println("Waiting for Bluetooth connection to 'Glove AirMouse'...");
    }
    delay(40); // Sleep 40 ms while disconnected to save power
    return;    // Skip rest of loop() until a device connects
  } else {
    digitalWrite(LED_PIN, HIGH); // Connected -> keep LED solid ON
  }

  // --- B. Check USB Serial Commands ('c'/'r' = recalibrate, 'd' = toggle debug) ---
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'r' || cmd == 'C' || cmd == 'R') {
      calibrateAllSensors();
      return; // Restart loop fresh after recalibrating
    } else if (cmd == 'd' || cmd == 'D') {
      debugMode = !debugMode;
      Serial.printf("\n[DEBUG MODE] %s\n\n", debugMode ? "ENABLED" : "DISABLED");
    }
  }

  // --- C. Read Flex Sensors (ADC -> Resistance -> Bent/Unbent Booleans) ---
  updateFlexSensors();
  bool thumbBent  = fingerBent[0]; // Finger 0 -> GPIO 35
  bool indexBent  = fingerBent[1]; // Finger 1 -> GPIO 32
  bool middleBent = fingerBent[2]; // Finger 2 -> GPIO 33

  // In debug mode, print finger resistances (in kOhm) every 500 ms (twice per second)
  if (debugMode && millis() - lastDebugPrint > 500) {
    lastDebugPrint = millis();
    Serial.printf("[DEBUG R] T: %5.1fk (%s) | I: %5.1fk (%s) | M: %5.1fk (%s) | Gesture: %d\n",
                  currentResistance[0] / 1000.0, thumbBent ? "BENT" : "--- ",
                  currentResistance[1] / 1000.0, indexBent ? "BENT" : "--- ",
                  currentResistance[2] / 1000.0, middleBent ? "BENT" : "--- ",
                  activeCandidate);
  }

  // --- D. Read MPU6050 Motion Data ---
  int16_t ax, ay, az, gx, gy, gz;
  if (!readMPU(ax, ay, az, gx, gy, gz)) {
    delay(12); // Wait 12 ms and skip this frame if I2C read failed
    return;
  }

  // Subtract calibration bias so stationary hand reads ~0 rotation
  float gyroY = gy - gyroBiasY; // Pitch angular velocity (hand tilting up/down)
  float gyroZ = gz - gyroBiasZ; // Yaw angular velocity (hand turning left/right)

  // Apply deadzone AND subtract GYRO_DEADZONE from the magnitude so cursor speed starts smoothly at 0
  // right after crossing 200 instead of jumping from 0 straight to 200.
  float cleanRateX = (fabsf(gyroZ) > GYRO_DEADZONE) ? (gyroZ > 0 ? gyroZ - GYRO_DEADZONE : gyroZ + GYRO_DEADZONE) : 0;
  float cleanRateY = (fabsf(gyroY) > GYRO_DEADZONE) ? (gyroY > 0 ? gyroY - GYRO_DEADZONE : gyroY + GYRO_DEADZONE) : 0;

  if (INVERT_X) cleanRateX = -cleanRateX; // Reverse X sign if axis is inverted
  if (INVERT_Y) cleanRateY = -cleanRateY; // Reverse Y sign if axis is inverted

  // Compute current pitch angle in degrees (used later for Scroll Mode)
  float currentPitch = atan2((float)ax, (float)az) * 180.0 / PI;

  // --- E. Gesture Classification (Priority Order: 3-finger -> 2-finger -> 1-finger) ---
  GestureType currentCandidate = GESTURE_IDLE;

  if (thumbBent && indexBent && middleBent) {
    // All 3 active fingers folded into a FIST -> RIGHT MOUSE DRAG
    currentCandidate = GESTURE_ORBIT;
  }
  else if (indexBent && middleBent && !thumbBent) {
    // Index + Middle folded together -> MIDDLE MOUSE DRAG
    currentCandidate = GESTURE_PAN;
  }
  else if (thumbBent && middleBent && !indexBent) {
    // Thumb + Middle folded -> SCROLL UP / DOWN (Tilt hand up/down)
    currentCandidate = GESTURE_SCROLL_ZOOM;
  }
  else if (thumbBent && indexBent && !middleBent) {
    // Thumb + Index folded -> DOUBLE CLICK (two quick left clicks)
    currentCandidate = GESTURE_DOUBLE_CLICK;
  }
  else if (indexBent && !thumbBent && !middleBent) {
    // Index bent alone -> LEFT CLICK
    currentCandidate = GESTURE_LEFT_CLICK;
  }
  else if (middleBent && !thumbBent && !indexBent) {
    // Middle bent alone -> RIGHT CLICK
    currentCandidate = GESTURE_RIGHT_CLICK;
  }

  // Fast re-arm when Index unbends so rapid double-taps can trigger immediately
  if (!indexBent || (currentResistance[1] < BEND_THRESHOLD[1])) {
    leftClickDispatched = false;
  }

  // --- F. Pose Stability Filter (Debounce Timer) ---
  // Whenever the finger combination changes, restart the hold timer
  if (currentCandidate != activeCandidate) {
    activeCandidate = currentCandidate;
    candidateStartTime = millis();
  }

  unsigned long candidateDuration = millis() - candidateStartTime; // How long current pose has been held (ms)
  unsigned long requiredHoldTime  = GESTURE_HOLD_TIME_MS;          // Default 50 ms hold requirement

  if (activeCandidate == GESTURE_RIGHT_CLICK) {
    // Wait 150 ms before confirming Middle-alone hold, in case Thumb/Index are slightly slower closing into a drag
    requiredHoldTime = RIGHT_CLICK_SETTLE_MS;
  } else if (activeCandidate == GESTURE_DOUBLE_CLICK) {
    // Wait 100 ms so momentarily passing through Thumb+Index while making a fist doesn't fire a double click
    requiredHoldTime = THUMB_INDEX_HOLD_MS;
  } else if (activeCandidate == GESTURE_LEFT_CLICK) {
    // If a previous left click happened within 450 ms, shorten confirmation to 15 ms for a snappy double-tap
    if (millis() - lastLeftClickTime < DOUBLE_CLICK_WINDOW_MS && lastLeftClickTime > 0) {
      requiredHoldTime = DOUBLE_CLICK_CONFIRM_MS;
    }
  }

  bool isGestureConfirmed = (candidateDuration >= requiredHoldTime); // True once pose is held long enough

  // --- G. Execute Confirmed Gestures as BLE Mouse Events ---

  // 1) Right Mouse Drag (Thumb + Index + Middle fist)
  if (isGestureConfirmed && activeCandidate == GESTURE_ORBIT) {
    if (!isOrbiting) {
      bleMouse.press(FUSION_ORBIT_BUTTON); // Hold down mouse button while fist stays closed
      isOrbiting = true;
      Serial.println("Right drag: active");
    }
  } else {
    if (isOrbiting) {
      bleMouse.release(FUSION_ORBIT_BUTTON); // Release button as soon as fist opens
      isOrbiting = false;
      Serial.println("Right drag: released");
    }
  }

  // 2) Middle Mouse Drag (Index + Middle bent together)
  if (isGestureConfirmed && activeCandidate == GESTURE_PAN) {
    if (!isPanning) {
      bleMouse.press(MOUSE_MIDDLE); // Hold middle mouse button
      isPanning = true;
      Serial.println("Middle drag: active");
    }
  } else {
    if (isPanning) {
      bleMouse.release(MOUSE_MIDDLE); // Release middle mouse button
      isPanning = false;
      Serial.println("Middle drag: released");
    }
  }

  // 3) Double Click (Thumb + Index bent together)
  // Fires two quick left clicks once per pose; unfold and refold to fire again.
  if (isGestureConfirmed && activeCandidate == GESTURE_DOUBLE_CLICK) {
    if (!doubleClickDispatched) {
      bleMouse.click(MOUSE_LEFT);
      delay(THUMB_INDEX_CLICK_GAP_MS); // 40 ms gap between clicks
      bleMouse.click(MOUSE_LEFT);
      cursorFreezeCounter = DOUBLE_CLICK_FREEZE_CYCLES; // Lock cursor for 15 cycles (~180 ms)
      doubleClickDispatched = true;
      Serial.println("Double click (Thumb + Index)");
    }
  } else {
    doubleClickDispatched = false; // Re-arm once Thumb+Index pose is released
  }

  // 4) Scroll Up / Down (Thumb + Middle bent together + tilt hand)
  if (isGestureConfirmed && activeCandidate == GESTURE_SCROLL_ZOOM) {
    if (!isZooming) {
      // First frame entering Scroll Mode: save current hand pitch as the 0-degree reference
      isZooming = true;
      scrollBasePitch = currentPitch;
      lastScrollTickTime = millis();
      Serial.printf("Scroll mode: active (base pitch: %.1f deg)\n", scrollBasePitch);
    } else {
      unsigned long now = millis();
      if (now - lastScrollTickTime >= SCROLL_TICK_RATE_MS) { // Rate-limit ticks to once per 120 ms
        float deltaPitch = currentPitch - scrollBasePitch;
        if (deltaPitch > SCROLL_ANGLE_THRESHOLD_DEG) {
          bleMouse.move(0, 0, 1);  // (deltaX=0, deltaY=0, scroll=+1): Scroll wheel UP 1 notch
          lastScrollTickTime = now;
        } else if (deltaPitch < -SCROLL_ANGLE_THRESHOLD_DEG) {
          bleMouse.move(0, 0, -1); // (deltaX=0, deltaY=0, scroll=-1): Scroll wheel DOWN 1 notch
          lastScrollTickTime = now;
        }
      }
    }
  } else {
    if (isZooming) {
      isZooming = false;
      Serial.println("Scroll mode: exited");
    }
  }

  // 5) Left Click (Index bent alone; supports rapid double-tap)
  if (isGestureConfirmed && activeCandidate == GESTURE_LEFT_CLICK) {
    if (!leftClickDispatched) {
      bleMouse.click(MOUSE_LEFT);

      unsigned long now = millis();
      if (now - lastLeftClickTime < DOUBLE_CLICK_WINDOW_MS && lastLeftClickTime > 0) {
        Serial.println("Double click (rapid double tap)");
        lastLeftClickTime = 0; // Reset window so a 3rd tap starts a fresh click pair
        cursorFreezeCounter = DOUBLE_CLICK_FREEZE_CYCLES; // Lock cursor ~180 ms
      } else {
        Serial.println("Left click");
        lastLeftClickTime = now; // Save click time for possible 2nd tap within 450 ms
        cursorFreezeCounter = CLICK_FREEZE_CYCLES; // Lock cursor ~240 ms so 2nd tap hits same spot
      }
      leftClickDispatched = true;
    }
  }

  // 6) Right Click (Middle bent alone: quick tap 40..150 ms OR sustained hold >= 150 ms)
  // Cancelled automatically if Thumb or Index also bends during the window.
  static unsigned long middleAloneStartTime = 0;
  static bool middleWasCleanTap = false;

  if (middleBent && !thumbBent && !indexBent) {
    if (middleAloneStartTime == 0) {
      middleAloneStartTime = millis(); // Start timing how long Middle is bent alone
      middleWasCleanTap = true;
    }
  } else {
    // Middle is no longer alone (either released, or Thumb/Index also bent)
    if (middleAloneStartTime != 0) {
      unsigned long heldDuration = millis() - middleAloneStartTime;
      // 40 ms minimum filters brief noise spikes; < 150 ms catches taps faster than RIGHT_CLICK_SETTLE_MS
      if (middleWasCleanTap && !thumbBent && !indexBent && heldDuration >= 40 && heldDuration < RIGHT_CLICK_SETTLE_MS && !rightClickDispatched) {
        bleMouse.click(MOUSE_RIGHT);
        cursorFreezeCounter = CLICK_FREEZE_CYCLES; // Lock cursor ~240 ms
        Serial.println("Right click (quick tap)");
      }
      middleAloneStartTime = 0;
      middleWasCleanTap = false;
    }
  }

  // Sustained hold (>= 150 ms) of Middle finger alone
  if (isGestureConfirmed && activeCandidate == GESTURE_RIGHT_CLICK) {
    if (!rightClickDispatched) {
      bleMouse.click(MOUSE_RIGHT);
      cursorFreezeCounter = CLICK_FREEZE_CYCLES; // Lock cursor ~240 ms
      Serial.println("Right click (hold)");
      rightClickDispatched = true;
    }
  }
  if (!middleBent) {
    rightClickDispatched = false; // Re-arm once Middle finger unbends
  }

  // --- H. AirMouse Cursor Movement ---
  // Cursor moves while fingers are relaxed OR during drag poses (Middle Drag / Right Drag).
  // Cursor is paused during:
  //   1. Scroll Mode (prevents cursor drifting while tilting hand up/down)
  //   2. Click gestures (locks pointer while finger bends so target doesn't shift)
  //   3. Post-click freeze window (keeps cursor steady for ~180-240 ms)

  bool isClickFreezing = (cursorFreezeCounter > 0);
  if (cursorFreezeCounter > 0) {
    cursorFreezeCounter--; // Decrement countdown by 1 loop (~12 ms)
  }

  bool isClickCandidate = (activeCandidate == GESTURE_LEFT_CLICK ||
                           activeCandidate == GESTURE_RIGHT_CLICK ||
                           activeCandidate == GESTURE_DOUBLE_CLICK);

  if (!isZooming && !isClickCandidate && !isClickFreezing) {
    // Scale cleaned angular velocity down to pixel deltas
    float handMoveX = cleanRateX * SENSITIVITY_X;
    float handMoveY = cleanRateY * SENSITIVITY_Y;

    // Apply Exponential Moving Average (EMA) filter to smooth cursor motion
    filteredDX = (filteredDX * (1.0 - SMOOTHING_FACTOR)) + (handMoveX * SMOOTHING_FACTOR);
    filteredDY = (filteredDY * (1.0 - SMOOTHING_FACTOR)) + (handMoveY * SMOOTHING_FACTOR);

    // Standard HID mouse reports use 8-bit signed integers (signed char), valid range: -127 to +127 pixels per packet
    signed char moveX = (signed char)constrain((int)filteredDX, -127, 127);
    signed char moveY = (signed char)constrain((int)filteredDY, -127, 127);

    // Only transmit a BLE packet when the cursor actually moved at least 1 pixel
    if (moveX != 0 || moveY != 0) {
      bleMouse.move(moveX, moveY, 0); // (deltaX, deltaY, scrollWheel=0)
    }
  } else {
    // Clear velocity memory while frozen so cursor doesn't lurch forward when unfrozen
    filteredDX = 0.0;
    filteredDY = 0.0;
  }

  delay(12); // Wait 12 ms per loop -> ~80 Hz update rate (1000 ms / 12 ms ~= 83 Hz), keeping BLE traffic smooth
}

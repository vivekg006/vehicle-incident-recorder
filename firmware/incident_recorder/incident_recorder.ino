/*
 * =============================================================================
 * MPU-6050 / MPU-6500 (0x70) Verification Sketch — Arduino UNO (No D4)
 * =============================================================================
 *
 * WARNING — NOT A GENUINE MPU-6050:
 *   This module reports WHO_AM_I = 0x70 instead of 0x68, which typically
 *   identifies an MPU-6500 die (or a clone/re-marked MPU-6500-family chip)
 *   sold on a GY-521 / "MPU-6050" breakout.
 *
 *   Key differences to keep in mind for future sketches:
 *     1. Temperature formula:
 *          - MPU-6500 (0x70): tempC = (tRaw / 333.87) + 21.0
 *          - MPU-6050 (0x68): tempC = (tRaw / 340.00) + 36.53
 *        Using the 6050 formula on a 0x70 chip adds ~15 C of error (why
 *        ~30-32 C looked like ~46-48 C earlier). The die temp sensor is
 *        real and mainly used for gyro zero-rate drift compensation.
 *     2. Libraries: Pre-made MPU-6050 libraries that enforce
 *        (WHO_AM_I == 0x68) will usually refuse to initialize this board.
 *        Use an MPU-6500-aware library, bypass the check, or use Wire.h.
 *     3. Wake-on-Motion / low-power interrupts: Register setup differs from
 *        MPU-6050. MPU-6500 uses ACCEL_CONFIG2 (0x1D), WOM_THR (0x1F), and
 *        ACCEL_INTEL_CTRL (0x69) instead of MPU-6050 MOT_THR / MOT_DUR.
 *     4. Raw accel/gyro reads (0x3B..0x48) and DATA_RDY INT work the same.
 *
 * FINAL WIRING (NO D4):
 *   - SDA / SCL : Via 4-ch bidirectional MOSFET level shifter
 *                 (MPU SDA/SCL <-> LV1/LV2, HV1/HV2 <-> UNO A4/A5).
 *                 Connect HV = 5V, LV = 3.3V, and common GND on both sides.
 *                 (Keep SDA/SCL on the shifter; Wire.begin() enables 5V pull-ups.)
 *   - AD0       : Direct to UNO 3.3V (0x69) or GND (0x68). No D4 needed.
 *                 NEVER wire AD0 straight to 5V or a 5V OUTPUT pin.
 *                 (On GY-521 boards, driving AD0 through a shifter can also
 *                  fight an onboard pull-down resistor.)
 *   - INT       : Direct to UNO D2 (pinMode INPUT — NOT INPUT_PULLUP/OUTPUT).
 *                 3.3V active-HIGH push-pull clears UNO's ~3.0V HIGH threshold.
 *   - VCC       : 5V on a regulated breakout (GY-521 style); strictly 3.3V
 *                 on a bare chip or unregulated board.
 *
 * VERIFIED TEST RESULTS FOR THIS MODULE (COM5, 115200 baud):
 *   - I2C Address   : 0x69 (with AD0 strapped to 3.3V)
 *   - WHO_AM_I      : 0x70 (ID stays fixed regardless of AD0 address strap)
 *   - INT on D2     : Passed, steady 5 Hz DATA_RDY pulses (stat=0x1).
 *                     (A single stat=0x0 / unsettled reading right on INT#1
 *                      after reset or wake-up is harmless.)
 *   - Flat baseline : Accel ~ (-0.06 to -0.09, -0.01 to -0.02, 1.01 to 1.02) g
 *                     Gyro  ~ (0.7, 2.5, 0.3) dps  [normal uncalibrated offset]
 *                     Temp  ~ 30-32 C at rest (+~1-1.5 C when touched)
 *   - I2C glitches  : Occasional "[ERR] I2C burst read failed" on breadboards
 *                     is usually a loose jumper or slow shifter pull-up edge
 *                     hitting timeout. Drop to 50 kHz below if it recurs often.
 * =============================================================================
 */


#include <Wire.h>


// Only INT is wired to a UNO digital pin (MPU INT -> UNO D2 directly)
const uint8_t INT_PIN = 2;


// Shared MPU-6050 / MPU-6500 register map (for basic reads + DATA_RDY)
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_INT_PIN_CFG  = 0x37;
const uint8_t REG_INT_ENABLE   = 0x38;
const uint8_t REG_INT_STATUS   = 0x3A;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;


uint8_t mpuAddr   = 0x68;
bool    isMpu6500 = false;
uint32_t lastEventMs = 0;


volatile bool     mpuDataReady = false;
volatile uint32_t intCount     = 0;


void onMpuDataReady() {
  mpuDataReady = true;
  intCount++;
}


bool pingI2C(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}


bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}


bool readReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1, (uint8_t)true) != 1) return false;
  val = Wire.read();
  return true;
}


int16_t readInt16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}


void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n=== MPU-6050 / MPU-6500 (0x70) Test (Fixed AD0 + Direct INT on D2) ==="));


  // Keep as INPUT (not INPUT_PULLUP or OUTPUT) when INT is wired directly
  pinMode(INT_PIN, INPUT);


  Wire.begin();
  Wire.setClock(100000); // Drop to 50000 if [ERR] shows up often on breadboard
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(10000, true); // 10 ms margin for MOSFET shifter edges
#endif


  // 1. Detect address based on AD0 strap (GND = 0x68, 3.3V = 0x69)
  bool found68 = pingI2C(0x68);
  bool found69 = pingI2C(0x69);


  if (found68 && found69) {
    Serial.println(F("[NOTE] Both 0x68 and 0x69 responded (unexpected for one chip). Using 0x68."));
    mpuAddr = 0x68;
  } else if (found68) {
    mpuAddr = 0x68;
    Serial.println(F("[PASS] Found IMU at 0x68 (AD0 is LOW / GND)."));
  } else if (found69) {
    mpuAddr = 0x69;
    Serial.println(F("[PASS] Found IMU at 0x69 (AD0 is HIGH / 3.3V)."));
  } else {
    Serial.println(F("[FAIL] No IMU found at 0x68 or 0x69."));
    Serial.println(F("       Check: VCC, GND, HV=5V, LV=3.3V, and SDA/SCL wiring."));
    while (true) { delay(1000); }
  }


  // 2. Check WHO_AM_I (stays fixed even if AD0 switches I2C addr to 0x69)
  uint8_t whoAmI = 0;
  if (readReg(mpuAddr, REG_WHO_AM_I, whoAmI)) {
    Serial.print(F("[WHO_AM_I] 0x"));
    if (whoAmI < 0x10) Serial.print('0');
    Serial.print(whoAmI, HEX);


    if (whoAmI == 0x68) {
      isMpu6500 = false;
      Serial.println(F(" -> [PASS] Standard MPU-6050 ID. Using MPU-6050 temp formula."));
    } else if (whoAmI == 0x70) {
      isMpu6500 = true;
      Serial.println(F(" -> [WARN] NOT a genuine MPU-6050!"));
      Serial.println(F("       Likely an MPU-6500 or clone. Using MPU-6500 temp formula."));
      Serial.println(F("       Note: Some 6050 libs reject 0x70, and WoM registers differ."));
    } else {
      isMpu6500 = false;
      Serial.println(F(" -> [WARN] Unexpected WHO_AM_I (clone/variant). Defaulting to 6050 temp formula."));
    }
  } else {
    Serial.println(F("[FAIL] Could not read WHO_AM_I register."));
  }


  // 3. Reset, wake up, settle, and configure 5 Hz Data Ready interrupt on INT
  bool ok = true;
  ok &= writeReg(mpuAddr, REG_PWR_MGMT_1, 0x80); // Device reset
  delay(100);
  ok &= writeReg(mpuAddr, REG_PWR_MGMT_1, 0x01); // Wake up (PLL / auto-clock)
  delay(50);                                     // Let gyro/temp settle before INT
  ok &= writeReg(mpuAddr, REG_CONFIG, 0x03);     // DLPF ~41-44 Hz -> 1 kHz base rate
  ok &= writeReg(mpuAddr, REG_SMPLRT_DIV, 199);  // 1000 Hz / (1 + 199) = 5 Hz
  ok &= writeReg(mpuAddr, REG_GYRO_CONFIG, 0x00);  // +/- 250 dps (131 LSB/dps)
  ok &= writeReg(mpuAddr, REG_ACCEL_CONFIG, 0x00); // +/- 2 g (16384 LSB/g)
  ok &= writeReg(mpuAddr, REG_INT_PIN_CFG, 0x00);  // Active-HIGH, push-pull, 50 us pulse


  uint8_t dummy = 0;
  readReg(mpuAddr, REG_INT_STATUS, dummy);       // Clear any stale flag
  ok &= writeReg(mpuAddr, REG_INT_ENABLE, 0x01); // Enable DATA_RDY interrupt
  readReg(mpuAddr, REG_INT_STATUS, dummy);       // Clear transition flag before attach


  if (!ok) {
    Serial.println(F("[FAIL] One or more configuration writes failed."));
    while (true) { delay(1000); }
  }


  mpuDataReady = false;
  intCount = 0;
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onMpuDataReady, RISING);
  lastEventMs = millis();


  Serial.println(F("[READY] Waiting for 5 Hz INT pulses on D2..."));
  Serial.println(F("Tilt or gently move the module to verify readings change.\n"));
}


void loop() {
  bool ready = false;
  uint32_t countSnap = 0;


  noInterrupts();
  if (mpuDataReady) {
    mpuDataReady = false;
    ready = true;
    countSnap = intCount;
  }
  interrupts();


  if (ready) {
    lastEventMs = millis();


    // Burst-read 15 bytes: INT_STATUS (0x3A) + Accel/Temp/Gyro (0x3B..0x48)
    Wire.beginTransmission(mpuAddr);
    Wire.write(REG_INT_STATUS);
    if (Wire.endTransmission(false) == 0 &&
        Wire.requestFrom(mpuAddr, (uint8_t)15, (uint8_t)true) == 15) {
      uint8_t intStatus = Wire.read();
      int16_t axRaw = readInt16();
      int16_t ayRaw = readInt16();
      int16_t azRaw = readInt16();
      int16_t tRaw  = readInt16();
      int16_t gxRaw = readInt16();
      int16_t gyRaw = readInt16();
      int16_t gzRaw = readInt16();


      float ax = axRaw / 16384.0f;
      float ay = ayRaw / 16384.0f;
      float az = azRaw / 16384.0f;
      float tempC = isMpu6500
                      ? ((tRaw / 333.87f) + 21.0f)   // MPU-6500 (0x70) formula
                      : ((tRaw / 340.0f)  + 36.53f); // MPU-6050 (0x68) formula
      float gx = gxRaw / 131.0f;
      float gy = gyRaw / 131.0f;
      float gz = gzRaw / 131.0f;


      Serial.print(F("INT#")); Serial.print(countSnap);
      Serial.print(F(" (stat=0x")); Serial.print(intStatus, HEX);
      Serial.print(F(") | A[g]: "));
      Serial.print(ax, 2); Serial.print(F(", "));
      Serial.print(ay, 2); Serial.print(F(", "));
      Serial.print(az, 2);
      Serial.print(F(" | G[dps]: "));
      Serial.print(gx, 1); Serial.print(F(", "));
      Serial.print(gy, 1); Serial.print(F(", "));
      Serial.print(gz, 1);
      Serial.print(F(" | T: ")); Serial.print(tempC, 1); Serial.println(F(" C"));
    } else {
      Serial.println(F("[ERR] I2C burst read failed after INT trigger."));
    }
  } else if (millis() - lastEventMs > 1500) {
    lastEventMs = millis();
    Serial.println(F("[WARN] No INT pulse in 1.5s. Check MPU INT -> Uno D2."));
  }
}

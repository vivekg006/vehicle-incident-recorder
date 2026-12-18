/*
 * ============================================================================
 *  DS1307 Timebase Setup & Verification Utility (Standalone Bench Tool)
 * ============================================================================
 *  BOARD:   Arduino Uno or Arduino Nano (ATmega328P, 5 V)
 *  LIBRARY: RTClib by Adafruit  (Sketch -> Include Library -> Manage Libraries)
 *  EEPROM:  Internal 1 KB EEPROM is untouched (reserved for incident logs)
 *  SCOPE:   Clock provisioning & checks only (no MPU-6050 / sleep / logging)
 *
 *  WIRING (Uno & Nano):
 *    DS1307 VCC  ->  5V     (DS1307 generally needs 4.5-5.5 V, not 3.3 V)
 *    DS1307 GND  ->  GND
 *    DS1307 SDA  ->  A4     (I2C data)
 *    DS1307 SCL  ->  A5     (I2C clock)
 *    DS / SQ / BAT -> leave unconnected for basic clock setup
 *
 *  HARDWARE NOTES:
 *    - Battery safety: On blue Tiny RTC boards with a trickle-charging circuit,
 *      use a rechargeable LIR2032 cell (or leave empty for desk testing). Do not
 *      install a non-rechargeable CR2032 unless charging is disabled.
 *    - Shared I2C bus later: DS1307 uses 0x68 (same default as MPU-6050). When
 *      adding an MPU-6050 later, pull its AD0 pin HIGH (at 3.3 V) to use 0x69.
 *
 *  ---------------------------------------------------------------------------
 *  SERIAL MONITOR SETTINGS (MUST MATCH BEFORE SENDING COMMANDS):
 *    Baud Rate:   115200
 *    Line Ending: Newline
 *  ---------------------------------------------------------------------------
 *
 *  HOW TO SET & SYNC THE EXACT TIME (STEP BY STEP):
 *    1. Upload this sketch, open Serial Monitor, and select:
 *         115200 baud   |   Newline
 *       Expected: banner, diagnostics showing "I2C 0x68 (DS1307): ACK OK",
 *                 and live timestamps updating every 100 ms.
 *
 *    2. Pause the scrolling output so you can type cleanly:
 *         Send:  S
 *       Expected: "Live 100 ms ticker: OFF"
 *
 *    3. Type the NEXT upcoming full minute in 24-hour format (NO AM/PM):
 *         Format:  DD/MM/YYYY HH:MM:SS   (dashes DD-MM-YYYY also work)
 *         Example: 18/12/2026 02:35:00   (use 14:35:00 for 2:35 PM)
 *       Do NOT hit Enter yet.
 *
 *    4. Watch a clock with seconds (PC/phone/time.is) and press ENTER right
 *       as it ticks over to :00 of that exact minute.
 *       Expected: "DS1307 synced (24h, CH=0, SQW=OFF)." + snapshot table.
 *
 *    5. Run diagnostics to confirm everything is healthy:
 *         Send:  D
 *       Check for:
 *         - I2C 0x68 (DS1307): ACK OK
 *         - Oscillator (CH=0): RUNNING
 *         - Hour mode:         24-hour
 *         - SQW/OUT pin:       OFF (idle-safe)
 *
 *    6. (Optional) Resume live 100 ms ticker:
 *         Send:  S
 *       Verify the time tracks your reference clock cleanly.
 *
 *    7. (Optional) Battery-backup check (only if a safe coin cell is fitted):
 *       Unplug USB for ~30 seconds, plug back in at 115200 baud, and confirm
 *       it kept counting instead of printing "RTC halted".
 *
 *  ---------------------------------------------------------------------------
 *  SERIAL COMMANDS SUMMARY:
 *    DD/MM/YYYY HH:MM:SS  -> Set exact 24h time (e.g. 18/12/2026 02:35:00)
 *    DD-MM-YYYY HH:MM:SS  -> Same sync command with dashes
 *    S                    -> Toggle live 100 ms scrolling output ON / OFF
 *    T                    -> Print snapshot table + 6-byte payload (hex/dec)
 *    D                    -> Run I2C bus (0x68/0x50/0x69) & register checks
 *    H  or  ?             -> Re-print the command menu
 *
 *  QUICK TROUBLESHOOTING:
 *    - Garbled symbols     -> Dropdown is not on 115200; fix it and press RESET.
 *    - "Invalid input."    -> Remove AM/PM, use 00-23, put 1 space between date
 *                             & time, match separators (/ with / or - with -),
 *                             and put DAY before MONTH.
 *    - Time resets on boot -> Missing/dead backup battery (safe to ignore while
 *                             testing over USB without a cell).
 *    - About ".mmm"        -> DS1307 only counts whole seconds. The .mmm field
 *                             is estimated from MCU millis() for bench display
 *                             and pauses during ATmega328P power-down sleep.
 * ============================================================================
 */

#include <Wire.h>
#include <ctype.h>
#include <stdio.h>
#include "RTClib.h"

RTC_DS1307 rtc;

// --- Configuration Constants ------------------------------------------------
const uint8_t  DS1307_ADDR       = 0x68;   // Fixed hardware I2C address
const uint8_t  UPLOAD_OFFSET_SEC = 10;     // Compile-to-upload lag fallback (only if halted)
const uint32_t SERIAL_BAUD       = 115200; // Matches typical MPU-6050 serial speed
const uint16_t TICK_POLL_MS      = 5;      // Fast poll to catch DS1307 1-second edges
const uint16_t LIVE_PRINT_MS     = 100;    // Live ticker interval (10 lines/sec)

const char* DAYS_OF_WEEK[7] = {
  "Sunday", "Monday", "Tuesday", "Wednesday",
  "Thursday", "Friday", "Saturday"
};

// --- Runtime State ----------------------------------------------------------
uint8_t lastSecond        = 255;  // Forces edge detection on first valid read
unsigned long secAnchorMs = 0;    // millis() captured when DS1307 second flips
unsigned long lastPrintMs = 0;    // millis() timestamp of last ticker line
bool liveTicker           = true; // Toggle ON/OFF with Serial command 'S'

// Estimate milliseconds elapsed within the current DS1307 second (bench only)
uint16_t currentSubMs() {
  unsigned long elapsed = millis() - secAnchorMs;
  return (elapsed > 999) ? 999 : (uint16_t)elapsed;
}

// Return true if a device ACKs at the given 7-bit I2C address
bool i2cDevicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool isLeapYear(int year) {
  return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
}

// Strictly validate 24-hour date/time (years 2000-2099, leap-year aware)
bool isValidDateTime(int y, int mo, int d, int h, int mi, int s) {
  if (y < 2000 || y > 2099) return false;
  if (mo < 1 || mo > 12)    return false;
  if (h < 0 || h > 23)      return false;
  if (mi < 0 || mi > 59)    return false;
  if (s < 0 || s > 59)      return false;

  const uint8_t daysInMonth[12] = {
    31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31
  };
  uint8_t maxDay = daysInMonth[mo - 1];
  if (mo == 2 && isLeapYear(y)) maxDay = 29;

  return (d >= 1 && d <= maxDay);
}

// DS1307 register 0x02, bit 6 (0x40): 0 = 24-hour mode, 1 = 12-hour mode
bool isClock24HourMode() {
  Wire.beginTransmission(DS1307_ADDR);
  Wire.write(0x02);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(DS1307_ADDR, (uint8_t)1) != 1) return false;
  return ((Wire.read() & 0x40) == 0);
}

// DS1307 register 0x07 (Control): bit 4 (0x10) = SQWE square-wave output enable
bool readControlRegister(uint8_t &regVal) {
  Wire.beginTransmission(DS1307_ADDR);
  Wire.write(0x07);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(DS1307_ADDR, (uint8_t)1) != 1) return false;
  regVal = Wire.read();
  return true;
}

void printHelp() {
  Serial.println();
  Serial.println(F("Commands (115200 baud | Line ending: Newline):"));
  Serial.println(F("  DD/MM/YYYY HH:MM:SS  Sync DS1307 to exact 24h time (or DD-MM-YYYY)"));
  Serial.println(F("  T                    Print timestamp & 6-byte payload table"));
  Serial.println(F("  D                    Run DS1307 & I2C bus diagnostics"));
  Serial.println(F("  S                    Toggle live 100 ms ticker ON/OFF"));
  Serial.println(F("  H or ?               Show this menu"));
  Serial.println(F("  Example sync:        18/12/2026 02:35:00  (hit Enter at :00)"));
  Serial.println();
}

// Print human-readable DD/MM/YYYY table + compact 6-byte timestamp preview
void printSnapshotTable() {
  DateTime now = rtc.now();
  uint16_t subMs = currentSubMs();

  // Stored largest-to-smallest as [yr-2000, mo, d, h, m, s] for record bytes 0..5
  uint8_t yOff = (now.year() >= 2000 && now.year() <= 2255)
                   ? (uint8_t)(now.year() - 2000)
                   : 0;
  uint8_t payload[6] = {
    yOff,
    (uint8_t)now.month(),
    (uint8_t)now.day(),
    (uint8_t)now.hour(),
    (uint8_t)now.minute(),
    (uint8_t)now.second()
  };

  Serial.println();
  Serial.println(F("+------------+--------------+-----------+-------------------------+"));
  Serial.println(F("| Date       | Time         | Day       | 6-Byte Payload (Hex)    |"));
  Serial.println(F("+------------+--------------+-----------+-------------------------+"));

  char row[76];
  snprintf(row, sizeof(row),
           "| %02d/%02d/%04d | %02d:%02d:%02d.%03u | %-9s | %02X %02X %02X %02X %02X %02X       |",
           now.day(), now.month(), now.year(),
           now.hour(), now.minute(), now.second(), subMs,
           DAYS_OF_WEEK[now.dayOfTheWeek()],
           payload[0], payload[1], payload[2],
           payload[3], payload[4], payload[5]);
  Serial.println(row);
  Serial.println(F("+------------+--------------+-----------+-------------------------+"));

  char decLine[76];
  snprintf(decLine, sizeof(decLine),
           "  Decimal [yr-2000, mo, d, h, m, s]: [%u, %u, %u, %u, %u, %u]",
           payload[0], payload[1], payload[2],
           payload[3], payload[4], payload[5]);
  Serial.println(decLine);

  Serial.print(F("  Unix epoch: "));
  Serial.print(now.unixtime());
  Serial.println(F(" s  (.mmm is MCU millis() bench estimate)"));
  Serial.println();
}

// Check I2C bus presence, oscillator CH bit, 24h register bit, and SQW pin
void printDiagnostics() {
  Serial.println();
  Serial.println(F("--- DS1307 & I2C Bus Diagnostics ---"));

  Serial.print(F("  I2C 0x68 (DS1307): "));
  Serial.println(i2cDevicePresent(DS1307_ADDR) ? F("ACK OK") : F("NO RESPONSE"));

  if (i2cDevicePresent(0x50)) {
    Serial.println(F("  I2C 0x50:          Detected (Tiny RTC onboard EEPROM)"));
  }
  if (i2cDevicePresent(0x69)) {
    Serial.println(F("  I2C 0x69:          Detected (secondary device, AD0 HIGH)"));
  }

  Serial.print(F("  Oscillator (CH=0): "));
  Serial.println(rtc.isrunning() ? F("RUNNING") : F("HALTED (check battery / sync)"));

  Serial.print(F("  Hour mode:         "));
  Serial.println(isClock24HourMode() ? F("24-hour") : F("12-hour (re-sync time)"));

  uint8_t ctrl = 0;
  if (readControlRegister(ctrl)) {
    bool sqwEnabled = (ctrl & 0x10) != 0;
    Serial.print(F("  SQW/OUT pin:       "));
    Serial.print(sqwEnabled ? F("ENABLED") : F("OFF (idle-safe)"));
    Serial.print(F("  [CTRL=0x"));
    if (ctrl < 0x10) Serial.print('0');
    Serial.print(ctrl, HEX);
    Serial.println(']');
  } else {
    Serial.println(F("  SQW/OUT pin:       Read error"));
  }

  DateTime now = rtc.now();
  Serial.print(F("  Date sanity:       "));
  if (now.year() >= 2026 && now.year() <= 2099) {
    Serial.println(F("OK"));
  } else {
    Serial.print(F("CHECK (year="));
    Serial.print(now.year());
    Serial.println(F(")"));
  }

  Serial.println(F("  MCU EEPROM:        Untouched (reserved)"));
  Serial.println(F("------------------------------------"));
  Serial.println();
}

// Parse single-letter commands (T/D/S/H/?) or full timestamp sync strings
void handleSerialInput() {
  if (!Serial.available()) return;

  char buf[36];
  size_t len = Serial.readBytesUntil('\n', buf, sizeof(buf) - 1);
  buf[len] = '\0';

  // Trim trailing CR/spaces/tabs and leading spaces/tabs
  while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == ' ' || buf[len - 1] == '\t')) {
    buf[--len] = '\0';
  }
  char* p = buf;
  while (*p == ' ' || *p == '\t') p++;
  if (*p == '\0') return;

  // Single-character commands
  if (p[1] == '\0') {
    char cmd = toupper((unsigned char)p[0]);
    if (cmd == 'T') {
      printSnapshotTable();
      return;
    } else if (cmd == 'D') {
      printDiagnostics();
      return;
    } else if (cmd == 'S') {
      liveTicker = !liveTicker;
      Serial.println(liveTicker ? F("Live 100 ms ticker: ON") : F("Live 100 ms ticker: OFF"));
      return;
    } else if (cmd == 'H' || cmd == '?') {
      printHelp();
      return;
    }
  }

  // Exact sync format: DD/MM/YYYY HH:MM:SS  or  DD-MM-YYYY HH:MM:SS (24h, no AM/PM)
  // 'extra' catches any trailing junk (like "AM"/"PM") and rejects it since parsed != 8
  int d, mo, y, h, mi, s;
  char c1, c2, extra;
  int parsed = sscanf(p, "%d%c%d%c%d %d:%d:%d%c",
                      &d, &c1, &mo, &c2, &y, &h, &mi, &s, &extra);

  if (parsed == 8 &&
      c1 == c2 && (c1 == '/' || c1 == '-') &&
      isValidDateTime(y, mo, d, h, mi, s)) {
    rtc.adjust(DateTime(y, mo, d, h, mi, s)); // Sets 24h mode & clears CH bit
    rtc.writeSqwPinMode(DS1307_OFF);          // Keep unused SQW/OUT idle
    secAnchorMs = millis();                   // Re-anchor .mmm to exact sync moment
    lastSecond  = (uint8_t)s;
    lastPrintMs = millis();
    Serial.println(F("DS1307 synced (24h, CH=0, SQW=OFF)."));
    printSnapshotTable();
  } else {
    Serial.println(F("Invalid input. Send DD/MM/YYYY HH:MM:SS (24h) or H for help."));
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);

#ifndef ESP8266
  while (!Serial); // Waits on native-USB boards; returns immediately on Uno/Nano
#endif

  Wire.begin();

  Serial.println(F("================================================="));
  Serial.println(F("  DS1307 Timebase Utility (Standalone Bench Tool)"));
  Serial.println(F("  ATmega328P | 5V I2C (A4=SDA, A5=SCL) | 115200"));
  Serial.println(F("================================================="));

  if (!rtc.begin()) {
    Serial.println(F("ERROR: DS1307 not found at I2C 0x68. Check wiring."));
    Serial.flush();
    while (1) delay(10);
  }

  // Fallback only if clock is stopped (e.g., fresh chip or dead/missing battery).
  // Once running, reset/re-upload keeps the synced time intact.
  if (!rtc.isrunning()) {
    Serial.println(F("RTC halted — initializing from compile time fallback..."));
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)) + TimeSpan(0, 0, 0, UPLOAD_OFFSET_SEC));
  }

  rtc.writeSqwPinMode(DS1307_OFF);

  lastSecond  = rtc.now().second();
  secAnchorMs = millis();
  lastPrintMs = millis();

  printDiagnostics();
  printHelp();
}

void loop() {
  // Always check Serial first so 'S' / 'T' / 'D' / sync commands stay responsive
  handleSerialInput();

  DateTime now = rtc.now();
  uint8_t sec = now.second();

  // Re-anchor millis() whenever the DS1307 advances to the next second
  if (sec < 60 && sec != lastSecond) {
    lastSecond  = sec;
    secAnchorMs = millis();
  }

  // Print at 10 Hz (100 ms) while ticker is enabled
  if (liveTicker && (millis() - lastPrintMs >= LIVE_PRINT_MS)) {
    lastPrintMs = millis();
    char line[48];
    snprintf(line, sizeof(line), "%02d/%02d/%04d (%s) %02d:%02d:%02d.%03u",
             now.day(), now.month(), now.year(),
             DAYS_OF_WEEK[now.dayOfTheWeek()],
             now.hour(), now.minute(), now.second(),
             currentSubMs());
    Serial.println(line);
  }

  delay(TICK_POLL_MS);
}

/*
 * =============================================================================
 * ATmega328P / ATmega328PB Internal EEPROM Verification Sketch — Arduino UNO
 * Project: Ultra-Low-Power Vehicle Incident Recorder (Black Box)
 * =============================================================================
 *
 * KEY NOTES & GOTCHAS FOR FUTURE SKETCHES:
 *   1. Real worst-case commit time (~38-44 ms, NOT ~15 ms):
 *        Measured 38.35 ms for append #2 from erased 0xFF (8 record bytes +
 *        4 changed header bytes: count, writeIdx, totalSeq LSB, crc) at
 *        ~3.18 ms/byte (~38.2 ms) + ~0.15 ms overhead.
 *        - When totalSeq crosses a 256 boundary (both bytes change): ~41-44 ms.
 *        - Once buffer is full (count stays 127): ~35 ms worst case (faster
 *          when date bytes match the overwritten slot).
 *        Factor this into power-loss holdup capacitance and sleep timing.
 *   2. Wait before deep sleep / power cut:
 *        EEPROM.write()/put() wait before starting the next byte, not after
 *        starting the final byte. Call eeprom_busy_wait() right after writing
 *        the header and before sleep_mode() so writes finish cleanly.
 *   3. Wear & endurance (~100,000 write/erase cycles per cell):
 *        - Prefer EEPROM.update(), EEPROM.put(), and eeprom_update_block(),
 *          which skip unchanged bytes (saves ~3.18 ms + 1 write cycle/byte).
 *        - EEPROM[addr] = val behaves like write() (unconditional write);
 *          avoid it in production code.
 *        - setup() in this sketch is read-only so Serial resets do not wear
 *          EEPROM cells.
 *   4. Power-loss safety & brown-out detection (BOD):
 *        - Always write the 8-byte record FIRST, call eeprom_busy_wait(),
 *          then update the 8-byte header LAST (with CRC-8).
 *        - Standard UNO/Nano bootloaders generally leave BOD enabled (~2.7 V)
 *          to protect EEPROM during voltage collapse. If migrating to a bare
 *          ATmega328P later, explicitly enable BOD fuses (factory-fresh bare
 *          chips usually ship with BOD disabled).
 *   5. ATmega328P vs ATmega328PB compatibility:
 *        Both share the same 1024-byte internal EEPROM layout and standard
 *        <EEPROM.h> / <avr/eeprom.h> API; no chip-specific changes needed.
 *
 * MEMORY MAP (1024 BYTES — MATCHES SYNOPSIS):
 *   - Bytes 0..7       : IncidentHeader (8 bytes)
 *                        [0] magic1 = 0xB8, [1] magic2 = 0xE1, [2] ver = 0x01,
 *                        [3] count (0..127), [4] writeIndex (0..126),
 *                        [5..6] totalSeq (uint16_t), [7] CRC-8 (poly 0x07)
 *   - Bytes 8..1023    : 127 x IncidentRecord (8 bytes/slot, ring buffer)
 *                        Slot N lives at address (8 + N * 8); slot 126 is
 *                        bytes 1016..1023.
 *                        [0..5] YY (since 2000), MM, DD, hh, mm, ss
 *                        [6]    peak |a| in 0.1 g units (0..255 -> 0..25.5 g)
 *                        [7]    bit7 = CRASH (>3.0 g), bit6 = ROLL (>45 deg),
 *                               bits5..0 = tilt / 3 deg (0..180 deg, 60 max)
 *
 * BENCH TEST STEPS (SERIAL MONITOR AT 115200 BAUD, LINE ENDING: NEWLINE):
 *   1. Upload sketch and open Serial Monitor at 115200 baud (Newline or
 *      Both NL & CR). Confirm boot status prints read-only without hanging.
 *   2. Send 'A'        : Runs automated tests [T1]-[T5] (~4-5 s).
 *                        Expect PASS=37 | FAIL=0 (overwrites log with #6..#132).
 *   3. Send 'L'        : Verify wrapped records (#6..#132) print oldest->newest.
 *   4. Send 'M'        : Full 1024-byte stuck-bit & address-alias sweep (~14 s).
 *                        Expect PASS=3 | FAIL=0 (restores 0xFF, resets header).
 *   5. Send 'CLEAR'    : Confirm protected command is rejected (also 'WIPE').
 *   6. Send 'P'        : Writes signature record (2026-12-19 01:30:45, 12.3 g,
 *                        63 deg, Byte7=0xD5) to slot 0.
 *      - Unplug USB/power for 10+ seconds.
 *      - Reconnect, open Serial Monitor (115200), send 'S' and 'L'.
 *      - Confirm count=1, totalSeq=1, crc=0x90 (calc=0x90), exact record match.
 *   7. Finish with either:
 *      - 'CLEAR CONFIRM' : Leaves a valid empty header ready for main firmware.
 *      - 'WIPE CONFIRM'  : Fills all 1024 bytes with 0xFF (use to verify
 *                          first-boot auto-init in main firmware).
 *   (Extra commands: '1'..'5' individual test, 'W [C|R|B]' append 1 sample,
 *    'H [ALL]' raw hex dump, '?' menu.)
 *
 * VERIFIED TEST RESULTS FOR THIS UNO BOARD (115200 baud):
 *   - Hardware check  : EEPROM.length() = 1024 bytes
 *                       Struct sizes    : Header = 8 B, Record = 8 B
 *                       eeprom_is_ready(): YES
 *   - [A] Auto suite  : PASS=37 | FAIL=0
 *       [T1] API/time : 12/12 PASS (length, sizes, is_ready/busy_wait,
 *                       write/read, update skip, EEPROM[addr], byte 1023,
 *                       put/get struct + raw byte check, eeprom_update_block/
 *                       eeprom_read_block).
 *                       Timing: update() same=8 us vs changed=3184 us;
 *                               put(8B)  same=48 us vs all-diff=25464 us
 *                               (~3183 us/byte).
 *       [T2] Packing  : 8/8 PASS (crash, rollover, both, 3.0 g/45 deg NO-trig,
 *                       3.1 g/48 deg TRIGGER, high/low clamps, 0xFF blank).
 *       [T3] Header   : 8/8 PASS (rejects 0xFF, bad magic, bad version,
 *                       count>127, writeIdx>=127, count/writeIdx mismatch,
 *                       flipped CRC bit; resetHeader() recovery works).
 *       [T4] Order    : 3/3 PASS (record-first/header-last keeps count=1 on
 *                       cut before header commit; append #2 commits cleanly).
 *                       Worst-case record+header commit time: 38.35 ms.
 *       [T5] Ring buf : 6/6 PASS (127 fill wrap writeIdx->0, slot 0=#1,
 *                       slot 126 [1016..1023]=#127, 5 overwrites ->
 *                       writeIdx=5 totalSeq=132, #6..#132 0 mismatches).
 *   - [M] Full 1024 B : PASS=3 | FAIL=0 in 13.1 s
 *                       (0xAA OK, 0x55 OK, address-hash OK, restored 0xFF OK).
 *   - [P] Power-loss  : Passed after full USB disconnect/reconnect.
 *                       Boot & 'S': magic=0xB8 0xE1 ver=0x01 count=1
 *                       writeIdx=1 totalSeq=1 crc=0x90 (calc=0x90).
 *                       'L': #1 Slot 0 | 2026-12-19 01:30:45 | CRASH+ROLL |
 *                       12.3 g | 63 deg | Byte7=0xD5 (0x80|0x40|21*3 deg).
 *   - Clear / Wipe    : 'CLEAR CONFIRM' reset valid empty header OK;
 *                       'WIPE CONFIRM' filled all 1024 B with 0xFF OK.
 *   - Blank state 'S' : Header valid: NO (blank/corrupt)
 *                       magic=0xFF 0xFF ver=0xFF count=255 writeIdx=255
 *                       totalSeq=65535 crc=0xFF (calc=0x0C).
 *   - Not logged      : Bare 'CLEAR'/'WIPE' rejection output & 'L' dump of
 *                       #6..#132 after 'A' (parser/display logic only).
 *   - Current state   : Board EEPROM left fully wiped to 0xFF (blank/invalid)
 *                       for testing first-boot initialization in main sketch.
 * =============================================================================
 */

#include <EEPROM.h>
#include <avr/eeprom.h>
#include <stdint.h>
#include <string.h>
#include <ctype.h>

// ============================================================
// Memory Map (Matches Synopsis: 1 KB = 8 B header + 127 x 8 B)
// ============================================================
#define EEPROM_EXPECTED_SIZE  1024U
#define HEADER_ADDR           0U
#define HEADER_SIZE           8U
#define RECORD_SIZE           8U
#define DATA_START_ADDR       8U
#define MAX_RECORDS           127U   // (1024 - 8) / 8 = 127

#define HEADER_MAGIC1         0xB8   // Validity marker byte 0
#define HEADER_MAGIC2         0xE1   // Validity marker byte 1
#define HEADER_VERSION        0x01

#define FLAG_CRASH            0x80   // Byte 7, bit 7 (> 3.0 g)
#define FLAG_ROLLOVER         0x40   // Byte 7, bit 6 (> 45 deg)
#define TILT_MASK             0x3F   // Byte 7, bits 0..5 (tilt / 3 deg)

// ============================================================
// Packed 8-Byte Structures (No padding on 8-bit AVR)
// ============================================================
typedef struct {
  uint8_t  magic1;      // Byte 0: 0xB8
  uint8_t  magic2;      // Byte 1: 0xE1
  uint8_t  version;     // Byte 2: 0x01
  uint8_t  count;       // Byte 3: 0..127 stored records
  uint8_t  writeIndex;  // Byte 4: 0..126 next slot to write
  uint16_t totalSeq;    // Bytes 5..6: cumulative events written
  uint8_t  crc;         // Byte 7: CRC-8 (poly 0x07) of bytes 0..6
} IncidentHeader;

typedef struct {
  uint8_t year;         // Byte 0: years since 2000 (26 = 2026)
  uint8_t month;        // Byte 1: 1..12
  uint8_t day;          // Byte 2: 1..31
  uint8_t hour;         // Byte 3: 0..23
  uint8_t minute;       // Byte 4: 0..59
  uint8_t second;       // Byte 5: 0..59
  uint8_t peakG10;      // Byte 6: peak |a| in 0.1 g units (0..255)
  uint8_t flagsTilt;    // Byte 7: bit7=crash, bit6=roll, bits5..0=tilt/3
} IncidentRecord;

static_assert(sizeof(IncidentHeader) == 8, "IncidentHeader must be 8 bytes");
static_assert(sizeof(IncidentRecord) == 8, "IncidentRecord must be 8 bytes");

// ============================================================
// Globals
// ============================================================
static uint16_t passCount = 0;
static uint16_t failCount = 0;
static uint8_t  manualSeq = 0;
static char     cmdBuf[28];
static uint8_t  cmdLen = 0;

// ============================================================
// Helper Functions
// ============================================================
static void check(bool cond, const __FlashStringHelper *label) {
  if (cond) {
    passCount++;
    Serial.print(F("  [PASS] "));
  } else {
    failCount++;
    Serial.print(F("  [FAIL] "));
  }
  Serial.println(label);
}

static void resetCounters(void) {
  passCount = 0;
  failCount = 0;
}

static void printSummary(void) {
  Serial.print(F("  --> Result: PASS="));
  Serial.print(passCount);
  Serial.print(F(" | FAIL="));
  Serial.println(failCount);
}

static uint16_t slotAddr(uint8_t slot) {
  return (uint16_t)DATA_START_ADDR + (uint16_t)slot * (uint16_t)RECORD_SIZE;
}

static uint8_t calcHeaderCrc(const IncidentHeader *h) {
  const uint8_t *p = (const uint8_t *)h;
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < 7; i++) {
    crc ^= p[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x07);
      else            crc = (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static bool headerIsValid(const IncidentHeader *h) {
  if (h->magic1 != HEADER_MAGIC1) return false;
  if (h->magic2 != HEADER_MAGIC2) return false;
  if (h->version != HEADER_VERSION) return false;
  if (h->count > MAX_RECORDS) return false;
  if (h->writeIndex >= MAX_RECORDS) return false;
  if (h->count < MAX_RECORDS && h->writeIndex != h->count) return false;
  if (h->crc != calcHeaderCrc(h)) return false;
  return true;
}

static void resetHeader(void) {
  IncidentHeader h;
  h.magic1     = HEADER_MAGIC1;
  h.magic2     = HEADER_MAGIC2;
  h.version    = HEADER_VERSION;
  h.count      = 0;
  h.writeIndex = 0;
  h.totalSeq   = 0;
  h.crc        = calcHeaderCrc(&h);

  EEPROM.put(HEADER_ADDR, h);
  eeprom_busy_wait();
}

static void packRecord(IncidentRecord *r,
                       uint8_t yr, uint8_t mo, uint8_t dy,
                       uint8_t hr, uint8_t mn, uint8_t sc,
                       float peakG, float tiltDeg) {
  r->year   = yr;
  r->month  = mo;
  r->day    = dy;
  r->hour   = hr;
  r->minute = mn;
  r->second = sc;

  if (peakG < 0.0f)  peakG = 0.0f;
  if (peakG > 25.5f) peakG = 25.5f;
  r->peakG10 = (uint8_t)(peakG * 10.0f + 0.5f);

  if (tiltDeg < 0.0f)   tiltDeg = 0.0f;
  if (tiltDeg > 180.0f) tiltDeg = 180.0f;
  uint8_t tiltStep = (uint8_t)(tiltDeg / 3.0f + 0.5f);
  if (tiltStep > 63) tiltStep = 63;

  uint8_t flags = 0;
  if (peakG > 3.0f)    flags |= FLAG_CRASH;
  if (tiltDeg > 45.0f) flags |= FLAG_ROLLOVER;

  r->flagsTilt = (uint8_t)(flags | (tiltStep & TILT_MASK));
}

static bool recordEquals(const IncidentRecord *a, const IncidentRecord *b) {
  return memcmp(a, b, sizeof(IncidentRecord)) == 0;
}

static bool recordIsBlank(const IncidentRecord *r) {
  const uint8_t *p = (const uint8_t *)r;
  for (uint8_t i = 0; i < sizeof(IncidentRecord); i++) {
    if (p[i] != 0xFF) return false;
  }
  return true;
}

// Record FIRST, header LAST (matches synopsis power-loss safety)
static bool appendRecord(const IncidentRecord *r) {
  IncidentHeader h;
  EEPROM.get(HEADER_ADDR, h);
  if (!headerIsValid(&h)) return false;

  uint16_t addr = slotAddr(h.writeIndex);
  EEPROM.put(addr, *r);
  eeprom_busy_wait();  // Ensure record commits before touching header

  h.writeIndex = (uint8_t)((h.writeIndex + 1) % MAX_RECORDS);
  if (h.count < MAX_RECORDS) h.count++;
  h.totalSeq++;
  h.crc = calcHeaderCrc(&h);

  EEPROM.put(HEADER_ADDR, h);
  eeprom_busy_wait();  // Ensure header commits before sleep/power loss
  return true;
}

static void printHexByte(uint8_t b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
}

static void print2d(uint8_t v) {
  if (v < 10) Serial.print('0');
  Serial.print(v);
}

static void printRecordLine(uint8_t num, uint8_t slot, const IncidentRecord *r) {
  Serial.print(num);
  Serial.print(F("\t"));
  Serial.print(slot);
  Serial.print(F("\t20"));
  print2d(r->year); Serial.print('-');
  print2d(r->month); Serial.print('-');
  print2d(r->day);
  Serial.print(F(" "));
  print2d(r->hour); Serial.print(':');
  print2d(r->minute); Serial.print(':');
  print2d(r->second);
  Serial.print(F("\t"));

  bool crash = (r->flagsTilt & FLAG_CRASH) != 0;
  bool roll  = (r->flagsTilt & FLAG_ROLLOVER) != 0;
  if (crash && roll) Serial.print(F("CRASH+ROLL"));
  else if (crash)    Serial.print(F("CRASH     "));
  else if (roll)     Serial.print(F("ROLLOVER  "));
  else               Serial.print(F("NONE      "));

  Serial.print(F("\t"));
  Serial.print((float)r->peakG10 / 10.0f, 1);
  Serial.print(F(" g\t"));
  Serial.print((uint16_t)(r->flagsTilt & TILT_MASK) * 3U);
  Serial.print(F(" deg\t0x"));
  printHexByte(r->flagsTilt);
  Serial.println();
}

static void printStatus(void) {
  IncidentHeader h;
  EEPROM.get(HEADER_ADDR, h);
  uint8_t calc = calcHeaderCrc(&h);
  bool valid = headerIsValid(&h);

  Serial.println(F("\n--- EEPROM Status ---"));
  Serial.print(F("EEPROM.length(): ")); Serial.print(EEPROM.length()); Serial.println(F(" bytes"));
  Serial.print(F("Struct sizes: Header=")); Serial.print(sizeof(IncidentHeader));
  Serial.print(F(" B, Record=")); Serial.print(sizeof(IncidentRecord)); Serial.println(F(" B"));
  Serial.print(F("eeprom_is_ready(): ")); Serial.println(eeprom_is_ready() ? F("YES") : F("NO"));
  Serial.print(F("Header valid: ")); Serial.println(valid ? F("YES") : F("NO (blank/corrupt)"));
  Serial.print(F("  magic=0x")); printHexByte(h.magic1);
  Serial.print(F(" 0x")); printHexByte(h.magic2);
  Serial.print(F("  ver=0x")); printHexByte(h.version);
  Serial.print(F("  count=")); Serial.print(h.count);
  Serial.print(F("  writeIdx=")); Serial.print(h.writeIndex);
  Serial.print(F("  totalSeq=")); Serial.print(h.totalSeq);
  Serial.print(F("  crc=0x")); printHexByte(h.crc);
  Serial.print(F(" (calc=0x")); printHexByte(calc); Serial.println(')');
}

static void printLogTable(void) {
  IncidentHeader h;
  EEPROM.get(HEADER_ADDR, h);
  if (!headerIsValid(&h)) {
    Serial.println(F("[ERR] Header invalid/blank. Send CLEAR CONFIRM or run A."));
    return;
  }

  Serial.print(F("\n--- Incident Log ("));
  Serial.print(h.count);
  Serial.print(F(" / "));
  Serial.print(MAX_RECORDS);
  Serial.print(F(" records, total ever="));
  Serial.print(h.totalSeq);
  Serial.println(F(") ---"));

  if (h.count == 0) {
    Serial.println(F("(empty - clean history)"));
    return;
  }

  Serial.println(F("#\tSlot\tDate       Time    \tEvent     \tPeak\tTilt\tByte7"));
  for (uint8_t i = 0; i < h.count; i++) {
    uint8_t slot = (h.count < MAX_RECORDS)
                   ? i
                   : (uint8_t)((h.writeIndex + i) % MAX_RECORDS);
    IncidentRecord r;
    EEPROM.get(slotAddr(slot), r);
    printRecordLine(i + 1, slot, &r);
  }
}

static void printHexRange(uint16_t startAddr, uint16_t count, const __FlashStringHelper *label) {
  Serial.print(label);
  Serial.println(F(":"));
  for (uint16_t i = 0; i < count; i++) {
    if (i % 16 == 0) {
      Serial.print(F("  0x"));
      if (startAddr + i < 0x100) Serial.print('0');
      if (startAddr + i < 0x10)  Serial.print('0');
      Serial.print(startAddr + i, HEX);
      Serial.print(F(": "));
    }
    printHexByte(EEPROM.read(startAddr + i));
    Serial.print(' ');
    if ((i + 1) % 16 == 0 || i + 1 == count) Serial.println();
  }
}

static void printHexDump(bool full) {
  Serial.println(F("\n--- Raw EEPROM Hex Dump ---"));
  if (full) {
    printHexRange(0, EEPROM.length(), F("All bytes 0..1023"));
  } else {
    printHexRange(HEADER_ADDR, HEADER_SIZE, F("Header (0..7)"));
    printHexRange(slotAddr(0), 24, F("Slots 0..2 (8..31)"));
    printHexRange(slotAddr(125), 16, F("Slots 125..126 (1008..1023)"));
  }
}

// ============================================================
// Test 1: Every EEPROM API Function + Update Timing Proof
// ============================================================
static void runTest1_ApiAndTiming(void) {
  Serial.println(F("\n=== [T1] API Functions & Write Timing (uses slot 126) ==="));
  uint16_t scratch = slotAddr(MAX_RECORDS - 1);  // 1016..1023

  check(EEPROM.length() == EEPROM_EXPECTED_SIZE, F("EEPROM.length() == 1024"));
  check(sizeof(IncidentHeader) == 8 && sizeof(IncidentRecord) == 8,
        F("Struct sizes == 8 bytes"));

  eeprom_busy_wait();
  check(eeprom_is_ready() != 0, F("eeprom_is_ready() after busy_wait"));

  // write() & read()
  EEPROM.write(scratch, 0x5A);
  eeprom_busy_wait();
  check(EEPROM.read(scratch) == 0x5A, F("write(0x5A) & read()"));

  // update() timing: unchanged vs changed byte
  unsigned long t0 = micros();
  EEPROM.update(scratch, 0x5A);
  eeprom_busy_wait();
  unsigned long tUpdSame = micros() - t0;

  t0 = micros();
  EEPROM.update(scratch, 0xA5);
  eeprom_busy_wait();
  unsigned long tUpdDiff = micros() - t0;

  Serial.print(F("    update() same=")); Serial.print(tUpdSame);
  Serial.print(F(" us, changed=")); Serial.print(tUpdDiff); Serial.println(F(" us"));
  check(EEPROM.read(scratch) == 0xA5, F("update(0xA5) & read()"));
  check(tUpdSame < tUpdDiff, F("update() skips write on unchanged byte"));

  // Subscript operator EEPROM[addr] (write behaves like write(), unconditional)
  EEPROM[scratch] = 0x3C;
  eeprom_busy_wait();
  uint8_t subVal = EEPROM[scratch];
  check(subVal == 0x3C, F("EEPROM[addr] subscript write & read"));

  // Last physical byte (1023) check
  EEPROM.write(1023, 0x6D);
  eeprom_busy_wait();
  check(EEPROM.read(1023) == 0x6D, F("write/read at last byte (1023)"));

  // put() & get() with 8-byte struct + skip-write check
  IncidentRecord tx, rx, tx2;
  packRecord(&tx, 26, 12, 19, 1, 23, 45, 7.2f, 30.0f);
  EEPROM.put(scratch, tx);
  eeprom_busy_wait();

  t0 = micros();
  EEPROM.put(scratch, tx);  // identical struct: put() uses update() per byte
  eeprom_busy_wait();
  unsigned long tPutSame = micros() - t0;

  packRecord(&tx2, 27, 1, 2, 3, 4, 5, 14.8f, 90.0f);
  t0 = micros();
  EEPROM.put(scratch, tx2); // all 8 bytes differ
  eeprom_busy_wait();
  unsigned long tPutDiff = micros() - t0;

  Serial.print(F("    put(8B) same=")); Serial.print(tPutSame);
  Serial.print(F(" us, all-diff=")); Serial.print(tPutDiff); Serial.println(F(" us"));

  memset(&rx, 0, sizeof(rx));
  EEPROM.get(scratch, rx);
  check(recordEquals(&tx2, &rx), F("put() & get() 8-byte struct match"));
  check(tPutSame < tPutDiff, F("put() skips unchanged bytes"));

  // Byte-by-byte verification against raw EEPROM.read()
  const uint8_t *raw = (const uint8_t *)&tx2;
  bool rawOk = true;
  for (uint8_t i = 0; i < 8; i++) {
    if (EEPROM.read(scratch + i) != raw[i]) rawOk = false;
  }
  check(rawOk, F("put() matches raw read() byte-for-byte"));

  // C-native avr-libc block helpers (update_block / read_block)
  packRecord(&tx, 28, 6, 15, 22, 10, 5, 4.9f, 51.0f);
  eeprom_update_block(&tx, (void *)scratch, sizeof(IncidentRecord));
  eeprom_busy_wait();
  memset(&rx, 0, sizeof(rx));
  eeprom_read_block(&rx, (const void *)scratch, sizeof(IncidentRecord));
  check(recordEquals(&tx, &rx), F("eeprom_update_block() & eeprom_read_block()"));
}

// ============================================================
// Test 2: Record Bit-Packing, Thresholds & Blank Slot Detection
// ============================================================
static void runTest2_RecordPacking(void) {
  Serial.println(F("\n=== [T2] Record Packing, Thresholds & Clamping ==="));
  uint16_t scratch = slotAddr(MAX_RECORDS - 1);
  IncidentRecord tx, rx;

  // Crash only
  packRecord(&tx, 26, 12, 19, 10, 0, 1, 6.4f, 12.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 64 && (rx.flagsTilt & FLAG_CRASH) &&
        !(rx.flagsTilt & FLAG_ROLLOVER) && (rx.flagsTilt & TILT_MASK) == 4,
        F("Crash only (6.4 g, 12 deg)"));

  // Rollover only
  packRecord(&tx, 26, 12, 19, 10, 0, 2, 1.2f, 78.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 12 && !(rx.flagsTilt & FLAG_CRASH) &&
        (rx.flagsTilt & FLAG_ROLLOVER) && (rx.flagsTilt & TILT_MASK) == 26,
        F("Rollover only (1.2 g, 78 deg)"));

  // Both crash + rollover
  packRecord(&tx, 26, 12, 19, 10, 0, 3, 11.5f, 93.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 115 && (rx.flagsTilt & FLAG_CRASH) &&
        (rx.flagsTilt & FLAG_ROLLOVER) && (rx.flagsTilt & TILT_MASK) == 31,
        F("Crash+Rollover (11.5 g, 93 deg)"));

  // Exact threshold boundary (NOT triggered)
  packRecord(&tx, 26, 12, 19, 10, 0, 4, 3.0f, 45.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 30 && (rx.flagsTilt & (FLAG_CRASH | FLAG_ROLLOVER)) == 0 &&
        (rx.flagsTilt & TILT_MASK) == 15,
        F("Boundary NO-trigger (3.0 g, 45 deg)"));

  // Just above threshold (BOTH triggered)
  packRecord(&tx, 26, 12, 19, 10, 0, 5, 3.1f, 48.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 31 &&
        (rx.flagsTilt & (FLAG_CRASH | FLAG_ROLLOVER)) == (FLAG_CRASH | FLAG_ROLLOVER) &&
        (rx.flagsTilt & TILT_MASK) == 16,
        F("Boundary TRIGGER (3.1 g, 48 deg)"));

  // High-end clamping (3D vector at +-16g can hit ~27.7g)
  packRecord(&tx, 26, 12, 19, 10, 0, 6, 27.7f, 200.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 255 && (rx.flagsTilt & TILT_MASK) == 60,
        F("High clamp (27.7 g -> 25.5 g, 200 -> 180 deg)"));

  // Low-end clamping
  packRecord(&tx, 26, 12, 19, 10, 0, 7, -1.0f, -5.0f);
  EEPROM.put(scratch, tx); eeprom_busy_wait(); EEPROM.get(scratch, rx);
  check(rx.peakG10 == 0 && (rx.flagsTilt & TILT_MASK) == 0 &&
        (rx.flagsTilt & (FLAG_CRASH | FLAG_ROLLOVER)) == 0,
        F("Low clamp (-1.0 g -> 0, -5 deg -> 0)"));

  // Blank erased slot (all 0xFF) detection
  for (uint8_t i = 0; i < 8; i++) EEPROM.update(scratch + i, 0xFF);
  eeprom_busy_wait();
  EEPROM.get(scratch, rx);
  check(recordIsBlank(&rx), F("Blank 0xFF slot detected"));
}

// ============================================================
// Test 3: Header Validation & Corruption Rejection
// ============================================================
static void runTest3_HeaderValidation(void) {
  Serial.println(F("\n=== [T3] Header Validation & Corrupt-Header Recovery ==="));
  IncidentHeader h, readH;

  // 1. Factory blank 0xFF header
  for (uint8_t i = 0; i < 8; i++) EEPROM.update(HEADER_ADDR + i, 0xFF);
  eeprom_busy_wait();
  EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject all-0xFF blank header"));

  // 2. Bad magic (even with valid CRC)
  h = {0xAA, HEADER_MAGIC2, HEADER_VERSION, 0, 0, 0, 0};
  h.crc = calcHeaderCrc(&h);
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject bad magic byte"));

  // 3. Bad version
  h = {HEADER_MAGIC1, HEADER_MAGIC2, 0x02, 0, 0, 0, 0};
  h.crc = calcHeaderCrc(&h);
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject bad version byte"));

  // 4. Out-of-range count (> 127)
  h = {HEADER_MAGIC1, HEADER_MAGIC2, HEADER_VERSION, 128, 0, 0, 0};
  h.crc = calcHeaderCrc(&h);
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject count > 127"));

  // 5. Out-of-range writeIndex (>= 127)
  h = {HEADER_MAGIC1, HEADER_MAGIC2, HEADER_VERSION, 127, 127, 0, 0};
  h.crc = calcHeaderCrc(&h);
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject writeIndex >= 127"));

  // 6. Mismatched count/writeIndex before wrap
  h = {HEADER_MAGIC1, HEADER_MAGIC2, HEADER_VERSION, 5, 2, 5, 0};
  h.crc = calcHeaderCrc(&h);
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject inconsistent count vs writeIndex"));

  // 7. Single-bit flip in CRC (simulates torn header write)
  h = {HEADER_MAGIC1, HEADER_MAGIC2, HEADER_VERSION, 3, 3, 3, 0};
  h.crc = calcHeaderCrc(&h) ^ 0x01;
  EEPROM.put(HEADER_ADDR, h); eeprom_busy_wait(); EEPROM.get(HEADER_ADDR, readH);
  check(!headerIsValid(&readH), F("Reject flipped CRC bit"));

  // 8. Valid recovery via resetHeader()
  resetHeader();
  EEPROM.get(HEADER_ADDR, readH);
  check(headerIsValid(&readH) && readH.count == 0 && readH.writeIndex == 0 &&
        readH.totalSeq == 0,
        F("resetHeader() restores valid empty header"));
}

// ============================================================
// Test 4: Power-Loss Write-Order Simulation (Record First)
// ============================================================
static void runTest4_PowerLossOrder(void) {
  Serial.println(F("\n=== [T4] Write-Order Consistency (Record First, Header Last) ==="));
  resetHeader();

  // Pre-erase slots 0 and 1 so timing shows true worst-case 0xFF -> data writes
  for (uint8_t i = 0; i < 16; i++) EEPROM.update(slotAddr(0) + i, 0xFF);
  eeprom_busy_wait();

  IncidentRecord recA, recB, readRec;
  IncidentHeader h;

  packRecord(&recA, 26, 12, 19, 12, 0, 1, 4.5f, 10.0f);
  bool okA = appendRecord(&recA);
  check(okA, F("Normal append #1 (record then header)"));

  // Simulate power loss AFTER writing record B, BEFORE updating header
  packRecord(&recB, 26, 12, 19, 12, 0, 2, 9.9f, 66.0f);
  EEPROM.put(slotAddr(1), recB);
  eeprom_busy_wait();

  EEPROM.get(HEADER_ADDR, h);
  EEPROM.get(slotAddr(0), readRec);
  check(headerIsValid(&h) && h.count == 1 && h.writeIndex == 1 && h.totalSeq == 1 &&
        recordEquals(&recA, &readRec),
        F("Power cut before header commit keeps log consistent (count=1)"));

  // Re-erase slot 1 so full commit timing captures worst-case record + header write
  for (uint8_t i = 0; i < 8; i++) EEPROM.update(slotAddr(1) + i, 0xFF);
  eeprom_busy_wait();

  unsigned long t0 = micros();
  bool okB = appendRecord(&recB);
  unsigned long tCommit = micros() - t0;

  EEPROM.get(HEADER_ADDR, h);
  EEPROM.get(slotAddr(1), readRec);
  Serial.print(F("    Worst-case record+header commit time: "));
  Serial.print((float)tCommit / 1000.0f, 2);
  Serial.println(F(" ms"));

  check(okB && headerIsValid(&h) && h.count == 2 && h.writeIndex == 2 &&
        recordEquals(&recB, &readRec),
        F("Complete append #2 commits cleanly (count=2)"));
}

// ============================================================
// Test 5: Full 127-Slot Ring Buffer Wrap-Around & Overwrite
// ============================================================
static void makeSeqRecord(IncidentRecord *r, uint16_t seq) {
  uint8_t hr = (uint8_t)(seq / 60);
  uint8_t mn = (uint8_t)(seq % 60);
  uint8_t sc = (uint8_t)(seq % 60);
  float peak = 3.1f + (float)(seq % 20) * 0.5f;
  float tilt = (seq % 2 == 0) ? 60.0f : 15.0f;
  packRecord(r, 26, 12, 19, hr, mn, sc, peak, tilt);
}

static void runTest5_RingBuffer(void) {
  Serial.println(F("\n=== [T5] 127-Slot Ring Buffer Fill & Wrap-Around (~4 s) ==="));
  resetHeader();
  IncidentRecord r, expected;
  IncidentHeader h;

  // Fill slots 0..126 with seq 1..127
  bool fillOk = true;
  for (uint16_t s = 1; s <= MAX_RECORDS; s++) {
    makeSeqRecord(&r, s);
    if (!appendRecord(&r)) fillOk = false;
  }
  EEPROM.get(HEADER_ADDR, h);
  check(fillOk && headerIsValid(&h) && h.count == MAX_RECORDS &&
        h.writeIndex == 0 && h.totalSeq == MAX_RECORDS,
        F("Fill 127 slots -> count=127, writeIdx wrapped to 0"));

  // Check boundary slots 0 and 126
  makeSeqRecord(&expected, 1);
  EEPROM.get(slotAddr(0), r);
  check(recordEquals(&expected, &r), F("Slot 0 holds seq #1"));

  makeSeqRecord(&expected, 127);
  EEPROM.get(slotAddr(126), r);
  check(recordEquals(&expected, &r), F("Slot 126 (bytes 1016..1023) holds seq #127"));

  // Write 5 extra records (seq 128..132) -> overwrite slots 0..4
  for (uint16_t s = MAX_RECORDS + 1; s <= MAX_RECORDS + 5; s++) {
    makeSeqRecord(&r, s);
    appendRecord(&r);
  }
  EEPROM.get(HEADER_ADDR, h);
  check(headerIsValid(&h) && h.count == MAX_RECORDS &&
        h.writeIndex == 5 && h.totalSeq == 132,
        F("Overwrite 5 slots -> count=127, writeIdx=5, totalSeq=132"));

  // Verify strict chronological order oldest (#6) -> newest (#132)
  uint8_t mismatches = 0;
  for (uint8_t i = 0; i < h.count; i++) {
    uint8_t slot = (uint8_t)((h.writeIndex + i) % MAX_RECORDS);
    makeSeqRecord(&expected, (uint16_t)(6 + i));
    EEPROM.get(slotAddr(slot), r);
    if (!recordEquals(&expected, &r)) mismatches++;
  }
  check(mismatches == 0, F("Oldest->newest readback matches #6..#132 (0 mismatches)"));
  check(headerIsValid(&h), F("Header uncorrupted after full wrap"));
}

// ============================================================
// Optional [M]: Full 1024-Byte Stuck-Bit & Address-Alias Test
// ============================================================
static uint16_t runFullPattern(uint8_t mode, uint16_t len) {
  for (uint16_t a = 0; a < len; a++) {
    uint8_t val = (mode == 0) ? 0xAA :
                  (mode == 1) ? 0x55 :
                  (uint8_t)((a & 0xFF) ^ ((a >> 8) * 0x5A) ^ 0x3C);
    EEPROM.update(a, val);
    if ((a & 0x7F) == 0) Serial.print('.');
  }
  eeprom_busy_wait();

  uint16_t errs = 0;
  for (uint16_t a = 0; a < len; a++) {
    uint8_t exp = (mode == 0) ? 0xAA :
                  (mode == 1) ? 0x55 :
                  (uint8_t)((a & 0xFF) ^ ((a >> 8) * 0x5A) ^ 0x3C);
    if (EEPROM.read(a) != exp) errs++;
  }
  return errs;
}

static void runFullChipCheck(void) {
  Serial.println(F("\n=== [M] Full 1024-Byte Stuck-Bit & Aliasing Check (~14 s) ==="));
  resetCounters();
  unsigned long t0 = millis();
  uint16_t len = EEPROM.length();

  Serial.print(F("  Pattern 0xAA "));
  uint16_t e1 = runFullPattern(0, len);
  Serial.println(e1 == 0 ? F(" OK") : F(" ERR"));
  check(e1 == 0, F("All 1024 bytes passed 0xAA"));

  Serial.print(F("  Pattern 0x55 "));
  uint16_t e2 = runFullPattern(1, len);
  Serial.println(e2 == 0 ? F(" OK") : F(" ERR"));
  check(e2 == 0, F("All 1024 bytes passed 0x55"));

  Serial.print(F("  Address-hash "));
  uint16_t e3 = runFullPattern(2, len);
  Serial.println(e3 == 0 ? F(" OK") : F(" ERR"));
  check(e3 == 0, F("All 1024 bytes passed address-aliasing test"));

  Serial.print(F("  Restoring 0xFF "));
  for (uint16_t a = 0; a < len; a++) {
    EEPROM.update(a, 0xFF);
    if ((a & 0x7F) == 0) Serial.print('.');
  }
  eeprom_busy_wait();
  Serial.println(F(" OK"));

  resetHeader();
  Serial.print(F("  Elapsed: ")); Serial.print((float)(millis() - t0) / 1000.0f, 1);
  Serial.println(F(" s (header initialized to empty)"));
  printSummary();
}

// ============================================================
// Manual Persistence Test, Single Append, Clear & Wipe
// ============================================================
static void setupPersistenceTest(void) {
  resetHeader();
  IncidentRecord r;
  packRecord(&r, 26, 12, 19, 1, 30, 45, 12.3f, 63.0f);
  appendRecord(&r);

  Serial.println(F("\n=== [P] Power-Loss Persistence Test Ready ==="));
  Serial.println(F("Saved signature record:"));
  printRecordLine(1, 0, &r);
  printHexRange(0, 16, F("Raw header + slot 0 (0..15)"));
  Serial.println(F("Next step:"));
  Serial.println(F("  1. Unplug USB/power for 10+ seconds."));
  Serial.println(F("  2. Reconnect, open Serial Monitor (115200), send S and L."));
  Serial.println(F("  3. Confirm count=1, totalSeq=1, 2026-12-19 01:30:45, 12.3 g, 63 deg."));
}

static void manualAppend(char kind) {
  IncidentHeader h;
  EEPROM.get(HEADER_ADDR, h);
  if (!headerIsValid(&h)) {
    Serial.println(F("[ERR] Header invalid. Send CLEAR CONFIRM first."));
    return;
  }

  manualSeq++;
  float peak = 1.5f;
  float tilt = 10.0f;
  if (kind == 'C')      { peak = 6.8f;  tilt = 15.0f; }
  else if (kind == 'R') { peak = 1.4f;  tilt = 72.0f; }
  else if (kind == 'B') { peak = 14.2f; tilt = 87.0f; }
  else {
    uint8_t m = manualSeq % 3;
    if (m == 0)      { peak = 5.5f;  tilt = 12.0f; }
    else if (m == 1) { peak = 1.2f;  tilt = 66.0f; }
    else             { peak = 10.6f; tilt = 90.0f; }
  }

  IncidentRecord r;
  uint8_t slot = h.writeIndex;
  packRecord(&r, 26, 12, 19, 14, manualSeq % 60, (manualSeq * 7) % 60, peak, tilt);
  appendRecord(&r);

  Serial.print(F("Appended to slot ")); Serial.print(slot); Serial.println(F(":"));
  printRecordLine(1, slot, &r);
}

static void wipeChipBlank(void) {
  Serial.print(F("Wiping all ")); Serial.print(EEPROM.length());
  Serial.print(F(" bytes to 0xFF (using update())... "));
  for (uint16_t a = 0; a < EEPROM.length(); a++) EEPROM.update(a, 0xFF);
  eeprom_busy_wait();
  Serial.println(F("DONE. (Header is now blank/invalid.)"));
}

static void printMenu(void) {
  Serial.println(F("\n=== Vehicle Incident Recorder - EEPROM Test Suite ==="));
  Serial.println(F("  A              Run automated tests [T1]-[T5] (overwrites log)"));
  Serial.println(F("  1..5           Run individual test [T1]..[T5]"));
  Serial.println(F("  M              Full 1024-byte stuck-bit & alias check (~14 s)"));
  Serial.println(F("  P              Power-loss persistence test setup"));
  Serial.println(F("  W [C|R|B]      Append 1 sample (Crash / Roll / Both / cycle)"));
  Serial.println(F("  S              Show EEPROM & header status (read-only)"));
  Serial.println(F("  L              Print incident log table (oldest -> newest)"));
  Serial.println(F("  H [ALL]        Raw hex dump (key slices, or ALL 1024 bytes)"));
  Serial.println(F("  CLEAR CONFIRM  Logical clear (resets valid empty header)"));
  Serial.println(F("  WIPE CONFIRM   Physical wipe all 1024 bytes to 0xFF"));
  Serial.println(F("  ?              Show this menu"));
}

static void handleCommand(char *cmd) {
  // Trim leading/trailing spaces
  while (*cmd == ' ') cmd++;
  int len = (int)strlen(cmd);
  while (len > 0 && cmd[len - 1] == ' ') cmd[--len] = '\0';
  if (len == 0) return;

  for (int i = 0; i < len; i++) cmd[i] = (char)toupper((unsigned char)cmd[i]);

  if (strcmp(cmd, "?") == 0 || strcmp(cmd, "HELP") == 0) {
    printMenu();
  } else if (strcmp(cmd, "A") == 0) {
    resetCounters();
    runTest1_ApiAndTiming();
    runTest2_RecordPacking();
    runTest3_HeaderValidation();
    runTest4_PowerLossOrder();
    runTest5_RingBuffer();
    Serial.println(F("\n=== Automated Suite Complete ==="));
    printSummary();
    Serial.println(F("EEPROM now holds wrapped test logs #6..#132. Send L to view, P for power test, M for full chip check, or CLEAR CONFIRM."));
  } else if (strcmp(cmd, "1") == 0) {
    resetCounters(); runTest1_ApiAndTiming(); printSummary();
  } else if (strcmp(cmd, "2") == 0) {
    resetCounters(); runTest2_RecordPacking(); printSummary();
  } else if (strcmp(cmd, "3") == 0) {
    resetCounters(); runTest3_HeaderValidation(); printSummary();
  } else if (strcmp(cmd, "4") == 0) {
    resetCounters(); runTest4_PowerLossOrder(); printSummary();
  } else if (strcmp(cmd, "5") == 0) {
    resetCounters(); runTest5_RingBuffer(); printSummary();
  } else if (strcmp(cmd, "M") == 0) {
    runFullChipCheck();
  } else if (strcmp(cmd, "P") == 0) {
    setupPersistenceTest();
  } else if (strcmp(cmd, "W") == 0) {
    manualAppend('X');
  } else if (strcmp(cmd, "W C") == 0) {
    manualAppend('C');
  } else if (strcmp(cmd, "W R") == 0) {
    manualAppend('R');
  } else if (strcmp(cmd, "W B") == 0) {
    manualAppend('B');
  } else if (strcmp(cmd, "S") == 0) {
    printStatus();
  } else if (strcmp(cmd, "L") == 0) {
    printLogTable();
  } else if (strcmp(cmd, "H") == 0) {
    printHexDump(false);
  } else if (strcmp(cmd, "H ALL") == 0) {
    printHexDump(true);
  } else if (strcmp(cmd, "CLEAR CONFIRM") == 0) {
    resetHeader();
    Serial.println(F("Log logically cleared. Valid empty header written."));
  } else if (strcmp(cmd, "CLEAR") == 0) {
    Serial.println(F("[PROTECTED] Rejected. Send exact command: CLEAR CONFIRM"));
  } else if (strcmp(cmd, "WIPE CONFIRM") == 0) {
    wipeChipBlank();
  } else if (strcmp(cmd, "WIPE") == 0) {
    Serial.println(F("[PROTECTED] Rejected. Send exact command: WIPE CONFIRM"));
  } else {
    Serial.print(F("[?] Unknown command: "));
    Serial.println(cmd);
  }
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial) { ; }
  delay(100);
  printStatus();  // Read-only: safe across power cycles & resets
  printMenu();
}

void loop(void) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      cmdLen = 0;
      handleCommand(cmdBuf);
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

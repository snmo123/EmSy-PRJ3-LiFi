// lifi_scan_uno.ino - PRJ3 scan source: 16x16 laser reflection scan -> Nucleo -> LiFi -> Zybo
//
// Based on EMB/arduino/register_freertos (servo scanner, register drivers, FreeRTOS).
// Added for PRJ3:
//   - lifi_link_slave.h: SPI slave (D10..D13) + I2C slave 0x42 (A4/A5). The Nucleo reads the
//     scan map row by row (16 x uint16 per chunk) and sends it over the laser link to the Zybo.
//     Cells of the running scan that are not measured yet read 0xFFFF, so the Zybo/PC/HDMI
//     image fills in while the scan runs.
//   - l: continuous scanning (loop), D2 button: start one scan (or stop the loop).
// USB serial output is unchanged (X,Y,ADC,Measure_us lines), so pc/scan_ml/capture_scans.py
// still collects training data from the same sketch.
//
// FreeRTOS objects: rxQueue (UART RX ISR -> task), adcMutex + sampleReady counting semaphore
// (ADC ISR), semBtn binary semaphore (D2 INT0 -> task).
#include "register_freertos.h"
#include "lifi_link_slave.h"
#include <EEPROM.h>

// Uno: D5 servo A, D6 servo B, D8 laser control, A0 sensor, D2 button,
//      D10..D13 SPI slave and A4/A5 I2C slave to the Nucleo.
// One application task owns UART, scan state, and registerMillis().
static const uint8_t GRID = 16;
static const uint8_t TANK_SIDE_CM = 20;
static const uint8_t LASER_HEIGHT_CM = 11;
static const uint16_t SETTLE_MS = 70;
static const uint16_t APP_STACK_DEPTH = 384; // StackType_t elements (AVR: bytes).

static int center_a_us = 1500;
static int center_b_us = 1400;
static int us_per_step = 30;
static int servo_a_left_us;
static int servo_a_right_us;
// EEPROM layout: marker at 0, then the left and right 16-bit pulse values.
static const uint8_t A_CAL_MARKER = 0xA7;
// Separate version marker and record from the existing A-axis calibration.
static const int CORNER_EEPROM_ADDR = 8;
static const uint8_t CORNER_CAL_MARKER = 0xD1;
struct ServoPose {
    uint16_t a;
    uint16_t b;
};
// Order matches the corner test: (0,0), (15,0), (15,15), (0,15).
static ServoPose cornerPoses[4];
static ServoPose draftPoses[4];
static uint8_t draftMask;
static bool cornersCalibrated;
static bool manualPose;
static int bl_a = 0;
static int bl_b = 0;
static int cur_col = -1;
static int cur_row = -1;
static int us_a = 1500;
static int us_b = 1400;
static uint16_t cell_time_ms = 100;
// Full-range scan (default ON): 16x16 grid spread over the whole servo range,
// D5 servo A 0..180 deg and D6 servo B 0..180 deg (500..2500 us). 'w' toggles it;
// OFF uses the tank calibration (corners / servo A edges) as in the reference sketch.
static bool fullRange = true;
static const int FULL_MIN_US = 500;
static const int FULL_MAX_US = 2500;
// Scan range in full-range mode (PC "range A0 A1 B0 B1", degrees): grid column 0..15 maps
// rangeA0..rangeA1 on D5, row 0..15 maps rangeB0..rangeB1 on D6. Default 0..180 both.
static uint8_t rangeA0 = 0, rangeA1 = 180, rangeB0 = 0, rangeB1 = 180;
static int degToUs(int deg) { return FULL_MIN_US + (int)((long)(FULL_MAX_US - FULL_MIN_US) * deg / 180); }
// 8-bit map (ADC / 4, 0xFF = not measured yet): 256 B instead of 512 B. With 512 B the RAM left for
// FreeRTOS was too small and the scheduler could not create its timer task (sketch stopped at boot).
// USB X,Y,ADC lines keep the full 10-bit value; the Nucleo/LiFi map sends v*4+2 (+-2 ADC).
static volatile uint8_t scanMap[GRID][GRID];
static inline uint8_t mapCell(uint16_t adc) { uint16_t v = adc >> 2; return v > 254 ? 254 : (uint8_t)v; }
static inline uint16_t mapAdc(uint8_t v) { return (uint16_t)v * 4 + 2; }
static SemaphoreHandle_t semBtn;
static bool loopScan;
static uint16_t overrunCount;
static char commandLine[32];
static uint8_t commandLength;
static bool commandOverflow;

static int cell_us(int index, int center_us) {
    return center_us + ((2 * index - (GRID - 1)) * us_per_step) / 2;
}

static bool validServoAEndpoints(int left, int right) {
    return left >= 500 && left <= 2500 && right >= 500 && right <= 2500
        && abs(right - left) >= GRID - 1;
}

static int servoAPulse(int col) {
    if (!servo_a_left_us) {
        return cell_us(col, center_a_us);
    }
    // Use physical left/right ordering, including mounts with reversed pulses.
    const int steps = GRID - 1;
    long weighted = (long)servo_a_left_us * (steps - col) + (long)servo_a_right_us * col;
    return (weighted + steps / 2) / steps;
}

static int servoACenter() {
    return servo_a_left_us ? (servo_a_left_us + servo_a_right_us + 1) / 2 : center_a_us;
}

static void loadServoACalibration() {
    if (EEPROM.read(0) != A_CAL_MARKER) return;
    int16_t left, right;
    EEPROM.get(1, left);
    EEPROM.get(3, right);
    if (validServoAEndpoints(left, right)) {
        servo_a_left_us = left;
        servo_a_right_us = right;
    }
}

static void saveServoACalibration(int16_t left, int16_t right) {
    if (left == servo_a_left_us && right == servo_a_right_us) return;
    // Mark the record valid only after both endpoints have been written.
    EEPROM.update(0, 0);
    if (left) {
        EEPROM.put(1, left);
        EEPROM.put(3, right);
        EEPROM.update(0, A_CAL_MARKER);
    }
    servo_a_left_us = left;
    servo_a_right_us = right;
}

static bool validCornerPoses(const ServoPose (&poses)[4]) {
    for (const ServoPose &pose : poses) {
        if (pose.a < 500 || pose.a > 2500 || pose.b < 500 || pose.b > 2500) {
            return false;
        }
    }
    // Require corners in perimeter order with a nonzero, nonfolding sweep.
    bool clockwise = false;
    for (uint8_t i = 0; i < 4; ++i) {
        const ServoPose &p = poses[i];
        const ServoPose &q = poses[(i + 1) & 3];
        const ServoPose &r = poses[(i + 2) & 3];
        long turn = ((long)q.a - p.a) * ((long)r.b - q.b)
                  - ((long)q.b - p.b) * ((long)r.a - q.a);
        if (!turn || (i && (turn < 0) != clockwise)) return false;
        clockwise = turn < 0;
    }
    return true;
}

static void loadCornerCalibration() {
    if (EEPROM.read(CORNER_EEPROM_ADDR) == CORNER_CAL_MARKER) {
        EEPROM.get(CORNER_EEPROM_ADDR + 1, cornerPoses);
        cornersCalibrated = validCornerPoses(cornerPoses);
    }
}

static void saveCornerCalibration() {
    EEPROM.update(CORNER_EEPROM_ADDR, 0);
    EEPROM.put(CORNER_EEPROM_ADDR + 1, draftPoses);
    EEPROM.update(CORNER_EEPROM_ADDR, CORNER_CAL_MARKER);
    loadCornerCalibration();
    draftMask = 0;
}

static uint16_t interpolateCorners(uint16_t ServoPose::*axis, int col, int row) {
    const int last = GRID - 1;
    long near = (long)(cornerPoses[0].*axis) * (last - col) + (long)(cornerPoses[1].*axis) * col;
    long far = (long)(cornerPoses[3].*axis) * (last - col) + (long)(cornerPoses[2].*axis) * col;
    return (near * (last - row) + far * row + (last * last) / 2) / (last * last);
}

static int cornerCenter(uint16_t ServoPose::*axis) {
    return (cornerPoses[0].*axis + cornerPoses[1].*axis
          + cornerPoses[2].*axis + cornerPoses[3].*axis + 2) / 4;
}

static bool validGeometry(int step, int backlashA, int backlashB) {
    long span = (long)(GRID - 1) * step / 2;
    bool validA = servo_a_left_us || (center_a_us - span - abs(backlashA) >= 500
        && center_a_us + span + abs(backlashA) <= 2500);
    return validA
        && center_b_us - span - abs(backlashB) >= 500
        && center_b_us + span + abs(backlashB) <= 2500;
}

static void center() {
    us_a = cornersCalibrated ? cornerCenter(&ServoPose::a) : servoACenter();
    us_b = cornersCalibrated ? cornerCenter(&ServoPose::b) : center_b_us;
    servoWriteA(us_a);
    servoWriteB(us_b);
    cur_col = -1;
    cur_row = -1;
    manualPose = false;
}

static int fullPulse(int i, uint8_t d0, uint8_t d1) {
    return degToUs(d0 + (int)(((long)d1 - d0) * i / (GRID - 1)));
}

static void goto_cell(int col, int row) {
    manualPose = false;
    if (fullRange) {
        if (col != cur_col) servoWriteA(us_a = fullPulse(col, rangeA0, rangeA1));
        if (row != cur_row) servoWriteB(us_b = fullPulse(row, rangeB0, rangeB1));
    } else if (cornersCalibrated) {
        if (col != cur_col || row != cur_row) {
            us_a = interpolateCorners(&ServoPose::a, col, row);
            us_b = interpolateCorners(&ServoPose::b, col, row);
            servoWriteA(us_a);
            servoWriteB(us_b);
        }
    } else {
        if (col != cur_col) {
            us_a = servoAPulse(col)
                 - ((cur_col >= 0 && col < cur_col) ? bl_a : 0);
            int low = servo_a_left_us ? min(servo_a_left_us, servo_a_right_us) : 500;
            int high = servo_a_left_us ? max(servo_a_left_us, servo_a_right_us) : 2500;
            us_a = constrain(us_a, low, high);
            servoWriteA(us_a);
        }
        if (row != cur_row) {
            us_b = cell_us(row, center_b_us)
                 - ((cur_row >= 0 && row < cur_row) ? bl_b : 0);
            us_b = constrain(us_b, 500, 2500);
            servoWriteB(us_b);
        }
    }
    cur_col = col;
    cur_row = row;
}

static void reportServoACalibration() {
    RegisterSerial.print(F("Servo A calibration: "));
    if (!servo_a_left_us) {
        RegisterSerial.println(F("unset (default pulse range)"));
        return;
    }
    RegisterSerial.print(servo_a_left_us);
    RegisterSerial.print(F(" us left, "));
    RegisterSerial.print(servo_a_right_us);
    RegisterSerial.println(F(" us right"));
}

static void reportCornerCalibration() {
    if (!cornersCalibrated) {
        RegisterSerial.println(F("Corner calibration: unset"));
        return;
    }
    for (uint8_t i = 0; i < 4; ++i) {
        RegisterSerial.print(F("Corner "));
        RegisterSerial.print(i);
        RegisterSerial.print(F(": A="));
        RegisterSerial.print(cornerPoses[i].a);
        RegisterSerial.print(F(" B="));
        RegisterSerial.println(cornerPoses[i].b);
    }
}

static void cornerCalibrationCommand(int index) {
    if (index == -1) {
        laserWrite(false);
        EEPROM.update(CORNER_EEPROM_ADDR, 0);
        cornersCalibrated = false;
        draftMask = 0;
        center();
        reportCornerCalibration();
    } else if (index == 4) {
        if (draftMask != 0x0F || !validCornerPoses(draftPoses)) {
            RegisterSerial.println(F("Save all 4 corners in order before f 4"));
            return;
        }
        laserWrite(false);
        saveCornerCalibration();
        center();
        reportCornerCalibration();
    } else if (index >= 0 && index < 4 && manualPose) {
        draftPoses[index] = { (uint16_t)us_a, (uint16_t)us_b };
        draftMask |= _BV(index);
        RegisterSerial.print(F("Recorded corner "));
        RegisterSerial.println(index);
    } else {
        RegisterSerial.println(F("Use u A B to aim, then f 0..3"));
    }
}

static void report() {
    RegisterSerial.print(F("col="));
    RegisterSerial.print(cur_col);
    RegisterSerial.print(F(" row="));
    RegisterSerial.print(cur_row);
    RegisterSerial.print(F(" A="));
    RegisterSerial.print(us_a);
    RegisterSerial.print(F("us B="));
    RegisterSerial.print(us_b);
    RegisterSerial.print(F("us step="));
    RegisterSerial.print(us_per_step);
    RegisterSerial.print(F(" blA="));
    RegisterSerial.print(bl_a);
    RegisterSerial.print(F(" blB="));
    RegisterSerial.println(bl_b);
}

static void waitMs(uint32_t duration) {
    uint32_t start = registerMillis();
    while (registerMillis() - start < duration) {
        vTaskDelay(1);
    }
}

// While a scan/test owns the device, only x is accepted; other input is discarded.
static bool stopRequested() {
    bool stop = false;
    if (linkScanReq == 0) {  // PC "scan stop" via the Nucleo
        linkTakeScanReq();
        stop = true;
    }
    while (RegisterSerial.available()) {
        if (RegisterSerial.read() == 'x') {
            stop = true;
        }
    }
    if (stop) {
        laserWrite(false);
    }
    return stop;
}

static bool waitOrStop(uint32_t duration) {
    uint32_t start = registerMillis();
    do {
        if (stopRequested()) {
            return false;
        }
        if (registerMillis() - start >= duration) {
            break;
        }
        vTaskDelay(1);
    } while (true);
    return true;
}

static void testSensor() {
    uint16_t adc = adcAverage();
    RegisterSerial.print(F("ADC: "));
    RegisterSerial.print(adc);
    RegisterSerial.print(F(" | Voltage: "));
    RegisterSerial.print(adc * 5.0 / 1023.0, 3);
    RegisterSerial.println(F(" V")); // Assumes measured AVcc is 5.0 V.
}

static void printMap() {
    uint16_t minADC = 1023;
    uint16_t maxADC = 0;
    RegisterSerial.println(F("\n===== RAW ADC MAP ====="));
    RegisterSerial.print(F("Y/X"));
    for (uint8_t col = 0; col < GRID; ++col) {
        RegisterSerial.print(',');
        RegisterSerial.print(col);
    }
    RegisterSerial.println();
    for (uint8_t row = 0; row < GRID; ++row) {
        RegisterSerial.print(row);
        for (uint8_t col = 0; col < GRID; ++col) {
            uint16_t value = mapAdc(scanMap[row][col]);  // stored as ADC/4 (+-2)
            RegisterSerial.print(',');
            RegisterSerial.print(value);
            if (value < minADC) minADC = value;
            if (value > maxADC) maxADC = value;
        }
        RegisterSerial.println();
    }
    uint16_t drops;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { drops = uartDrops; }
    RegisterSerial.println(F("\n===== SCAN STATISTICS ====="));
    RegisterSerial.print(F("Minimum ADC: "));
    RegisterSerial.println(minADC);
    RegisterSerial.print(F("Maximum ADC: "));
    RegisterSerial.println(maxADC);
    RegisterSerial.print(F("ADC Range: "));
    RegisterSerial.println(maxADC - minADC);
    RegisterSerial.print(F("Deadline Overruns: "));
    RegisterSerial.println(overrunCount);
    RegisterSerial.print(F("UART Drops (since boot): "));
    RegisterSerial.println(drops);
    RegisterSerial.println(F("===== SCAN COMPLETE ====="));
}

static int slewA = 1500, slewB = 1400;
static bool slewing;
static const int SLEW_US = 20;  // per call (one RTOS tick ~15 ms)

static int stepToward(int cur, int target) {
    if (cur < target) return min(cur + SLEW_US, target);
    if (cur > target) return max(cur - SLEW_US, target);
    return cur;
}

static void servoSlew() {
    us_a = stepToward(us_a, slewA);
    us_b = stepToward(us_b, slewB);
    servoWriteA(us_a);
    servoWriteB(us_b);
    if (us_a == slewA && us_b == slewB) slewing = false;
}

static void abortScan() {
    loopScan = false;
    laserWrite(false);
    center();
    RegisterSerial.println(F("SCAN ABORTED"));
}

static void scan_once() {
    slewing = false;  // a scan takes over the servos
    overrunCount = 0;
    RegisterSerial.println(F("\n===== SCAN START ====="));
    RegisterSerial.println(F("Grid: 16x16"));
    RegisterSerial.print(F("Tank sides (cm): "));
    RegisterSerial.print(TANK_SIDE_CM);
    RegisterSerial.print('x');
    RegisterSerial.println(TANK_SIDE_CM);
    RegisterSerial.print(F("Laser height (cm): "));
    RegisterSerial.println(LASER_HEIGHT_CM);
    if (fullRange) {
        RegisterSerial.print(F("Range: D5 "));
        RegisterSerial.print(rangeA0);
        RegisterSerial.print(F(".."));
        RegisterSerial.print(rangeA1);
        RegisterSerial.print(F(" deg, D6 "));
        RegisterSerial.print(rangeB0);
        RegisterSerial.print(F(".."));
        RegisterSerial.print(rangeB1);
        RegisterSerial.println(F(" deg (500..2500 us = 0..180)"));
    }
    else if (cornersCalibrated) reportCornerCalibration();
    else reportServoACalibration();
    RegisterSerial.print(F("Cell period: "));
    RegisterSerial.print(cell_time_ms);
    RegisterSerial.println(F(" ms"));
    RegisterSerial.println(F("X,Y,ADC,Measure_us"));
    linkNewScan();  // Nucleo/Zybo: new map, all cells unmeasured
    uint32_t t0 = registerMillis();
    laserWrite(false);
    goto_cell(0, 0);
    if (!waitOrStop(fullRange ? 700 : 400)) {  // up to a 90 deg move from center
        abortScan();
        return;
    }
    laserWrite(true);

    for (uint8_t row = 0; row < GRID; ++row) {
        for (uint8_t k = 0; k < GRID; ++k) {
            if (stopRequested()) {
                abortScan();
                return;
            }
            uint8_t col = (row & 1) ? (GRID - 1 - k) : k;
            uint32_t cellStart = registerMillis();
            goto_cell(col, row);
            if (!waitOrStop(SETTLE_MS)) {
                abortScan();
                return;
            }
            uint32_t adcStart = registerMicros();
            uint16_t adc = adcAverage();
            uint32_t measureTime = registerMicros() - adcStart;
            if (stopRequested()) {
                abortScan();
                return;
            }
            scanMap[row][col] = mapCell(adc);  // one byte: atomic for the SPI ISR
            RegisterSerial.print(col);
            RegisterSerial.print(',');
            RegisterSerial.print(row);
            RegisterSerial.print(',');
            RegisterSerial.print(adc);
            RegisterSerial.print(',');
            RegisterSerial.println(measureTime);

            while (registerMillis() - cellStart < cell_time_ms) {
                if (!waitOrStop(1)) {
                    abortScan();
                    return;
                }
            }
            // Includes RTOS scheduling and wait overshoot in the actual period.
            if (registerMillis() - cellStart > cell_time_ms) ++overrunCount;
        }
    }
    uint32_t scanTime = registerMillis() - t0;
    laserWrite(false);
    center();
    RegisterSerial.print(F("\nTotal Scan Time: "));
    RegisterSerial.print(scanTime);
    RegisterSerial.println(F(" ms"));
    printMap();
}

static void corners() {
    laserWrite(true);
    for (uint8_t i = 0; i < 4; ++i) {
        goto_cell((i == 1 || i == 2) ? GRID - 1 : 0,
                  (i >= 2) ? GRID - 1 : 0);
        report();
        if (!waitOrStop(2000)) break;
    }
    laserWrite(false);
    center();
}

static bool adjustBacklash(int delta) {
    int candidate = bl_a + delta;
    if (candidate < -500 || candidate > 500
        || !validGeometry(us_per_step, candidate, bl_b)) {
        return false;
    }
    bl_a = candidate;
    // Force recalculation even if the next command repeats the same cell.
    center();
    return true;
}

static void backlash_test() {
    RegisterSerial.println(F("Backlash test: + / - / x"));
    laserWrite(true);
    uint8_t phase = 0;
    uint32_t phaseStart = registerMillis();
    goto_cell(5, 8);
    for (;;) {
        while (RegisterSerial.available()) {
            int ch = RegisterSerial.read();
            if (ch == 'x') {
                laserWrite(false);
                center();
                return;
            }
            if (ch == '+' || ch == '-') {
                laserWrite(false);
                if (!adjustBacklash(ch == '+' ? 2 : -2)) {
                    RegisterSerial.println(F("Invalid geometry"));
                }
                report();
                goto_cell(5, 8);
                phase = 0;
                phaseStart = registerMillis();
                laserWrite(true);
            }
        }
        uint32_t hold = (phase == 0 || phase == 2) ? 400 : 2000;
        if (registerMillis() - phaseStart >= hold) {
            phase = (phase + 1) & 3;
            goto_cell(phase == 0 ? 5 : phase == 2 ? 11 : 8, 8);
            if (phase == 1 || phase == 3) {
                RegisterSerial.print(phase == 1 ? F("From LEFT: ") : F("From RIGHT: "));
                report();
            }
            phaseStart = registerMillis();
        }
        vTaskDelay(1);
    }
}

static void printGuide() {
    RegisterSerial.println(F("\nLASER SCANNING SYSTEM / FreeRTOS / 16x16"));
    RegisterSerial.println(F("Send each command with Newline at 115200 baud."));
    RegisterSerial.println(F("s: scan | x: stop + laser OFF | c: center"));
    RegisterSerial.println(F("e: corners | b: backlash test | t: ADC"));
    RegisterSerial.println(F("g X Y: cell (0..15) | u A B: pulse (500..2500 us)"));
    RegisterSerial.println(F("a LEFT RIGHT: save servo A tank-edge pulses | a 0 0: clear"));
    RegisterSerial.println(F("f 0..3: record aim | f 4: save four corners | f -1: clear"));
    RegisterSerial.println(F("k N: step (1..60 us) | p N: period (80..1000 ms)"));
    RegisterSerial.println(F("+ / -: backlash A +/-2 us | 1 / 0: laser ON / OFF"));
    RegisterSerial.println(F("l: continuous scan on/off | L: on | D2 button: one scan"));
    RegisterSerial.println(F("w: scan range full 180x180 deg <-> tank calibration"));
    RegisterSerial.println(F("PC viewer scan buttons also arrive via Nucleo I2C"));
    RegisterSerial.println(F("h: help | r: status | n: Nucleo link counters"));
}

// Strict bounded integer arguments: missing values never become cell (0,0).
static bool parseArguments(const char *text, uint8_t count, int &a, int &b) {
    for (uint8_t i = 0; i < count; ++i) {
        while (*text == ' ' || *text == '\t') ++text;
        bool negative = (*text == '-');
        if (*text == '-' || *text == '+') ++text;
        if (*text < '0' || *text > '9') return false;
        long value = 0;
        while (*text >= '0' && *text <= '9') {
            value = value * 10 + (*text++ - '0');
            if (value > 32767) return false;
        }
        if (*text && *text != ' ' && *text != '\t') return false;
        int result = negative ? -value : value;
        if (i == 0) a = result; else b = result;
    }
    while (*text == ' ' || *text == '\t') ++text;
    return *text == '\0';
}

static void processCommand(char *line) {
    while (*line == ' ' || *line == '\t') ++line;
    if (!*line) return;
    char cmd = *line++;
    int a = 0, b = 0;
    uint8_t count = (cmd == 'g' || cmd == 'u' || cmd == 'a') ? 2
                  : (cmd == 'k' || cmd == 'p' || cmd == 'f') ? 1 : 0;
    if (!parseArguments(line, count, a, b)) {
        RegisterSerial.println(F("Invalid arguments; send h for help"));
        return;
    }
    switch (cmd) {
        case 's': scan_once(); break;
        case 'w':
            fullRange = !fullRange;
            RegisterSerial.println(fullRange ? F("Scan range: full 180 x 180 deg")
                                             : F("Scan range: tank calibration"));
            return;
        case 'L':
            loopScan = true;
            RegisterSerial.println(F("Continuous scan ON (x to stop)"));
            return;
        case 'l':
            loopScan = !loopScan;
            RegisterSerial.println(loopScan ? F("Continuous scan ON (x to stop)") : F("Continuous scan OFF"));
            return;
        case 'n': {
            uint16_t c, sh, i2;
            uint8_t sq;
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c = linkChunks; sh = linkShort; i2 = linkI2c; sq = linkSeq; }
            RegisterSerial.print(F("Nucleo link: chunks="));
            RegisterSerial.print(c);
            RegisterSerial.print(F(" short="));
            RegisterSerial.print(sh);
            RegisterSerial.print(F(" i2c="));
            RegisterSerial.print(i2);
            RegisterSerial.print(F(" scan_seq="));
            RegisterSerial.println(sq);
            return;
        }
        case 'x': laserWrite(false); center(); break;
        case 'c': center(); report(); break;
        case 'e': corners(); break;
        case 'b': backlash_test(); break;
        case 't': testSensor(); break;
        case 'r':
            report();
            reportServoACalibration();
            reportCornerCalibration();
            break;
        case 'h': printGuide(); break;
        case '1': laserWrite(true); RegisterSerial.println(F("Laser ON")); break;
        case '0': laserWrite(false); RegisterSerial.println(F("Laser OFF")); break;
        case 'g':
            if (a < 0 || a >= GRID || b < 0 || b >= GRID) break;
            goto_cell(a, b);
            if (!waitOrStop(400)) {
                center();
                return;
            }
            report();
            testSensor();
            return;
        case 'u':
            if (a < 500 || a > 2500 || b < 500 || b > 2500) break;
            servoWriteA(a);
            servoWriteB(b);
            us_a = a;
            us_b = b;
            cur_col = cur_row = -1;
            manualPose = true;
            report();
            return;
        case 'f':
            cornerCalibrationCommand(a);
            return;
        case 'a':
            if (!(a == 0 && b == 0) && !validServoAEndpoints(a, b)) break;
            laserWrite(false);
            saveServoACalibration(a, b);
            center();
            reportServoACalibration();
            return;
        case 'k':
            if (a < 1 || a > 60 || !validGeometry(a, bl_a, bl_b)) break;
            us_per_step = a;
            center();
            report();
            return;
        case 'p':
            if (a < 80 || a > 1000) break;
            cell_time_ms = a;
            RegisterSerial.print(F("Cell period: "));
            RegisterSerial.println(cell_time_ms);
            return;
        case '+':
        case '-':
            if (!adjustBacklash(cmd == '+' ? 2 : -2)) break;
            report();
            return;
        default:
            RegisterSerial.println(F("Unknown command; send h for help"));
            return;
    }
    if (count || cmd == '+' || cmd == '-') {
        RegisterSerial.println(F("Value out of range / invalid geometry"));
    }
}

static void applicationTask(void *) {
    center();
    waitMs(500);
    printGuide();
    for (;;) {
        while (RegisterSerial.available()) {
            char ch = RegisterSerial.read();
            if (ch == '\r' || ch == '\n') {
                commandLine[commandLength] = '\0';
                if (commandOverflow) {
                    RegisterSerial.println(F("Command too long"));
                } else {
                    processCommand(commandLine);
                }
                commandLength = 0;
                commandOverflow = false;
            } else if (commandLength < sizeof(commandLine) - 1) {
                commandLine[commandLength++] = ch;
            } else {
                commandOverflow = true;
            }
        }
        if (linkServoReq) {  // PC angle slider: D5/D6 degrees -> pulse 500..2500 us
            uint8_t da, db;
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { da = linkServoA; db = linkServoB; linkServoReq = 0; }
            if (da > 180) da = 180;
            if (db > 180) db = 180;
            // Move gradually (servoSlew below): a 150 deg jump of two servos at once draws a current
            // spike that can sag the shared 5 V (laser/LiFi link). ~1.8 deg per tick, 180 deg in ~1.5 s.
            slewA = degToUs(da);
            slewB = degToUs(db);
            slewing = true;
            cur_col = cur_row = -1;
            manualPose = true;
            RegisterSerial.print(F("PC: servo D5 "));
            RegisterSerial.print(da);
            RegisterSerial.print(F(" deg D6 "));
            RegisterSerial.print(db);
            RegisterSerial.println(F(" deg"));
        }
        if (linkRangeReq) {  // PC scan range, used from the next scan
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                rangeA0 = min(linkRange[0], (uint8_t)180);
                rangeA1 = min(linkRange[1], (uint8_t)180);
                rangeB0 = min(linkRange[2], (uint8_t)180);
                rangeB1 = min(linkRange[3], (uint8_t)180);
                linkRangeReq = 0;
            }
            fullRange = true;
            RegisterSerial.print(F("PC: scan range D5 "));
            RegisterSerial.print(rangeA0);
            RegisterSerial.print(F(".."));
            RegisterSerial.print(rangeA1);
            RegisterSerial.print(F(" D6 "));
            RegisterSerial.print(rangeB0);
            RegisterSerial.print(F(".."));
            RegisterSerial.println(rangeB1);
        }
        if (slewing) servoSlew();
        uint8_t req = linkTakeScanReq();
        if (req == 0) {
            loopScan = false;
            laserWrite(false);
            RegisterSerial.println(F("PC: scan stop"));
        } else if (req == 1) {
            RegisterSerial.println(F("PC: one scan"));
            scan_once();
        } else if (req == 2) {
            loopScan = true;
            RegisterSerial.println(F("PC: continuous scan ON"));
        }
        if (xSemaphoreTake(semBtn, 0) == pdTRUE) {
            waitMs(30);  // debounce: still pressed?
            if (!(PIND & _BV(PD2))) {
                if (loopScan) {
                    loopScan = false;
                    RegisterSerial.println(F("Continuous scan OFF (button)"));
                } else {
                    scan_once();
                }
            }
            while (xSemaphoreTake(semBtn, 0) == pdTRUE) {}
        }
        if (loopScan && !commandLength) {
            scan_once();
            if (loopScan && !waitOrStop(1000)) abortScan();
        }
        vTaskDelay(1);
    }
}

// Raw polled UART output for setup(): RegisterSerial yields to the scheduler and must not be
// used before it starts. Each boot stage is printed so a silent halt shows where it stopped.
static void bootMsg(const char *s) {
    for (char c; (c = pgm_read_byte(s)) != 0; ++s) {
        while (!(UCSR0A & _BV(UDRE0))) {}
        UDR0 = c;
    }
    while (!(UCSR0A & _BV(UDRE0))) {}
}
#define BOOT(msg) bootMsg(PSTR(msg "\r\n"))

// FreeRTOS failure hooks: the library default blinks D13, which is SPI SCK here (pin fight with
// the Nucleo) and says nothing. Report on the USB serial port instead, then stop.
extern "C" void vApplicationMallocFailedHook(void) {
    cli();
    BOOT("FATAL: FreeRTOS malloc failed (RAM full)");
    for (;;) {}
}
extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *name) {
    cli();
    BOOT("FATAL: FreeRTOS stack overflow in task:");
    for (; *name; ++name) {
        while (!(UCSR0A & _BV(UDRE0))) {}
        UDR0 = *name;
    }
    for (;;) {}
}

// D2 (INT0) button to GND. Only gives a semaphore; the task debounces.
static void onButton() {
    xSemaphoreGiveFromISR(semBtn, NULL);
}

void setup() {
    loadServoACalibration();
    loadCornerCalibration();
    center();
    registerHardwareInit();
    BOOT("\r\nboot: lifi_scan_uno hw ok");
    if (!registerRtosInit()) {
        BOOT("FATAL: rtos objects (heap)");
        registerFatal();
    }
    semBtn = xSemaphoreCreateBinary();
    if (!semBtn) {
        BOOT("FATAL: semBtn (heap)");
        registerFatal();
    }
    for (uint8_t r = 0; r < GRID; ++r)
        for (uint8_t c = 0; c < GRID; ++c) scanMap[r][c] = 0xFF;
    linkSlaveInit(scanMap);
    BOOT("boot: Nucleo link (SPI slave, I2C 0x42) ok");
    DDRD &= ~_BV(PD2);
    PORTD |= _BV(PD2);  // internal pull-up
    attachInterrupt(digitalPinToInterrupt(2), onButton, FALLING);
    if (xTaskCreate(applicationTask, "scan", APP_STACK_DEPTH, NULL, 1, NULL) != pdPASS) {
        BOOT("FATAL: scan task (heap)");
        registerFatal();
    }
    {   // vTaskStartScheduler() still allocates the idle task and the timer task + queue (~470 B)
        uint16_t lo = 0, hi = 1500;
        while (lo < hi) {
            uint16_t mid = (lo + hi + 1) / 2;
            void *p = malloc(mid);
            if (p) { free(p); lo = mid; } else { hi = mid - 1; }
        }
        char t[8];
        uint8_t k = 0;
        do { t[k++] = '0' + lo % 10; lo /= 10; } while (lo);
        BOOT("boot: free heap before scheduler (bytes):");
        while (k) { while (!(UCSR0A & _BV(UDRE0))) {} UDR0 = t[--k]; }
        BOOT("");
    }
    // Arduino_FreeRTOS starts the scheduler after setup() returns.
}

void loop() {
    // Arduino_FreeRTOS invokes loop() from its idle task; keep it nonblocking.
}

#pragma once
// lifi_link_slave.h - Uno scan map -> Nucleo (SPI slave 35 B chunks + I2C slave 0x42 status)
//
// The Nucleo firmware reads the scan map exactly like the old picture source (docs/PROTOCOL.md):
//   SPI chunk 35 B : 0x5B | (scan_seq<<4 | row) | 16 cells x uint16 little-endian (32 B) | sum(bytes 1..33)
//                    0x5B (picture Uno sends 0x5A) tells the Nucleo this is the scanner, so it works
//                    without I2C. chunk index = scan row 0..15, 16 chunks = 256 cells = 512 B
//   SPI MOSI       : byte 0 = 0x80|row -> send that row in this same chunk (no I2C SEEK needed)
//                    byte 1 = 0x40|a   -> scan command a: 0 stop, 1 one scan, 2 continuous (0 = none)
//                    byte 1 = 0x48, byte 2 = D5 deg, byte 3 = D6 deg (0..180) -> move servos (PC slider)
//                    byte 1 = 0x49, bytes 2..5 = D5 start, D5 end, D6 start, D6 end (deg) -> scan range
//   I2C read  4 B  : 0xC3, 0x81 (bit7 = scan-map source), scan_seq & 0x7F, current row
//   I2C write 2 B  : 0x01 SELECT (row 0) / 0x04 SEEK row
//                    0x05 SCAN arg: 0 stop, 1 one scan, 2 continuous (PC viewer -> Nucleo "scan ..." -> here)
// A cell that is not measured yet in the current scan is 0xFFFF (Zybo shows it gray).
//
// Bytes are produced one at a time inside the SPI interrupt (about 2 us each), so the servo
// pulse ISR (Timer1) is never blocked for long. Each 16-bit cell is latched when its low byte
// is sent, so a cell written by the scan task between the two bytes cannot tear.
//
// Pins: D10 SS (PB2), D11 MOSI, D12 MISO, D13 SCK, A4 SDA, A5 SCL (4.7 k pull-ups to 5 V on the Nucleo side)
// Include after register_freertos.h, in ONE translation unit only (defines ISR vectors).

#define LINK_I2C_ADDR 0x42
#define LINK_CHUNK_LEN 35

static volatile uint8_t linkRow;      // chunk (= scan row) being sent
static volatile uint8_t linkSeq;      // scan number, +1 at every scan start
static volatile uint8_t linkPos;      // bytes clocked out in this SS window
static volatile uint8_t linkSum;
static volatile uint16_t linkLatch;
static volatile uint16_t linkChunks, linkShort, linkI2c;
static volatile uint8_t (*linkMap)[16];  // scanMap owned by the sketch (ADC/4, 0xFF = not measured)
static volatile uint8_t linkScanReq = 0xFF;  // 0xFF none, else 0x05 argument (read by the scan task)
static volatile uint8_t linkServoA, linkServoB, linkServoReq;  // PC angle request (degrees)
static volatile uint8_t linkRange[4], linkRangeReq;              // PC scan range (degrees)
static volatile uint8_t linkPend;                                // 0x48 / 0x49 parameter command in progress

static uint8_t linkByte(uint8_t p) {
    if (p == 1) return (uint8_t)((linkSeq << 4) | (linkRow & 0x0F));
    uint8_t i = p - 2;  // 0..31
    if (!(i & 1)) {
        uint8_t c = linkMap[linkRow & 0x0F][i >> 1];
        linkLatch = (c == 0xFF) ? 0xFFFF : (uint16_t)c * 4 + 2;
        return (uint8_t)linkLatch;
    }
    return (uint8_t)(linkLatch >> 8);
}

// Restart the chunk at the given row. Call with interrupts disabled (ISR or ATOMIC_BLOCK).
static void linkRestart(uint8_t row) {
    linkRow = row & 0x0F;
    linkPos = 0;
    linkPend = 0;  // a parameter command never continues into the next chunk
    linkSum = 0;
    SPDR = 0x5B;  // first byte is ready before SS goes low (0x5B = scan-map source)
}

ISR(SPI_STC_vect) {
    uint8_t rx = SPDR;  // byte just received from the Nucleo (MOSI)
    uint8_t p = linkPos + 1;
    linkPos = p;
    uint8_t v;
    if (p == 1 && (rx & 0x80)) {
        linkRow = rx & 0x0F;  // row requested by the Nucleo, sent from byte 1 on
    } else if (p == 2) {
        linkPend = (rx == 0x48 || rx == 0x49) ? rx : 0;
        if ((rx & 0xC0) == 0x40 && (rx & 0x3F) <= 2) linkScanReq = rx & 0x3F;  // scan command (I2C not wired)
    } else if (linkPend == 0x48 && p <= 4) {  // servo angles
        if (p == 3) linkServoA = rx;
        else {
            linkServoB = rx;
            linkPend = 0;
            linkServoReq = 1;
        }
    } else if (linkPend == 0x49 && p <= 6) {  // scan range
        linkRange[p - 3] = rx;
        if (p == 6) {
            linkPend = 0;
            linkRangeReq = 1;
        }
    }
    if (p < LINK_CHUNK_LEN - 1) {
        v = linkByte(p);
        linkSum += v;
    } else if (p == LINK_CHUNK_LEN - 1) {
        v = linkSum;
    } else {
        v = 0x00;
    }
    SPDR = v;
}

// SS (D10 = PB2) rising edge = end of one chunk read
ISR(PCINT0_vect) {
    if (!(PINB & _BV(PB2))) return;
    if (linkPos >= LINK_CHUNK_LEN) {
        ++linkChunks;
        linkRestart(linkRow + 1);
    } else {
        ++linkShort;  // aborted read: send the same row again
        linkRestart(linkRow);
    }
}

static volatile uint8_t i2cRx[4], i2cRxN, i2cTx[4], i2cTxI;
static uint8_t linkTwiErr;

#define LINK_TWCR_ACK (_BV(TWINT) | _BV(TWEA) | _BV(TWEN) | _BV(TWIE))

ISR(TWI_vect) {
    switch (TWSR & 0xF8) {
    case 0x60:
    case 0x68:
        i2cRxN = 0;
        break;
    case 0x80:
        if (i2cRxN < sizeof i2cRx) i2cRx[i2cRxN++] = TWDR;
        break;
    case 0xA0:  // STOP: apply the command
        if (i2cRxN >= 2) {
            if (i2cRx[0] == 0x01) linkRestart(0);          // SELECT: start of map
            else if (i2cRx[0] == 0x04) linkRestart(i2cRx[1]);  // SEEK row
            else if (i2cRx[0] == 0x05 && i2cRx[1] <= 2) linkScanReq = i2cRx[1];  // SCAN request
        }
        i2cRxN = 0;
        break;
    case 0xA8:
    case 0xB0:
        i2cTx[0] = 0xC3;
        i2cTx[1] = 0x81;  // bit7: scan-map source, 1 map
        i2cTx[2] = linkSeq & 0x7F;
        i2cTx[3] = linkRow;
        i2cTxI = 0;
        ++linkI2c;
        // fallthrough
    case 0xB8:
        TWDR = (i2cTxI < sizeof i2cTx) ? i2cTx[i2cTxI++] : 0xFF;
        break;
    case 0x00:  // bus error: release the bus; reset TWI if it keeps happening (stuck/noisy lines)
        if (++linkTwiErr > 20) {
            TWCR = 0;
            linkTwiErr = 0;
        }
        TWCR = LINK_TWCR_ACK | _BV(TWSTO);
        return;
    default:
        break;
    }
    TWCR = LINK_TWCR_ACK;
}

static void linkSlaveInit(volatile uint8_t (*map)[16]) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        linkMap = map;
        // SPI slave: MISO output, SS/MOSI/SCK inputs (PB0 laser output is left alone)
        DDRB = (DDRB & ~(_BV(PB2) | _BV(PB3) | _BV(PB5))) | _BV(PB4);
        PORTB |= _BV(PB2);  // SS pull-up: deselected while the Nucleo is off
        SPCR = _BV(SPE) | _BV(SPIE);
        linkRestart(0);
        PCICR |= _BV(PCIE0);
        PCMSK0 = _BV(PCINT2);
        // TWI slave. Internal pull-ups ON: with A4/A5 unconnected (SPI-only wiring) floating lines
        // cause TWI bus-error interrupts without end and the sketch stops. With the external
        // 4.7 k to 5 V the internal ~35 k in parallel does no harm.
        PORTC |= _BV(PC4) | _BV(PC5);
        TWAR = (LINK_I2C_ADDR << 1);
        TWCR = LINK_TWCR_ACK;
    }
}

// Take the pending scan request from the Nucleo (0xFF = none).
static uint8_t linkTakeScanReq() {
    uint8_t r;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        r = linkScanReq;
        linkScanReq = 0xFF;
    }
    return r;
}

// New scan: bump the sequence number (Zybo starts a new map) and mark all cells unmeasured.
static void linkNewScan() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { ++linkSeq; }
    for (uint8_t r = 0; r < 16; ++r) {
        for (uint8_t c = 0; c < 16; ++c) {
            linkMap[r][c] = 0xFF;
        }
    }
}

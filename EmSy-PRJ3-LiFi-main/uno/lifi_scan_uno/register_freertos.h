#pragma once

#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "This register driver requires an ATmega328P Uno at 16 MHz"
#endif

// Hardware: D5=PD5, D6=PD6, D8=PB0, A0=PC0.
// Timer1: servo pulses and time base. WDT: FreeRTOS tick.
// Include this header in ONE translation unit only: it defines ISR vectors.

// ---------------------------------------------------------------------------
// Shared driver state
// ---------------------------------------------------------------------------
static QueueHandle_t rxQueue;
static SemaphoreHandle_t adcMutex, sampleReady;
static volatile uint16_t pulseA = 3000, pulseB = 2800;
static volatile uint32_t timerHigh;
static volatile uint32_t adcSum;
static volatile uint8_t adcRemaining;
static volatile bool discardFirst;
static volatile uint16_t uartDrops;

// ---------------------------------------------------------------------------
// Laser and servo output
// ---------------------------------------------------------------------------
static void laserWrite(bool on) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (on) {
            PORTB |= _BV(PB0);
        } else {
            PORTB &= ~_BV(PB0);
        }
    }
}

static void servoWriteA(int us) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        pulseA = (uint16_t)us * 2;
    }
}

static void servoWriteB(int us) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        pulseB = (uint16_t)us * 2;
    }
}

ISR(TIMER1_OVF_vect) {
    timerHigh += 32768UL;
}

ISR(TIMER1_COMPA_vect) {
    static bool falling;
    static uint16_t a;

    if (!falling) {
        a = pulseA;
        PORTD |= _BV(PD5) | _BV(PD6);
        OCR1B = OCR1A + pulseB;
        OCR1A += a;
    } else {
        PORTD &= ~_BV(PD5);
        OCR1A += 40000U - a;
    }

    falling = !falling;
}

ISR(TIMER1_COMPB_vect) {
    PORTD &= ~_BV(PD6);
}

// ---------------------------------------------------------------------------
// Timer1 time base (Timer0 is disabled)
// ---------------------------------------------------------------------------
static uint32_t registerMicros() {
    uint32_t high;
    uint16_t low;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        high = timerHigh;
        low = TCNT1;
        if ((TIFR1 & _BV(TOV1)) && low < 65535U) {
            high += 32768UL;
        }
    }

    return high + low / 2;
}

static uint32_t registerMillis() {
    static uint32_t last, milliseconds;
    static uint16_t remainder;

    uint32_t now = registerMicros();
    uint32_t elapsed = now - last;
    last = now;
    elapsed += remainder;
    milliseconds += elapsed / 1000;
    remainder = elapsed % 1000;

    return milliseconds;
}

// ---------------------------------------------------------------------------
// UART receive interrupt and queue
// ---------------------------------------------------------------------------
ISR(USART_RX_vect) {
    uint8_t status = UCSR0A;
    char ch = UDR0;

    if (status & (_BV(FE0) | _BV(DOR0) | _BV(UPE0))) {
        ++uartDrops;
        return;
    }

    if (xQueueSendFromISR(rxQueue, &ch, NULL) != pdPASS) {
        ++uartDrops;
    }

    // AVR port schedules on the next WDT tick; no Cortex-M yield macro here.
}

// ---------------------------------------------------------------------------
// ADC: discard first conversion, then average 20 samples
// ---------------------------------------------------------------------------
ISR(ADC_vect) {
    uint16_t value = ADC;

    if (discardFirst) {
        discardFirst = false;
    } else {
        adcSum += value;
        --adcRemaining;
        xSemaphoreGiveFromISR(sampleReady, NULL);
    }

    if (adcRemaining) {
        ADCSRA |= _BV(ADSC);
    }
}

static uint16_t adcAverage() {
    xSemaphoreTake(adcMutex, portMAX_DELAY);
    adcSum = 0;
    adcRemaining = 20;
    discardFirst = true;
    ADCSRA |= _BV(ADSC);

    for (uint8_t i = 0; i < 20; ++i) {
        xSemaphoreTake(sampleReady, portMAX_DELAY);
    }

    uint16_t value = (adcSum + 10) / 20;
    xSemaphoreGive(adcMutex);
    return value;
}

// ---------------------------------------------------------------------------
// Print supplies formatting only; physical UART access uses registers
// ---------------------------------------------------------------------------
class RegisterUart : public Print {
public:
    using Print::write;

    size_t write(uint8_t c) override {
        while (!(UCSR0A & _BV(UDRE0))) {
            taskYIELD();
        }
        UDR0 = c;
        return 1;
    }

    int available() {
        return uxQueueMessagesWaiting(rxQueue);
    }

    int read() {
        char c;
        return xQueueReceive(rxQueue, &c, 0) == pdPASS ? (uint8_t)c : -1;
    }

    long parseInt() {
        long value = 0;
        bool negative = false, started = false;
        uint32_t start = registerMillis();

        while (registerMillis() - start < 100) {
            char c;
            if (xQueuePeek(rxQueue, &c, 0) != pdPASS) {
                vTaskDelay(1);
                continue;
            }

            if (c >= '0' && c <= '9') {
                read();
                started = true;
                if (value > 3276 || (value == 3276 && c > '7')) {
                    while (available()) {
                        read();
                    }
                    return 32767; // Application must reject this sentinel.
                }
                value = value * 10 + c - '0';
            } else if (!started) {
                read();
                if (c == '-') {
                    negative = true;
                    started = true;
                }
            } else {
                break;
            }
        }

        return negative ? -value : value;
    }
};

static RegisterUart RegisterSerial;

// ---------------------------------------------------------------------------
// Fatal stop and initialization
// ---------------------------------------------------------------------------
static void registerFatal() {
    cli();
    PORTB &= ~_BV(PB0);
    PORTD &= ~(_BV(PD5) | _BV(PD6));
    for (;;) {}
}

static void registerHardwareInit() {
    cli();

    PORTB &= ~_BV(PB0);
    DDRB |= _BV(DDB0);
    DDRD |= _BV(DDD5) | _BV(DDD6);
    PORTD &= ~(_BV(PD5) | _BV(PD6));
    DDRC &= ~_BV(DDC0);
    PORTC &= ~_BV(PC0);

    TIMSK0 = 0;
    TCCR0A = 0;
    TCCR0B = 0;

    TCCR1A = 0;
    TCCR1B = _BV(CS11);
    TCNT1 = 0;
    OCR1A = 100;
    OCR1B = 100;
    TIFR1 = _BV(OCF1A) | _BV(OCF1B) | _BV(TOV1);
    TIMSK1 = _BV(OCIE1A) | _BV(OCIE1B) | _BV(TOIE1);

    ADMUX = _BV(REFS0);
    DIDR0 |= _BV(ADC0D);
    ADCSRB = 0;
    ADCSRA = _BV(ADEN) | _BV(ADIE)
           | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);

    UCSR0B = 0;
    UCSR0A = _BV(U2X0);
    UBRR0H = 0;
    UBRR0L = 16; // 117647 baud, standard Uno 115200 setting.
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(RXEN0) | _BV(TXEN0);

    sei();
}

static bool registerRtosInit() {
    rxQueue = xQueueCreate(48, sizeof(char));
    adcMutex = xSemaphoreCreateMutex();
    sampleReady = xSemaphoreCreateCounting(20, 0);

    if (!rxQueue || !adcMutex || !sampleReady) {
        return false;
    }

    UCSR0B |= _BV(RXCIE0);
    return true;
}

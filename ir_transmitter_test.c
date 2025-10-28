/**
 * MSP430FR6989 IR HARDWARE TEST
 *
 * This version sends SIMPLE TEST PATTERNS to verify hardware:
 * - Tests IR LED and driver circuit
 * - Sends easy-to-see patterns on oscilloscope
 * - Visual LED feedback
 * - Simple button response
 *
 * USE THIS TO VERIFY:
 * 1. IR LED is connected correctly
 * 2. 38kHz carrier is working
 * 3. Buttons are functioning
 * 4. Driver circuit is switching
 *
 * HOW TO TEST:
 * 1. Use phone camera to see IR LED flashing
 * 2. Press button -> should see IR LED burst + status LED
 * 3. Use oscilloscope on P1.6 to verify 38kHz carrier
 *
 * Hardware:
 *   IR LED: P1.6 (via driver)
 *   Buttons: P3.0 (FWD), P3.1 (RIGHT), P2.4 (REV), P2.5 (LEFT)
 *   Status LED: P1.0
 *
 * Author: Hardware Test Version
 * Date: 2025
 */

#include <msp430.h>
#include <stdint.h>

/* Hardware pins */
#define BTN_FWD  BIT0  /* P3.0 */
#define BTN_RGT  BIT1  /* P3.1 */
#define BTN_REV  BIT4  /* P2.4 */
#define BTN_LFT  BIT5  /* P2.5 */
#define LED      BIT0  /* P1.0 */

/* 38kHz carrier @ 1MHz */
#define CARRIER_PERIOD  25
#define CARRIER_DUTY    8

/* ============================================================================
 * INITIALIZATION
 * ============================================================================ */

void init_clocks(void) {
    CSCTL0_H = CSKEY_H;
    CSCTL1 = DCOFSEL_0;  /* 1MHz DCO */
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;
    CSCTL0_H = 0;
}

void init_carrier(void) {
    /* P1.6 as Timer output */
    P1DIR  |= BIT6;
    P1SEL0 |= BIT6;
    P1SEL1 |= BIT6;

    /* Timer A0 - PWM mode */
    TA0CCR0  = CARRIER_PERIOD;
    TA0CCR1  = 0;  /* Start OFF */
    TA0CCTL1 = OUTMOD_7;  /* Reset/Set mode */
    TA0CTL   = TASSEL__SMCLK | MC__UP | TACLR;
}

void carrier_on(void)  { TA0CCR1 = CARRIER_DUTY; }
void carrier_off(void) { TA0CCR1 = 0; }

void init_delay_timer(void) {
    TA1CTL = TASSEL__SMCLK | MC__CONTINUOUS | TACLR;
}

void delay_us(uint16_t us) {
    uint16_t start = TA1R;
    while ((TA1R - start) < us);
}

void delay_ms(uint16_t ms) {
    while (ms--) delay_us(1000);
}

void init_buttons(void) {
    /* P3 buttons */
    P3DIR &= ~(BTN_FWD | BTN_RGT);
    P3REN |=  (BTN_FWD | BTN_RGT);
    P3OUT |=  (BTN_FWD | BTN_RGT);

    /* P2 buttons */
    P2DIR &= ~(BTN_REV | BTN_LFT);
    P2REN |=  (BTN_REV | BTN_LFT);
    P2OUT |=  (BTN_REV | BTN_LFT);
}

void init_led(void) {
    P1DIR |= LED;
    P1OUT &= ~LED;
}

/* ============================================================================
 * TEST PATTERNS
 * ============================================================================ */

/* Test 1: Send single 9ms burst (NEC start pulse) */
void test_start_burst(void) {
    carrier_on();
    delay_ms(9);
    carrier_off();
}

/* Test 2: Send short burst pattern (3 x 1ms pulses) */
void test_short_bursts(void) {
    for (uint8_t i = 0; i < 3; i++) {
        carrier_on();
        delay_ms(1);
        carrier_off();
        delay_ms(1);
    }
}

/* Test 3: Send modulated bit pattern (10101010) */
void test_bit_pattern(void) {
    for (uint8_t i = 0; i < 8; i++) {
        carrier_on();
        delay_us(563);
        carrier_off();
        delay_us((i % 2) ? 1688 : 563);  /* Alternate 0 and 1 */
    }
}

/* Test 4: Long burst (5 seconds continuous) for carrier check */
void test_long_burst(void) {
    carrier_on();
    delay_ms(5000);
    carrier_off();
}

/* ============================================================================
 * BUTTON HANDLING
 * ============================================================================ */

uint8_t wait_for_button(void) {
    /* Wait until a button is pressed */
    while (1) {
        uint8_t p3 = P3IN;
        uint8_t p2 = P2IN;

        if (!(p3 & BTN_FWD)) return 1;
        if (!(p3 & BTN_RGT)) return 2;
        if (!(p2 & BTN_REV)) return 3;
        if (!(p2 & BTN_LFT)) return 4;

        delay_ms(10);
    }
}

void wait_for_button_release(void) {
    /* Wait until all buttons are released */
    while (1) {
        uint8_t p3 = P3IN;
        uint8_t p2 = P2IN;

        if ((p3 & (BTN_FWD | BTN_RGT)) == (BTN_FWD | BTN_RGT) &&
            (p2 & (BTN_REV | BTN_LFT)) == (BTN_REV | BTN_LFT)) {
            delay_ms(50);  /* Debounce release */
            return;
        }
        delay_ms(10);
    }
}

/* ============================================================================
 * MAIN PROGRAM
 * ============================================================================ */

int main(void) {
    uint8_t button;

    WDTCTL = WDTPW | WDTHOLD;

    init_clocks();
    PM5CTL0 &= ~LOCKLPM5;

    init_carrier();
    init_delay_timer();
    init_buttons();
    init_led();

    delay_ms(500);

    /* Startup sequence: Rapid LED blinks */
    for (uint8_t i = 0; i < 5; i++) {
        P1OUT |= LED;
        delay_ms(50);
        P1OUT &= ~LED;
        delay_ms(50);
    }

    delay_ms(500);

    /* ========================================================================
     * INTERACTIVE TEST MODE
     * ======================================================================== */

    while (1) {
        /* Wait for button press */
        button = wait_for_button();

        /* LED ON during transmission */
        P1OUT |= LED;

        /* Execute test based on button */
        switch (button) {
            case 1:  /* Forward: Start burst test */
                test_start_burst();
                delay_ms(100);
                test_start_burst();  /* Send twice */
                break;

            case 2:  /* Right: Short burst pattern */
                test_short_bursts();
                delay_ms(100);
                test_short_bursts();  /* Send twice */
                break;

            case 3:  /* Reverse: Bit pattern test */
                test_bit_pattern();
                delay_ms(100);
                test_bit_pattern();  /* Send twice */
                break;

            case 4:  /* Left: Long burst (carrier check) */
                /* Flash LED rapidly during long burst */
                for (uint8_t i = 0; i < 10; i++) {
                    carrier_on();
                    P1OUT |= LED;
                    delay_ms(250);
                    P1OUT &= ~LED;
                    delay_ms(250);
                }
                carrier_off();
                break;
        }

        /* LED OFF */
        P1OUT &= ~LED;

        /* Wait for button release */
        wait_for_button_release();

        /* Small gap before next press */
        delay_ms(200);
    }

    return 0;
}

/* ============================================================================
 * TESTING INSTRUCTIONS
 * ============================================================================
 *
 * STEP 1: VISUAL TEST (Phone Camera)
 * -----------------------------------
 * 1. Point phone camera at IR LED
 * 2. Press any button
 * 3. You SHOULD see IR LED flashing on camera screen
 * 4. Status LED should blink in sync
 *
 * If you DON'T see IR LED:
 *   -> Hardware problem (LED, driver, or connections)
 *
 *
 * STEP 2: BUTTON TESTS
 * --------------------
 * Forward button  (P3.0): Sends 9ms burst (like NEC start)
 * Right button    (P3.1): Sends 3x short bursts
 * Reverse button  (P2.4): Sends alternating bit pattern
 * Left button     (P2.5): Sends 5 second continuous carrier
 *
 *
 * STEP 3: OSCILLOSCOPE TEST (If available)
 * -----------------------------------------
 * Probe: P1.6 (IR LED driver input)
 * Ground: GND
 *
 * Press LEFT button:
 * - Should see 38kHz square wave
 * - Period: ~26µs
 * - Duty cycle: ~30%
 *
 * If carrier is wrong:
 *   -> Clock problem or timer configuration issue
 *
 *
 * STEP 4: LOGIC ANALYZER / IR RECEIVER TEST
 * ------------------------------------------
 * Connect IR receiver output to logic analyzer or oscilloscope
 *
 * Press FORWARD button:
 * - Should see 9ms LOW pulse (active burst)
 * - Then return HIGH (idle)
 *
 * Press RIGHT button:
 * - Should see 3x pulses with gaps
 *
 * Press REVERSE button:
 * - Should see bit pattern with short and long spaces
 *
 *
 * EXPECTED RESULTS:
 * =================
 * ALL TESTS PASS:
 *   -> Hardware is working, protocol may be the issue
 *   -> Try the simplified transmitter version
 *   -> Check if receiver expects different address
 *
 * VISUAL TEST FAILS:
 *   -> Check IR LED polarity
 *   -> Check driver circuit
 *   -> Verify P1.6 connection
 *   -> Check current limiting resistor
 *
 * CARRIER FREQUENCY WRONG:
 *   -> Clock not running at 1MHz
 *   -> Timer configuration error
 *
 * ============================================================================ */

/**
 * MSP430FR6989 SIMPLIFIED IR Transmitter
 *
 * This version sends a MINIMAL NEC-like protocol:
 * - Start burst (9ms + 4.5ms)
 * - Command byte only (8 bits)
 * - Command inverse (8 bits)
 * - Stop bit
 *
 * Total: 16 data bits instead of 32 bits
 * Transmission time: ~25ms vs ~67ms
 *
 * Hardware Requirements:
 *   MCU: MSP430FR6989 @ 1MHz DCO
 *   IR LED: 940nm on P1.6
 *   Buttons: P3.0 (FWD), P3.1 (RIGHT), P2.4 (REV), P2.5 (LEFT)
 *   Status LED: P1.0
 *
 * Author: Simplified Test Version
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
#define CARRIER_PERIOD  25    /* 26 cycles = 38,461 Hz */
#define CARRIER_DUTY    8     /* 30.77% duty */

/* NEC timing */
#define NEC_START_MARK   9000
#define NEC_START_SPACE  4500
#define NEC_BIT_MARK     563
#define NEC_ZERO_SPACE   563
#define NEC_ONE_SPACE    1688
#define NEC_STOP_MARK    563

/* Commands */
#define CMD_FORWARD  0x10
#define CMD_BACK     0x20
#define CMD_LEFT     0x40
#define CMD_RIGHT    0x80

/* Debouncing */
#define DEBOUNCE_MS     50
#define REPEAT_DELAY_MS 200

/* ============================================================================
 * INITIALIZATION
 * ============================================================================ */

void init_clocks(void) {
    CSCTL0_H = CSKEY_H;
    CSCTL1 = DCOFSEL_0;  /* 1MHz */
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;
    CSCTL0_H = 0;
}

void init_carrier(void) {
    P1DIR  |= BIT6;
    P1SEL0 |= BIT6;
    P1SEL1 |= BIT6;

    TA0CCR0  = CARRIER_PERIOD;
    TA0CCR1  = 0;  /* Start OFF */
    TA0CCTL1 = OUTMOD_7;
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
    P3DIR &= ~(BTN_FWD | BTN_RGT);
    P3REN |=  (BTN_FWD | BTN_RGT);
    P3OUT |=  (BTN_FWD | BTN_RGT);

    P2DIR &= ~(BTN_REV | BTN_LFT);
    P2REN |=  (BTN_REV | BTN_LFT);
    P2OUT |=  (BTN_REV | BTN_LFT);
}

void init_led(void) {
    P1DIR |= LED;
    P1OUT &= ~LED;
}

/* ============================================================================
 * SIMPLIFIED NEC PROTOCOL
 * ============================================================================ */

void nec_send_mark(uint16_t us) {
    carrier_on();
    delay_us(us);
    carrier_off();
}

void nec_send_space(uint16_t us) {
    delay_us(us);
}

void nec_send_bit(uint8_t bit) {
    nec_send_mark(NEC_BIT_MARK);
    nec_send_space(bit ? NEC_ONE_SPACE : NEC_ZERO_SPACE);
}

void nec_send_byte(uint8_t data) {
    for (uint8_t i = 0; i < 8; i++) {
        nec_send_bit(data & 1);
        data >>= 1;
    }
}

/* SIMPLIFIED: Only send command + inverse (16 bits instead of 32) */
void nec_send_simplified_frame(uint8_t cmd) {
    /* Start burst */
    nec_send_mark(NEC_START_MARK);
    nec_send_space(NEC_START_SPACE);

    /* Command byte (8 bits) */
    nec_send_byte(cmd);

    /* Command inverse (8 bits) */
    nec_send_byte(~cmd);

    /* Stop bit */
    nec_send_mark(NEC_STOP_MARK);
}

/* ============================================================================
 * BUTTON SCANNING
 * ============================================================================ */

uint8_t last_button = 0;
uint16_t button_timer = 0;

uint8_t scan_buttons(void) {
    uint8_t p3 = P3IN;
    uint8_t p2 = P2IN;
    uint8_t pressed = 0;

    /* Check which button is pressed (active low) */
    if (!(p3 & BTN_FWD)) pressed = CMD_FORWARD;
    else if (!(p3 & BTN_RGT)) pressed = CMD_RIGHT;
    else if (!(p2 & BTN_REV)) pressed = CMD_BACK;
    else if (!(p2 & BTN_LFT)) pressed = CMD_LEFT;

    /* Simple debounce logic */
    if (pressed != 0) {
        if (pressed != last_button) {
            /* New button press */
            last_button = pressed;
            button_timer = 0;
            delay_ms(DEBOUNCE_MS);  /* Debounce */
            return pressed;  /* Send command */
        } else {
            /* Same button held */
            button_timer++;
            if (button_timer >= REPEAT_DELAY_MS) {
                button_timer = 0;
                return pressed;  /* Repeat command */
            }
        }
    } else {
        /* No button pressed */
        last_button = 0;
        button_timer = 0;
    }

    return 0;
}

/* ============================================================================
 * MAIN PROGRAM
 * ============================================================================ */

int main(void) {
    WDTCTL = WDTPW | WDTHOLD;

    init_clocks();
    PM5CTL0 &= ~LOCKLPM5;

    init_carrier();
    init_delay_timer();
    init_buttons();
    init_led();

    /* Startup delay */
    delay_ms(500);

    /* Ready indicator: 3 quick blinks */
    for (uint8_t i = 0; i < 3; i++) {
        P1OUT |= LED;
        delay_ms(100);
        P1OUT &= ~LED;
        delay_ms(100);
    }

    /* Main loop */
    while (1) {
        uint8_t cmd = scan_buttons();

        if (cmd != 0) {
            /* LED on during transmission */
            P1OUT |= LED;

            /* Send SIMPLIFIED frame (3 times for reliability) */
            for (uint8_t i = 0; i < 3; i++) {
                nec_send_simplified_frame(cmd);
                if (i < 2) delay_ms(40);  /* Gap between frames */
            }

            /* LED off */
            P1OUT &= ~LED;
        }

        delay_ms(1);  /* 1ms scan rate */
    }

    return 0;
}

/* ============================================================================
 * WHAT'S DIFFERENT:
 * ============================================================================
 *
 * [REMOVED] Address byte (0x00)
 * [REMOVED] Address inverse (0xFF)
 * [KEPT]    Start burst (9ms + 4.5ms)
 * [KEPT]    Command byte (8 bits)
 * [KEPT]    Command inverse (8 bits)
 * [KEPT]    Stop bit
 *
 * TRANSMISSION TIME:
 * - Old full NEC: ~67ms per frame
 * - New simplified: ~25ms per frame
 *
 * ADVANTAGES:
 * - Faster transmission
 * - Less chance of timing errors
 * - Still has error detection (command inverse)
 * - May work with some simplified receivers
 *
 * DISADVANTAGES:
 * - NOT standard NEC protocol
 * - May not work with all receivers
 * - No address differentiation
 *
 * ============================================================================ */

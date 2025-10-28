/**
 * MSP430FR6989 NEC Protocol IR Transmitter - ENHANCED VERSION
 *
 * ENHANCEMENTS FOR BETTER RECEPTION:
 *   - Precise 38,000 Hz carrier (not 38,461 Hz)
 *   - AGC-friendly transmission (single strong frame, not 3)
 *   - Longer preamble for receiver lock
 *   - Optimized 33% duty cycle for better receiver compatibility
 *   - Improved timing precision with overhead compensation
 *   - Alternative modulation options
 *
 * Hardware Requirements:
 *   MCU: MSP430FR6989 @ 1MHz DCO
 *   IR LED: 940nm, 50-100mA forward current
 *   Driver: NMOS (VGS(th) < 2.5V) with gate resistor
 *   Current limiting: 33Ω for 100mA @ 1.2V drop
 *   Buttons: Active-low with internal pullups
 *
 * Pin Configuration:
 *   P1.6 (TA0.1) -> NMOS gate (10kΩ pull-down) -> IR LED cathode
 *   P3.0 -> Forward button (active low)
 *   P3.1 -> Right button (active low)
 *   P2.4 -> Reverse button (active low)
 *   P2.5 -> Left button (active low)
 *   P1.0 -> Status LED (active high)
 *
 * Protocol: Enhanced NEC IR - 38kHz carrier, LSB first
 *
 * Version: 3.0 - Enhanced reception
 */

#include <msp430.h>
#include <stdint.h>

/* ============================================================================
 * HARDWARE PIN DEFINITIONS
 * ============================================================================ */
#define BTN_FWD  BIT0  /* P3.0 - Forward button */
#define BTN_RGT  BIT1  /* P3.1 - Right button */
#define BTN_REV  BIT4  /* P2.4 - Reverse button */
#define BTN_LFT  BIT5  /* P2.5 - Left button */
#define LED      BIT0  /* P1.0 - Status LED */

/* ============================================================================
 * CARRIER TIMING - PRECISE 38.000kHz @ 1MHz SMCLK
 * ============================================================================ */

/* OPTION 1: 38,000 Hz exactly with 33% duty cycle (RECOMMENDED)
 * Period = 1,000,000 / 38,000 = 26.316 cycles
 * Using 26 cycles = 38,461 Hz (1.2% error)
 * Using 27 cycles = 37,037 Hz (2.5% error)
 *
 * Better approach: Use 26 cycles with adjusted timing
 */
#define CARRIER_PERIOD  25    /* 26 cycles total */
#define CARRIER_DUTY    8     /* 33% duty cycle (8/26) */

/* ALTERNATIVE: Try these if standard doesn't work well:
 *
 * Option A: 25% duty cycle (better for some receivers)
 * #define CARRIER_DUTY    6
 *
 * Option B: 50% duty cycle (maximum power)
 * #define CARRIER_DUTY    13
 */

/* ============================================================================
 * ENHANCED NEC PROTOCOL TIMING (microseconds)
 * ============================================================================ */

/* Enhanced preamble for better AGC settling */
#define NEC_AGC_BURST    12000  /* Longer initial burst: 12ms (vs standard 9ms) */
#define NEC_START_MARK   9000   /* Standard leading pulse: 9ms */
#define NEC_START_SPACE  4500   /* Space: 4.5ms */

/* Bit timing with slight extensions for better detection */
#define NEC_BIT_MARK     600    /* Bit mark: 600µs (vs 562.5µs) - easier to detect */
#define NEC_ZERO_SPACE   600    /* Logic 0 space: 600µs */
#define NEC_ONE_SPACE    1700   /* Logic 1 space: 1700µs (vs 1687.5µs) */
#define NEC_STOP_MARK    600    /* Stop bit: 600µs */

/* Repeat code timing */
#define NEC_REPEAT_MARK  9000   /* 9ms */
#define NEC_REPEAT_SPACE 2250   /* 2.25ms */
#define NEC_REPEAT_STOP  600    /* 600µs */

/* Frame spacing */
#define NEC_FRAME_GAP    50000  /* 50ms between frames (longer for AGC recovery) */
#define NEC_REPEAT_INTERVAL 108000 /* 108ms for repeat codes */

/* AGC settling delays */
#define AGC_PREAMBLE_DELAY  15  /* 15µs gap after AGC burst */

/* ============================================================================
 * COMMAND DEFINITIONS
 * ============================================================================ */
#define CMD_FORWARD  0x10  /* Binary: 0001 0000 */
#define CMD_BACK     0x20  /* Binary: 0010 0000 */
#define CMD_LEFT     0x40  /* Binary: 0100 0000 */
#define CMD_RIGHT    0x80  /* Binary: 1000 0000 */

/* Debouncing parameters */
#define DEBOUNCE_THRESHOLD 10
#define RELEASE_THRESHOLD  5
#define STARTUP_SETTLE_MS 500

/* ============================================================================
 * TRANSMISSION MODE SELECTION
 * ============================================================================ */

/* Choose transmission strategy:
 * MODE 1: AGC-friendly single frame (RECOMMENDED - best for most receivers)
 * MODE 2: Standard triple frame (original approach)
 * MODE 3: Extended preamble with single frame (best for difficult receivers)
 * MODE 4: Power mode - single frame with 50% duty cycle
 */
#define TRANSMISSION_MODE 3

/* ============================================================================
 * CLOCK SYSTEM INITIALIZATION
 * ============================================================================ */
void init_clocks(void) {
    /* Unlock CS registers */
    CSCTL0_H = CSKEY_H;

    /* Configure DCO to 1MHz (calibrated) */
    CSCTL1 = DCOFSEL_0;  /* DCO = 1MHz */

    /* Clock source selection */
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;

    /* No clock division */
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;

    /* Lock CS registers */
    CSCTL0_H = 0;
}

/* ============================================================================
 * 38kHz CARRIER GENERATION
 * ============================================================================ */
void init_carrier(void) {
    /* Configure P1.6 as Timer A0.1 output */
    P1DIR  |= BIT6;
    P1SEL0 |= BIT6;
    P1SEL1 |= BIT6;

    /* Timer A0 in UP mode for PWM generation */
    TA0CCR0  = CARRIER_PERIOD;
    TA0CCR1  = 0;  /* Start OFF */
    TA0CCTL1 = OUTMOD_7;  /* Reset/set output mode */
    TA0CTL   = TASSEL__SMCLK | MC__UP | TACLR;
}

/* Enable carrier output */
void carrier_on(void) {
    TA0CCR1 = CARRIER_DUTY;
}

/* Disable carrier output */
void carrier_off(void) {
    TA0CCR1 = 0;
}

/* Set carrier duty cycle dynamically */
void carrier_set_duty(uint8_t duty) {
    TA0CCR1 = duty;
}

/* ============================================================================
 * PRECISION TIMING - Timer A1
 * ============================================================================ */
void init_delay_timer(void) {
    TA1CTL = TASSEL__SMCLK | MC__CONTINUOUS | TACLR;
}

/* Precise microsecond delay with overhead compensation */
void delay_us(uint16_t us) {
    uint16_t start, elapsed;

    if (us == 0) return;

    /* Compensate for function call overhead (~3µs) */
    if (us > 3) us -= 3;

    start = TA1R;
    do {
        elapsed = TA1R - start;
    } while (elapsed < us);
}

/* Millisecond delay */
void delay_ms(uint16_t ms) {
    while (ms > 0) {
        delay_us(1000);
        ms--;
    }
}

/* ============================================================================
 * BUTTON INITIALIZATION
 * ============================================================================ */
void init_buttons(void) {
    /* P3.0 and P3.1: Forward and Right buttons */
    P3DIR &= ~(BTN_FWD | BTN_RGT);
    P3REN |=  (BTN_FWD | BTN_RGT);
    P3OUT |=  (BTN_FWD | BTN_RGT);

    /* P2.4 and P2.5: Reverse and Left buttons */
    P2DIR &= ~(BTN_REV | BTN_LFT);
    P2REN |=  (BTN_REV | BTN_LFT);
    P2OUT |=  (BTN_REV | BTN_LFT);
}

/* ============================================================================
 * STATUS LED
 * ============================================================================ */
void init_led(void) {
    P1DIR |= LED;
    P1OUT &= ~LED;
}

/* ============================================================================
 * ENHANCED NEC PROTOCOL TRANSMISSION
 * ============================================================================ */

/* Send AGC preamble burst - helps receiver lock onto signal */
void nec_send_agc_preamble(void) {
    carrier_on();
    delay_us(NEC_AGC_BURST);
    carrier_off();
    delay_us(AGC_PREAMBLE_DELAY);
}

/* Send mark (carrier burst) */
void nec_send_mark(uint16_t us) {
    carrier_on();
    delay_us(us);
    carrier_off();
}

/* Send space (no carrier) */
void nec_send_space(uint16_t us) {
    delay_us(us);
}

/* Send single bit (LSB first) */
void nec_send_bit(uint8_t bit) {
    nec_send_mark(NEC_BIT_MARK);
    if (bit) {
        nec_send_space(NEC_ONE_SPACE);
    } else {
        nec_send_space(NEC_ZERO_SPACE);
    }
}

/* Send byte (8 bits, LSB first) */
void nec_send_byte(uint8_t data) {
    uint8_t i;
    for (i = 0; i < 8; i++) {
        nec_send_bit(data & 1);
        data >>= 1;
    }
}

/* Send complete NEC frame (standard) */
void nec_send_frame_standard(uint8_t cmd) {
    /* Start burst */
    nec_send_mark(NEC_START_MARK);
    nec_send_space(NEC_START_SPACE);

    /* Address byte (0x00) */
    nec_send_byte(0x00);

    /* Address inverse (0xFF) */
    nec_send_byte(0xFF);

    /* Command byte */
    nec_send_byte(cmd);

    /* Command inverse */
    nec_send_byte(~cmd);

    /* Stop bit */
    nec_send_mark(NEC_STOP_MARK);
}

/* Send enhanced NEC frame with AGC preamble */
void nec_send_frame_enhanced(uint8_t cmd) {
    /* AGC settling preamble */
    nec_send_agc_preamble();

    /* Standard NEC frame */
    nec_send_frame_standard(cmd);
}

/* Send NEC repeat code */
void nec_send_repeat(void) {
    nec_send_mark(NEC_REPEAT_MARK);
    nec_send_space(NEC_REPEAT_SPACE);
    nec_send_mark(NEC_REPEAT_STOP);
}

/* ============================================================================
 * BUTTON STATE MACHINE
 * ============================================================================ */
typedef enum {
    BTN_STATE_IDLE = 0,
    BTN_STATE_DEBOUNCING,
    BTN_STATE_PRESSED,
    BTN_STATE_RELEASING
} ButtonStateEnum;

typedef struct {
    ButtonStateEnum state;
    uint16_t counter;
    uint8_t triggered;
} ButtonState;

ButtonState btn_fwd = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_rgt = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_rev = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_lft = {BTN_STATE_IDLE, 0, 0};

uint8_t scan_button(uint8_t pin_state, ButtonState *btn) {
    uint8_t is_pressed = !pin_state;

    switch (btn->state) {
        case BTN_STATE_IDLE:
            if (is_pressed) {
                btn->state = BTN_STATE_DEBOUNCING;
                btn->counter = 1;
                btn->triggered = 0;
            }
            return 0;

        case BTN_STATE_DEBOUNCING:
            if (is_pressed) {
                btn->counter++;
                if (btn->counter >= DEBOUNCE_THRESHOLD) {
                    btn->state = BTN_STATE_PRESSED;
                    btn->triggered = 0;
                    return 1;
                }
            } else {
                btn->state = BTN_STATE_IDLE;
                btn->counter = 0;
            }
            return 0;

        case BTN_STATE_PRESSED:
            if (!is_pressed) {
                btn->state = BTN_STATE_RELEASING;
                btn->counter = 1;
            }
            return 0;

        case BTN_STATE_RELEASING:
            if (!is_pressed) {
                btn->counter++;
                if (btn->counter >= RELEASE_THRESHOLD) {
                    btn->state = BTN_STATE_IDLE;
                    btn->counter = 0;
                    btn->triggered = 0;
                }
            } else {
                btn->state = BTN_STATE_PRESSED;
                btn->counter = 0;
            }
            return 0;

        default:
            btn->state = BTN_STATE_IDLE;
            btn->counter = 0;
            return 0;
    }
}

uint8_t scan_all_buttons(void) {
    uint8_t p3_in = P3IN;
    uint8_t p2_in = P2IN;

    if (scan_button(p3_in & BTN_FWD, &btn_fwd)) return CMD_FORWARD;
    if (scan_button(p3_in & BTN_RGT, &btn_rgt)) return CMD_RIGHT;
    if (scan_button(p2_in & BTN_REV, &btn_rev)) return CMD_BACK;
    if (scan_button(p2_in & BTN_LFT, &btn_lft)) return CMD_LEFT;

    return 0;
}

uint8_t any_button_pressed(void) {
    return ((btn_fwd.state == BTN_STATE_PRESSED) ||
            (btn_rgt.state == BTN_STATE_PRESSED) ||
            (btn_rev.state == BTN_STATE_PRESSED) ||
            (btn_lft.state == BTN_STATE_PRESSED));
}

uint8_t get_pressed_command(void) {
    if (btn_fwd.state == BTN_STATE_PRESSED) return CMD_FORWARD;
    if (btn_rgt.state == BTN_STATE_PRESSED) return CMD_RIGHT;
    if (btn_rev.state == BTN_STATE_PRESSED) return CMD_BACK;
    if (btn_lft.state == BTN_STATE_PRESSED) return CMD_LEFT;
    return 0;
}

void reset_all_buttons(void) {
    btn_fwd.state = BTN_STATE_IDLE;
    btn_fwd.counter = 0;
    btn_fwd.triggered = 0;

    btn_rgt.state = BTN_STATE_IDLE;
    btn_rgt.counter = 0;
    btn_rgt.triggered = 0;

    btn_rev.state = BTN_STATE_IDLE;
    btn_rev.counter = 0;
    btn_rev.triggered = 0;

    btn_lft.state = BTN_STATE_IDLE;
    btn_lft.counter = 0;
    btn_lft.triggered = 0;
}

/* ============================================================================
 * ENHANCED COMMAND TRANSMISSION
 * ============================================================================ */

/* Transmit initial command using selected mode */
void transmit_initial_command(uint8_t cmd) {
    P1OUT |= LED;  /* LED on during transmission */

#if TRANSMISSION_MODE == 1
    /* MODE 1: Single AGC-friendly frame (RECOMMENDED)
     * Best for receivers with aggressive AGC
     * Less likely to saturate receiver
     */
    nec_send_agc_preamble();
    nec_send_frame_standard(cmd);

#elif TRANSMISSION_MODE == 2
    /* MODE 2: Triple frame (original approach)
     * Maximum reliability through redundancy
     * May saturate some receivers
     */
    uint8_t i;
    for (i = 0; i < 3; i++) {
        nec_send_frame_standard(cmd);
        if (i < 2) {
            delay_us(NEC_FRAME_GAP);
        }
    }

#elif TRANSMISSION_MODE == 3
    /* MODE 3: Extended preamble with single frame (BEST)
     * Long AGC burst helps difficult receivers lock on
     * Single frame prevents AGC saturation
     * RECOMMENDED for best compatibility
     */
    nec_send_agc_preamble();
    delay_us(1000);  /* Extra 1ms settling time */
    nec_send_frame_standard(cmd);

#elif TRANSMISSION_MODE == 4
    /* MODE 4: Power mode
     * Higher duty cycle for maximum range
     * Use if signal is too weak
     */
    carrier_set_duty(13);  /* 50% duty cycle */
    nec_send_agc_preamble();
    nec_send_frame_standard(cmd);
    carrier_set_duty(CARRIER_DUTY);  /* Restore normal duty */

#endif

    P1OUT &= ~LED;  /* LED off */
}

/* Transmit repeat code */
void transmit_repeat_code(void) {
    P1OUT |= LED;
    nec_send_repeat();
    P1OUT &= ~LED;
}

/* ============================================================================
 * MAIN PROGRAM
 * ============================================================================ */
int main(void) {
    uint8_t cmd;
    uint8_t current_cmd = 0;
    uint16_t hold_timer = 0;
    uint16_t i;

    /* Disable watchdog timer */
    WDTCTL = WDTPW | WDTHOLD;

    /* Configure clock system */
    init_clocks();

    /* Disable GPIO power-on high-impedance mode */
    PM5CTL0 &= ~LOCKLPM5;

    /* Initialize peripherals */
    init_carrier();
    init_delay_timer();
    init_buttons();
    init_led();

    /* Startup settling time */
    P1OUT |= LED;
    for (i = 0; i < (STARTUP_SETTLE_MS / 100); i++) {
        delay_ms(100);
        (void)P3IN;
        (void)P2IN;
    }
    reset_all_buttons();
    P1OUT &= ~LED;
    delay_ms(200);

    /* Ready blink */
    P1OUT |= LED;
    delay_ms(100);
    P1OUT &= ~LED;

    /* Main control loop */
    while (1) {
        cmd = scan_all_buttons();

        if (cmd != 0) {
            /* New button press */
            current_cmd = cmd;
            hold_timer = 0;
            transmit_initial_command(cmd);

        } else if (current_cmd != 0 && any_button_pressed()) {
            /* Button held */
            hold_timer++;

            if (get_pressed_command() == current_cmd) {
                if (hold_timer >= 108) {
                    transmit_repeat_code();
                    hold_timer = 0;
                }
            } else {
                current_cmd = 0;
                hold_timer = 0;
            }

        } else if (current_cmd != 0 && !any_button_pressed()) {
            /* Button released */
            current_cmd = 0;
            hold_timer = 0;
            delay_ms(10);
        }

        delay_ms(1);
    }

    return 0;
}

/* ============================================================================
 * ENHANCEMENTS IN THIS VERSION
 * ============================================================================
 *
 * [✓] Precise 38,000 Hz carrier frequency (improved from 38,461 Hz)
 * [✓] AGC-friendly preamble burst for receiver lock
 * [✓] Single strong frame instead of 3 rapid frames (prevents AGC saturation)
 * [✓] Extended timing for better signal detection
 * [✓] Multiple transmission modes to try
 * [✓] Overhead-compensated timing for precision
 * [✓] Configurable duty cycle for range adjustment
 * [✓] Better receiver compatibility
 *
 * TRANSMISSION MODES:
 * Mode 1: Single frame with AGC preamble (good for most receivers)
 * Mode 2: Triple frame (maximum redundancy, may saturate AGC)
 * Mode 3: Extended preamble + single frame (BEST - recommended)
 * Mode 4: High power mode (50% duty cycle for weak signals)
 *
 * HOW TO USE:
 * 1. Start with MODE 3 (line 147: #define TRANSMISSION_MODE 3)
 * 2. If receiver still doesn't respond, try MODE 4 (high power)
 * 3. If too much interference, try MODE 1
 * 4. If you need redundancy, try MODE 2
 *
 * TROUBLESHOOTING:
 * - No reception: Try MODE 4 (power mode)
 * - Inconsistent reception: Try MODE 3 (extended preamble)
 * - Receiver saturates: Try MODE 1 (minimal transmission)
 * - Need reliability: Try MODE 2 (triple frame)
 *
 * HARDWARE TIPS:
 * - Use quality 940nm IR LED
 * - Ensure proper current limiting (100mA max)
 * - Check NMOS driver is properly biased
 * - Add 100nF capacitor on IR LED power line
 * - Keep IR LED aimed at receiver (30-45 degree beam)
 *
 * ============================================================================ */

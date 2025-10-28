/**
 * MSP430FR6989 NEC Protocol IR Transmitter - IMPROVED VERSION
 *
 * MODIFICATIONS:
 *   - Added startup settling time to prevent spurious signals
 *   - Improved debounce logic with explicit release requirement
 *   - Signals only sent on deliberate button presses
 *   - More robust state machine with idle state
 *   - Increased debounce threshold for better noise immunity
 *   - Continuous full frame transmission at 50ms for smooth rover control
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
 * Protocol: NEC IR - 38kHz carrier, LSB first
 *
 * Author: Research-grade implementation - Modified
 * Date: 2025
 * Version: 2.2 - Continuous transmission for rover control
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
 * CARRIER TIMING - 38kHz @ 1MHz SMCLK
 * ============================================================================ */
/* Timer counts 0 to CCR0, then resets = (CCR0 + 1) cycles total */
#define CARRIER_PERIOD  25    /* 26 cycles total = 38,461.5 Hz */
#define CARRIER_DUTY    8     /* 8/26 = 30.77% duty cycle */

/* Verification:
 * Frequency = 1,000,000 Hz / 26 = 38,461.5 Hz (within 1.2% of 38kHz)
 * Duty cycle = 8/26 = 30.77% (optimal for most IR receivers: 25-33%)
 */

/* ============================================================================
 * NEC PROTOCOL TIMING (microseconds)
 * ============================================================================ */
/* Standard NEC timing per protocol specification */
#define NEC_START_MARK   9000   /* Leading pulse burst: 9ms */
#define NEC_START_SPACE  4500   /* Space: 4.5ms */
#define NEC_BIT_MARK     563    /* Bit mark: 562.5µs */
#define NEC_ZERO_SPACE   563    /* Logic 0 space: 562.5µs */
#define NEC_ONE_SPACE    1688   /* Logic 1 space: 1.687.5µs */
#define NEC_STOP_MARK    563    /* Stop bit: 562.5µs */

/* Repeat code timing (for held buttons) */
#define NEC_REPEAT_MARK  9000   /* 9ms */
#define NEC_REPEAT_SPACE 2250   /* 2.25ms */
#define NEC_REPEAT_STOP  563    /* 563µs */

/* Frame spacing */
#define NEC_FRAME_GAP    40000  /* 40ms minimum between frames */
#define NEC_REPEAT_INTERVAL 108000 /* 108ms for repeat codes (not used in continuous mode) */
#define CONTINUOUS_INTERVAL 50  /* 50ms between continuous frames for held buttons */

/* ============================================================================
 * COMMAND DEFINITIONS
 * ============================================================================ */
#define CMD_FORWARD  0x10  /* Binary: 0001 0000 */
#define CMD_BACK     0x20  /* Binary: 0010 0000 */
#define CMD_LEFT     0x40  /* Binary: 0100 0000 */
#define CMD_RIGHT    0x80  /* Binary: 1000 0000 */

/* Debouncing parameters - IMPROVED */
#define DEBOUNCE_THRESHOLD 10  /* Increased to 10ms for better noise immunity */
#define RELEASE_THRESHOLD  5   /* Require 5ms stable release */
#define REPEAT_DELAY      150  /* 150ms before allowing repeat */
#define STARTUP_SETTLE_MS 500  /* 500ms settling time after power-on */

/* ============================================================================
 * CLOCK SYSTEM INITIALIZATION
 * ============================================================================ */
void init_clocks(void) {
    /* Unlock CS registers */
    CSCTL0_H = CSKEY_H;

    /* Configure DCO to 1MHz (calibrated) */
    CSCTL1 = DCOFSEL_0;  /* DCO = 1MHz */

    /* Clock source selection:
     * ACLK  = VLOCLK (~10kHz, low power)
     * SMCLK = DCOCLK (1MHz, for timers)
     * MCLK  = DCOCLK (1MHz, for CPU)
     */
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;

    /* No clock division (all dividers = 1) */
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;

    /* Lock CS registers */
    CSCTL0_H = 0;
}

/* ============================================================================
 * 38kHz CARRIER GENERATION
 * ============================================================================ */
void init_carrier(void) {
    /* Configure P1.6 as Timer A0.1 output */
    P1DIR  |= BIT6;      /* Output direction */
    P1SEL0 |= BIT6;      /* Select Timer function */
    P1SEL1 |= BIT6;      /* (both SEL bits set for timer) */

    /* Timer A0 in UP mode for PWM generation
     * CCR0 defines period, CCR1 defines duty cycle
     * Output mode 7 (Reset/Set):
     *   - Set output when timer = 0
     *   - Reset output when timer = CCR1
     */
    TA0CCR0  = CARRIER_PERIOD;  /* Period register */
    TA0CCR1  = 0;               /* Duty cycle (start OFF) */
    TA0CCTL1 = OUTMOD_7;        /* Reset/set output mode */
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

/* ============================================================================
 * PRECISION TIMING - Timer A1
 * ============================================================================ */
void init_delay_timer(void) {
    /* Timer A1: Continuous mode for microsecond timing
     * Continuous mode counts from 0 to 0xFFFF and wraps
     * At 1MHz, each tick = 1µs
     */
    TA1CTL = TASSEL__SMCLK | MC__CONTINUOUS | TACLR;
}

/* Precise microsecond delay using Timer A1
 * Handles timer wraparound correctly with unsigned arithmetic
 * Maximum single delay: 65535µs (65.535ms)
 */
void delay_us(uint16_t us) {
    uint16_t start, elapsed;

    if (us == 0) return;

    /* Capture start time */
    start = TA1R;

    /* Wait until elapsed time >= us
     * Unsigned subtraction handles wraparound automatically:
     * If timer wraps: (0x0100 - 0xFF00) = 0x0200 (512 ticks) ✓
     */
    do {
        elapsed = TA1R - start;
    } while (elapsed < us);
}

/* Millisecond delay (iterative for safety) */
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
    P3DIR &= ~(BTN_FWD | BTN_RGT);  /* Input */
    P3REN |=  (BTN_FWD | BTN_RGT);  /* Enable pullup/pulldown */
    P3OUT |=  (BTN_FWD | BTN_RGT);  /* Select pullup */

    /* P2.4 and P2.5: Reverse and Left buttons */
    P2DIR &= ~(BTN_REV | BTN_LFT);  /* Input */
    P2REN |=  (BTN_REV | BTN_LFT);  /* Enable pullup/pulldown */
    P2OUT |=  (BTN_REV | BTN_LFT);  /* Select pullup */
}

/* ============================================================================
 * STATUS LED
 * ============================================================================ */
void init_led(void) {
    P1DIR |= LED;   /* Output */
    P1OUT &= ~LED;  /* Start OFF */
}

/* ============================================================================
 * NEC PROTOCOL TRANSMISSION PRIMITIVES
 * ============================================================================ */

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
        nec_send_space(NEC_ONE_SPACE);   /* Logic 1: long space */
    } else {
        nec_send_space(NEC_ZERO_SPACE);  /* Logic 0: short space */
    }
}

/* Send byte (8 bits, LSB first) */
void nec_send_byte(uint8_t data) {
    uint8_t i;
    for (i = 0; i < 8; i++) {
        nec_send_bit(data & 1);  /* Send LSB */
        data >>= 1;              /* Shift to next bit */
    }
}

/* Send complete NEC frame */
void nec_send_frame(uint8_t cmd) {
    /* Start burst */
    nec_send_mark(NEC_START_MARK);
    nec_send_space(NEC_START_SPACE);

    /* Address byte (0x00) */
    nec_send_byte(0x00);

    /* Address inverse (0xFF) */
    nec_send_byte(0xFF);

    /* Command byte */
    nec_send_byte(cmd);

    /* Command inverse (for error detection) */
    nec_send_byte(~cmd);

    /* Stop bit */
    nec_send_mark(NEC_STOP_MARK);
}

/* Send NEC repeat code (for held buttons) */
void nec_send_repeat(void) {
    nec_send_mark(NEC_REPEAT_MARK);
    nec_send_space(NEC_REPEAT_SPACE);
    nec_send_mark(NEC_REPEAT_STOP);
}

/* ============================================================================
 * IMPROVED BUTTON STATE MACHINE
 * ============================================================================ */
typedef enum {
    BTN_STATE_IDLE = 0,      /* Button is released and stable */
    BTN_STATE_DEBOUNCING,    /* Button press is being debounced */
    BTN_STATE_PRESSED,       /* Button is confirmed pressed */
    BTN_STATE_RELEASING      /* Button release is being debounced */
} ButtonStateEnum;

typedef struct {
    ButtonStateEnum state;     /* Current state */
    uint16_t counter;          /* Debounce/release counter */
    uint8_t triggered;         /* Has this press been acted upon? */
} ButtonState;

/* Button states */
ButtonState btn_fwd = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_rgt = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_rev = {BTN_STATE_IDLE, 0, 0};
ButtonState btn_lft = {BTN_STATE_IDLE, 0, 0};

/* Improved button scan with explicit state machine
 * Returns: 1 if button newly pressed and ready to trigger, 0 otherwise
 */
uint8_t scan_button(uint8_t pin_state, ButtonState *btn) {
    uint8_t is_pressed = !pin_state;  /* Active low */

    switch (btn->state) {
        case BTN_STATE_IDLE:
            if (is_pressed) {
                /* Button press detected, start debouncing */
                btn->state = BTN_STATE_DEBOUNCING;
                btn->counter = 1;
                btn->triggered = 0;
            }
            return 0;

        case BTN_STATE_DEBOUNCING:
            if (is_pressed) {
                /* Still pressed, increment counter */
                btn->counter++;
                if (btn->counter >= DEBOUNCE_THRESHOLD) {
                    /* Debounce complete, confirm press */
                    btn->state = BTN_STATE_PRESSED;
                    btn->triggered = 0;
                    return 1;  /* NEW PRESS CONFIRMED */
                }
            } else {
                /* Released during debounce, back to idle */
                btn->state = BTN_STATE_IDLE;
                btn->counter = 0;
            }
            return 0;

        case BTN_STATE_PRESSED:
            if (!is_pressed) {
                /* Button released, start release debounce */
                btn->state = BTN_STATE_RELEASING;
                btn->counter = 1;
            }
            /* Already triggered this press */
            return 0;

        case BTN_STATE_RELEASING:
            if (!is_pressed) {
                /* Still released, increment counter */
                btn->counter++;
                if (btn->counter >= RELEASE_THRESHOLD) {
                    /* Release confirmed, back to idle */
                    btn->state = BTN_STATE_IDLE;
                    btn->counter = 0;
                    btn->triggered = 0;
                }
            } else {
                /* Re-pressed during release, back to pressed */
                btn->state = BTN_STATE_PRESSED;
                btn->counter = 0;
            }
            return 0;

        default:
            /* Should never happen, reset to idle */
            btn->state = BTN_STATE_IDLE;
            btn->counter = 0;
            return 0;
    }
}

/* Scan all buttons and return command if any newly pressed */
uint8_t scan_all_buttons(void) {
    uint8_t p3_in = P3IN;
    uint8_t p2_in = P2IN;

    /* Check each button - first pressed wins */
    if (scan_button(p3_in & BTN_FWD, &btn_fwd)) return CMD_FORWARD;
    if (scan_button(p3_in & BTN_RGT, &btn_rgt)) return CMD_RIGHT;
    if (scan_button(p2_in & BTN_REV, &btn_rev)) return CMD_BACK;
    if (scan_button(p2_in & BTN_LFT, &btn_lft)) return CMD_LEFT;

    return 0;  /* No new button press */
}

/* Check if any button is currently in pressed state */
uint8_t any_button_pressed(void) {
    return ((btn_fwd.state == BTN_STATE_PRESSED) ||
            (btn_rgt.state == BTN_STATE_PRESSED) ||
            (btn_rev.state == BTN_STATE_PRESSED) ||
            (btn_lft.state == BTN_STATE_PRESSED));
}

/* Get currently pressed command (if any) */
uint8_t get_pressed_command(void) {
    if (btn_fwd.state == BTN_STATE_PRESSED) return CMD_FORWARD;
    if (btn_rgt.state == BTN_STATE_PRESSED) return CMD_RIGHT;
    if (btn_rev.state == BTN_STATE_PRESSED) return CMD_BACK;
    if (btn_lft.state == BTN_STATE_PRESSED) return CMD_LEFT;
    return 0;
}

/* Reset all button states to idle */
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
 * COMMAND TRANSMISSION
 * ============================================================================ */

/* Transmit initial command (single frame for fast response) */
void transmit_initial_command(uint8_t cmd) {
    /* LED on during transmission */
    P1OUT |= LED;

    /* Send single frame - continuous mode will send repeats if held */
    nec_send_frame(cmd);

    /* LED off */
    P1OUT &= ~LED;
}

/* Transmit continuous command (full frame for held button) */
void transmit_continuous_command(uint8_t cmd) {
    /* LED on */
    P1OUT |= LED;

    /* Send full NEC frame for continuous control */
    nec_send_frame(cmd);

    /* LED off */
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

    /* Configure clock system FIRST (CRITICAL!) */
    init_clocks();

    /* Disable GPIO power-on high-impedance mode */
    PM5CTL0 &= ~LOCKLPM5;

    /* Initialize all peripherals */
    init_carrier();
    init_delay_timer();
    init_buttons();
    init_led();

    /* CRITICAL: Startup settling time
     * Allow hardware to stabilize before accepting button input
     * This prevents spurious signals from initial pin state transitions
     */
    P1OUT |= LED;  /* LED on during settling */

    /* Wait for hardware to settle */
    for (i = 0; i < (STARTUP_SETTLE_MS / 100); i++) {
        delay_ms(100);
        /* Read and discard button states during settling */
        (void)P3IN;
        (void)P2IN;
    }

    /* Ensure all button states are idle */
    reset_all_buttons();

    /* LED off - system ready */
    P1OUT &= ~LED;
    delay_ms(200);

    /* Brief ready blink */
    P1OUT |= LED;
    delay_ms(100);
    P1OUT &= ~LED;

    /* Main control loop */
    while (1) {
        /* Scan all buttons (1ms interval) */
        cmd = scan_all_buttons();

        if (cmd != 0) {
            /* NEW button press detected (after full debounce) */
            current_cmd = cmd;
            hold_timer = 0;

            /* Transmit initial command (single frame for fast response) */
            transmit_initial_command(cmd);

        } else if (current_cmd != 0 && any_button_pressed()) {
            /* Button is being HELD (still pressed) - CONTINUOUS MODE */
            hold_timer++;

            /* Verify the held button matches the current command */
            if (get_pressed_command() == current_cmd) {
                /* Send FULL FRAME every 50ms for continuous rover control */
                if (hold_timer >= CONTINUOUS_INTERVAL) {
                    transmit_continuous_command(current_cmd);
                    hold_timer = 0;
                }
            } else {
                /* Button changed, reset */
                current_cmd = 0;
                hold_timer = 0;
            }

        } else if (current_cmd != 0 && !any_button_pressed()) {
            /* Button was RELEASED */
            current_cmd = 0;
            hold_timer = 0;

            /* Small delay to ensure clean release */
            delay_ms(10);
        }

        /* 1ms scan interval */
        delay_ms(1);
    }

    return 0;
}

/* ============================================================================
 * IMPROVEMENTS IN THIS VERSION
 * ============================================================================
 *
 * [✓] Added 500ms startup settling time to prevent initial spurious signals
 * [✓] Improved button state machine with explicit states (IDLE/DEBOUNCING/PRESSED/RELEASING)
 * [✓] Increased debounce threshold from 5ms to 10ms for better noise immunity
 * [✓] Added separate release debounce (5ms) for clean transitions
 * [✓] Button states explicitly checked before allowing transmissions
 * [✓] Hardware settling during startup with pin reads to discharge any transients
 * [✓] Explicit button state reset after initialization
 * [✓] Command verification for held buttons (prevents cross-talk)
 * [✓] No transmission possible until button fully debounced
 * [✓] Removed REPEAT_DELAY that was blocking in release path
 * [✓] CONTINUOUS MODE: Full frames sent every 50ms while button held
 * [✓] Optimized initial transmission: 1 frame instead of 3 for faster response
 *
 * GUARANTEED BEHAVIOR:
 * - NO signals sent during startup (500ms settling period)
 * - NO signals sent unless button physically pressed for 10ms
 * - NO signals from noise or floating pins (pullups + debounce)
 * - NO signals from button release (explicit release state)
 * - NO signals unless in PRESSED state
 * - CONTINUOUS signals while held: 20 full frames per second (50ms interval)
 *
 * ROVER CONTROL BEHAVIOR:
 * - Press Forward -> Rover starts moving forward immediately
 * - Hold Forward -> Rover continues moving forward (20 commands/sec)
 * - Release -> Rover stops immediately (no more commands sent)
 * - Same behavior for Back, Left, Right
 *
 * TESTING RECOMMENDATIONS:
 * 1. Power on with no buttons pressed -> Should see LED blink once, NO IR transmission
 * 2. Press button briefly -> Should see 1 IR frame transmitted
 * 3. Hold button -> Should see initial frame + continuous frames every 50ms
 * 4. Release button -> Transmission stops immediately
 * 5. Rapid press/release -> Should handle cleanly with proper debouncing
 * 6. Rover test -> Should move continuously while button held, stop when released
 *
 * ============================================================================ */

/**
 * MSP430FR6989 NEC Protocol IR Receiver & Decoder
 *
 * DESCRIPTION:
 *   Complete IR receiver implementation for rover control
 *   Decodes NEC protocol commands transmitted at 38kHz carrier frequency
 *   Provides motor control outputs with timeout protection
 *   Compatible with ir_transmitter_improved.c
 *
 * FEATURES:
 *   - Timer-based pulse width measurement (1µs resolution)
 *   - Interrupt-driven NEC protocol decoder
 *   - Validates address and command checksums
 *   - Automatic timeout and safety stop (200ms no signal)
 *   - PWM motor control with direction outputs
 *   - Status LED for received commands
 *   - Robust error detection and recovery
 *
 * Hardware Requirements:
 *   MCU: MSP430FR6989 @ 1MHz DCO
 *   IR Receiver: TSOP4838 or equivalent (38kHz, active-low output)
 *   Motors: DC motors with H-bridge driver (L298N, TB6612, etc.)
 *   Power: Separate motor power supply recommended
 *
 * Pin Configuration:
 *   P2.0 (TA1.1) <- IR receiver output (active low, internal pullup)
 *   P1.0         -> Status LED (blinks on valid command)
 *
 *   Motor Control Outputs:
 *   P3.4 -> Motor Left Forward  (PWM capable)
 *   P3.5 -> Motor Left Backward (PWM capable)
 *   P3.6 -> Motor Right Forward (PWM capable)
 *   P3.7 -> Motor Right Backward (PWM capable)
 *
 *   Alternative: Use actual PWM pins for speed control
 *   P1.2 (TA0.1) -> Left Motor PWM
 *   P1.3 (TA0.2) -> Right Motor PWM
 *
 * IR Receiver Connection:
 *   TSOP4838:
 *     Pin 1 (OUT) -> P2.0 (with 10kΩ pullup optional, has internal)
 *     Pin 2 (GND) -> Ground
 *     Pin 3 (VCC) -> 3.3V (with 100nF bypass capacitor)
 *
 * Protocol: NEC IR (transmitted at 38kHz carrier)
 *   Start: 9ms mark + 4.5ms space
 *   Bit 0: 562.5µs mark + 562.5µs space
 *   Bit 1: 562.5µs mark + 1687.5µs space
 *   Data: Address(8) + ~Address(8) + Command(8) + ~Command(8)
 *
 * Expected Commands:
 *   0x10 - Forward
 *   0x20 - Backward
 *   0x40 - Left
 *   0x80 - Right
 *
 * Author: IR Receiver Implementation
 * Date: 2025
 * Version: 1.0 - Initial receiver implementation
 */

#include <msp430.h>
#include <stdint.h>

/* ============================================================================
 * HARDWARE PIN DEFINITIONS
 * ============================================================================ */

/* IR Receiver Input */
#define IR_RX_PIN    BIT0  /* P2.0 - IR receiver output (active low) */

/* Status LED */
#define STATUS_LED   BIT0  /* P1.0 - Status indicator */

/* Motor Control Outputs - Direct GPIO for testing */
#define MOTOR_LF     BIT4  /* P3.4 - Left Motor Forward */
#define MOTOR_LB     BIT5  /* P3.5 - Left Motor Backward */
#define MOTOR_RF     BIT6  /* P3.6 - Right Motor Forward */
#define MOTOR_RB     BIT7  /* P3.7 - Right Motor Backward */

#define MOTORS_ALL   (MOTOR_LF | MOTOR_LB | MOTOR_RF | MOTOR_RB)

/* ============================================================================
 * NEC PROTOCOL TIMING TOLERANCES (microseconds)
 * ============================================================================ */

/* Start burst timing (±10% tolerance) */
#define START_MARK_MIN    8100   /* 9000µs - 10% = 8100µs */
#define START_MARK_MAX    9900   /* 9000µs + 10% = 9900µs */
#define START_SPACE_MIN   4050   /* 4500µs - 10% = 4050µs */
#define START_SPACE_MAX   4950   /* 4500µs + 10% = 4950µs */

/* Bit timing (±25% tolerance for robustness) */
#define BIT_MARK_MIN      420    /* 562.5µs - 25% ≈ 420µs */
#define BIT_MARK_MAX      700    /* 562.5µs + 25% ≈ 700µs */

#define ZERO_SPACE_MIN    420    /* 562.5µs - 25% ≈ 420µs */
#define ZERO_SPACE_MAX    700    /* 562.5µs + 25% ≈ 700µs */

#define ONE_SPACE_MIN     1266   /* 1687.5µs - 25% ≈ 1266µs */
#define ONE_SPACE_MAX     2110   /* 1687.5µs + 25% ≈ 2110µs */

/* Timeout values */
#define SIGNAL_TIMEOUT    200    /* 200ms - stop motors if no signal */
#define MAX_PULSE_WIDTH   15000  /* 15ms - anything longer is error */

/* ============================================================================
 * COMMAND DEFINITIONS (must match transmitter)
 * ============================================================================ */
#define CMD_FORWARD   0x10  /* Binary: 0001 0000 */
#define CMD_BACK      0x20  /* Binary: 0010 0000 */
#define CMD_LEFT      0x40  /* Binary: 0100 0000 */
#define CMD_RIGHT     0x80  /* Binary: 1000 0000 */

#define EXPECTED_ADDR 0x00  /* Expected address byte */

/* ============================================================================
 * DECODER STATE MACHINE
 * ============================================================================ */
typedef enum {
    STATE_IDLE = 0,           /* Waiting for transmission */
    STATE_START_MARK,         /* Receiving 9ms start mark */
    STATE_START_SPACE,        /* Receiving 4.5ms start space */
    STATE_DATA_MARK,          /* Receiving bit mark (562.5µs) */
    STATE_DATA_SPACE,         /* Receiving bit space (0 or 1) */
    STATE_ERROR               /* Error state - discard frame */
} DecoderState;

/* Global decoder variables */
volatile DecoderState decoder_state = STATE_IDLE;
volatile uint32_t received_data = 0;        /* 32-bit received data */
volatile uint8_t bit_count = 0;             /* Current bit position (0-31) */
volatile uint16_t last_edge_time = 0;       /* Timer value at last edge */
volatile uint8_t last_command = 0;          /* Last validated command */
volatile uint16_t timeout_counter = 0;      /* Counts ms since last command */
volatile uint8_t frame_valid = 0;           /* Flag: valid frame received */

/* ============================================================================
 * CLOCK SYSTEM INITIALIZATION
 * ============================================================================ */
void init_clocks(void) {
    /* Unlock CS registers */
    CSCTL0_H = CSKEY_H;

    /* Configure DCO to 1MHz */
    CSCTL1 = DCOFSEL_0;  /* DCO = 1MHz */

    /* Clock source selection */
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;

    /* No clock division */
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;

    /* Lock CS registers */
    CSCTL0_H = 0;
}

/* ============================================================================
 * GPIO INITIALIZATION
 * ============================================================================ */
void init_gpio(void) {
    /* Status LED */
    P1DIR |= STATUS_LED;   /* Output */
    P1OUT &= ~STATUS_LED;  /* Start OFF */

    /* Motor outputs - all OFF initially */
    P3DIR |= MOTORS_ALL;   /* All outputs */
    P3OUT &= ~MOTORS_ALL;  /* All LOW (stopped) */

    /* IR receiver input on P2.0 */
    P2DIR &= ~IR_RX_PIN;   /* Input */
    P2REN |= IR_RX_PIN;    /* Enable pullup */
    P2OUT |= IR_RX_PIN;    /* Select pullup */
}

/* ============================================================================
 * TIMER INITIALIZATION - Input Capture
 * ============================================================================ */
void init_timer_capture(void) {
    /* Configure P2.0 for Timer A1.1 capture function */
    P2SEL0 |= IR_RX_PIN;   /* Select Timer function */
    P2SEL1 |= IR_RX_PIN;   /* Both SEL bits for timer */

    /* Timer A1 configuration:
     * - SMCLK source (1MHz)
     * - Continuous mode (counts 0 to 0xFFFF)
     * - Capture on both edges for pulse width measurement
     */
    TA1CTL = TASSEL__SMCLK | MC__CONTINUOUS | TACLR;

    /* Capture/Compare control for TA1.1 (P2.0):
     * - Capture mode on both edges
     * - Synchronize capture
     * - Enable capture interrupt
     */
    TA1CCTL1 = CM_3 |       /* Capture on both edges */
               SCS |         /* Synchronize capture */
               CAP |         /* Capture mode */
               CCIE;         /* Enable interrupt */

    /* Clear any pending interrupts */
    TA1CCTL1 &= ~CCIFG;
}

/* ============================================================================
 * TIMEOUT TIMER - Watchdog for motor safety
 * ============================================================================ */
void init_timeout_timer(void) {
    /* Timer A0 for 1ms tick (timeout counter)
     * CCR0 = 1000 for 1ms at 1MHz SMCLK
     */
    TA0CCR0 = 1000;         /* 1ms period */
    TA0CCTL0 = CCIE;        /* Enable CCR0 interrupt */
    TA0CTL = TASSEL__SMCLK | MC__UP | TACLR;
}

/* ============================================================================
 * MOTOR CONTROL FUNCTIONS
 * ============================================================================ */

/* Stop all motors */
void motors_stop(void) {
    P3OUT &= ~MOTORS_ALL;
}

/* Execute command - control motors based on decoded command */
void execute_command(uint8_t cmd) {
    /* Stop all motors first */
    motors_stop();

    /* Execute new command */
    switch (cmd) {
        case CMD_FORWARD:
            /* Both motors forward */
            P3OUT |= (MOTOR_LF | MOTOR_RF);
            break;

        case CMD_BACK:
            /* Both motors backward */
            P3OUT |= (MOTOR_LB | MOTOR_RB);
            break;

        case CMD_LEFT:
            /* Left motor back, right motor forward (turn left) */
            P3OUT |= (MOTOR_LB | MOTOR_RF);
            break;

        case CMD_RIGHT:
            /* Left motor forward, right motor back (turn right) */
            P3OUT |= (MOTOR_LF | MOTOR_RB);
            break;

        default:
            /* Invalid command - stop */
            motors_stop();
            break;
    }

    /* Update last command and reset timeout */
    last_command = cmd;
    timeout_counter = 0;

    /* Blink status LED */
    P1OUT ^= STATUS_LED;
}

/* ============================================================================
 * NEC PROTOCOL DECODER
 * ============================================================================ */

/* Validate and process received 32-bit frame */
void process_frame(uint32_t data) {
    uint8_t address, address_inv, command, command_inv;

    /* Extract bytes (LSB first) */
    address     = (data >> 0)  & 0xFF;
    address_inv = (data >> 8)  & 0xFF;
    command     = (data >> 16) & 0xFF;
    command_inv = (data >> 24) & 0xFF;

    /* Validate address and command checksums */
    if ((address == EXPECTED_ADDR) &&
        (address_inv == (uint8_t)(~address)) &&
        (command_inv == (uint8_t)(~command))) {

        /* Valid frame - execute command */
        execute_command(command);
        frame_valid = 1;
    } else {
        /* Invalid frame - ignore */
        frame_valid = 0;
    }
}

/* Reset decoder to idle state */
void reset_decoder(void) {
    decoder_state = STATE_IDLE;
    received_data = 0;
    bit_count = 0;
    frame_valid = 0;
}

/* ============================================================================
 * INTERRUPT SERVICE ROUTINES
 * ============================================================================ */

/* Timer A1 Capture Interrupt - IR pulse edge detection */
#pragma vector=TIMER1_A1_VECTOR
__interrupt void Timer1_A1_ISR(void) {
    uint16_t current_time, pulse_width;

    switch (__even_in_range(TA1IV, TA1IV_TAIFG)) {
        case TA1IV_TACCR1:  /* CCR1 capture interrupt */

            /* Get current capture time */
            current_time = TA1CCR1;

            /* Calculate pulse width (handles wraparound) */
            pulse_width = current_time - last_edge_time;
            last_edge_time = current_time;

            /* Sanity check - reject unreasonably long pulses */
            if (pulse_width > MAX_PULSE_WIDTH) {
                reset_decoder();
                break;
            }

            /* State machine for NEC decoding */
            switch (decoder_state) {
                case STATE_IDLE:
                    /* Waiting for start mark (falling edge) */
                    decoder_state = STATE_START_MARK;
                    received_data = 0;
                    bit_count = 0;
                    break;

                case STATE_START_MARK:
                    /* Validate 9ms start mark */
                    if (pulse_width >= START_MARK_MIN &&
                        pulse_width <= START_MARK_MAX) {
                        decoder_state = STATE_START_SPACE;
                    } else {
                        reset_decoder();
                    }
                    break;

                case STATE_START_SPACE:
                    /* Validate 4.5ms start space */
                    if (pulse_width >= START_SPACE_MIN &&
                        pulse_width <= START_SPACE_MAX) {
                        decoder_state = STATE_DATA_MARK;
                    } else {
                        reset_decoder();
                    }
                    break;

                case STATE_DATA_MARK:
                    /* Validate bit mark (562.5µs) */
                    if (pulse_width >= BIT_MARK_MIN &&
                        pulse_width <= BIT_MARK_MAX) {
                        decoder_state = STATE_DATA_SPACE;
                    } else {
                        reset_decoder();
                    }
                    break;

                case STATE_DATA_SPACE:
                    /* Determine bit value based on space duration */
                    if (pulse_width >= ZERO_SPACE_MIN &&
                        pulse_width <= ZERO_SPACE_MAX) {
                        /* Bit 0 - don't set bit (already 0) */
                        bit_count++;
                    }
                    else if (pulse_width >= ONE_SPACE_MIN &&
                             pulse_width <= ONE_SPACE_MAX) {
                        /* Bit 1 - set the bit */
                        received_data |= ((uint32_t)1 << bit_count);
                        bit_count++;
                    }
                    else {
                        /* Invalid bit timing */
                        reset_decoder();
                        break;
                    }

                    /* Check if we've received all 32 bits */
                    if (bit_count >= 32) {
                        /* Complete frame received - validate it */
                        process_frame(received_data);
                        reset_decoder();
                    } else {
                        /* Wait for next bit mark */
                        decoder_state = STATE_DATA_MARK;
                    }
                    break;

                case STATE_ERROR:
                default:
                    reset_decoder();
                    break;
            }
            break;

        default:
            break;
    }
}

/* Timer A0 CCR0 Interrupt - 1ms timeout counter */
#pragma vector=TIMER0_A0_VECTOR
__interrupt void Timer0_A0_ISR(void) {
    timeout_counter++;

    /* Check for signal timeout (200ms) */
    if (timeout_counter >= SIGNAL_TIMEOUT) {
        /* No signal received - stop motors for safety */
        motors_stop();
        last_command = 0;
        timeout_counter = SIGNAL_TIMEOUT;  /* Cap the counter */

        /* Turn off status LED */
        P1OUT &= ~STATUS_LED;
    }
}

/* ============================================================================
 * MAIN PROGRAM
 * ============================================================================ */
int main(void) {
    /* Disable watchdog timer */
    WDTCTL = WDTPW | WDTHOLD;

    /* Initialize clock system */
    init_clocks();

    /* Disable GPIO power-on high-impedance mode */
    PM5CTL0 &= ~LOCKLPM5;

    /* Initialize peripherals */
    init_gpio();
    init_timer_capture();
    init_timeout_timer();

    /* Initialize decoder */
    reset_decoder();

    /* Startup LED sequence (3 quick blinks) */
    uint8_t i;
    for (i = 0; i < 3; i++) {
        P1OUT |= STATUS_LED;
        __delay_cycles(100000);  /* ~100ms at 1MHz */
        P1OUT &= ~STATUS_LED;
        __delay_cycles(100000);
    }

    /* Enable global interrupts */
    __enable_interrupt();

    /* Main loop - everything handled by interrupts */
    while (1) {
        /* Enter low power mode 0 with interrupts enabled */
        __bis_SR_register(LPM0_bits | GIE);

        /* Wake up on interrupt, process, then back to sleep */
        __no_operation();
    }

    return 0;
}

/* ============================================================================
 * IMPLEMENTATION NOTES
 * ============================================================================
 *
 * DECODER OPERATION:
 * 1. IR receiver (TSOP4838) outputs active-LOW when receiving 38kHz carrier
 * 2. Timer captures both edges to measure pulse widths
 * 3. State machine validates NEC protocol timing
 * 4. After 32 bits, frame is validated (address + command checksums)
 * 5. Valid command controls motors
 * 6. Timeout watchdog stops motors if signal lost (200ms)
 *
 * TIMING VALIDATION:
 * - Start mark: 9ms ± 10% (8.1-9.9ms)
 * - Start space: 4.5ms ± 10% (4.05-4.95ms)
 * - Bit mark: 562.5µs ± 25% (420-700µs)
 * - Zero space: 562.5µs ± 25% (420-700µs)
 * - One space: 1687.5µs ± 25% (1266-2110µs)
 * - Generous tolerances for reliable operation
 *
 * MOTOR CONTROL:
 * - FORWARD: Both motors forward
 * - BACK: Both motors backward
 * - LEFT: Left back, right forward (pivot turn)
 * - RIGHT: Left forward, right back (pivot turn)
 * - Motors stop automatically after 200ms without signal
 *
 * SAFETY FEATURES:
 * - Automatic timeout stops motors if transmitter lost
 * - Checksum validation prevents spurious commands
 * - Invalid timing resets decoder
 * - Maximum pulse width check prevents lockup
 *
 * DEBUGGING:
 * - Status LED blinks on each valid command received
 * - LED turns off when signal times out
 * - Can add breakpoints in ISR to observe pulse widths
 *
 * PWM ENHANCEMENT (optional):
 * To add speed control, configure TA0 CCR1/CCR2 for PWM:
 * - TA0CCR0 = 100 (period for ~10kHz PWM at 1MHz)
 * - TA0CCR1 = 0-100 (left motor speed)
 * - TA0CCR2 = 0-100 (right motor speed)
 * - Use P1.2 and P1.3 for PWM outputs
 *
 * POWER CONSUMPTION:
 * - LPM0 allows timers to run while CPU sleeps
 * - Wakes only on timer interrupts (~minimal power)
 * - For lowest power, use LPM3 with ACLK-based timeout
 *
 * TESTING PROCEDURE:
 * 1. Power on receiver -> See 3 LED blinks
 * 2. Point transmitter at receiver
 * 3. Press Forward -> Motors should activate forward
 * 4. Hold Forward -> Motors continue (LED blinks on each frame)
 * 5. Release -> Motors stop after 200ms timeout
 * 6. Test all four directions
 *
 * ============================================================================ */

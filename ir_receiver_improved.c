/**
 * MSP430FR6989 NEC Protocol IR Receiver - IMPROVED VERSION
 *
 * MODIFICATIONS:
 *   - Updated command definitions to match transmitter (0x10, 0x20, 0x40, 0x80)
 *   - Fixed bit decoding to properly handle NEC protocol mark/space edges
 *   - Adjusted timing thresholds for accurate NEC protocol decoding
 *   - Added separate tracking for mark vs space edges
 *   - Improved state machine for robust frame decoding
 *
 * Hardware Requirements:
 *   MCU: MSP430FR6989
 *   IR Receiver: TSOP38238 or similar (38kHz, active-low output)
 *   Motor Driver: L298N or similar
 *
 * Pin Configuration:
 *   P3.7 (TB0.CCI3) <- IR receiver output (active low)
 *   P3.2, P3.3 -> Motor enable pins (ENA, ENB)
 *   P4.0, P4.1 -> Motor direction pins (IN1, IN2)
 *   P1.4, P2.0 -> Motor direction pins (IN3, IN4)
 *
 * Protocol: NEC IR - 38kHz carrier, LSB first
 *
 * Author: Research-grade implementation - Modified
 * Date: 2025
 * Version: 2.0 - Improved NEC decoding
 */

#include <msp430.h>
#include <stdint.h>

/* ============================================================================
 * CONFIGURATION
 * ============================================================================ */
#define IRCONTROLTYPE  1

/* ============================================================================
 * NEC PROTOCOL TIMING THRESHOLDS
 * ============================================================================ */
/* ACLK @ 32.768 kHz → each tick = 30.517578 µs
 *
 * NEC Protocol timing (from transmitter):
 *   Start mark:  9000 µs = 295 ticks
 *   Start space: 4500 µs = 147 ticks
 *   Bit mark:     563 µs =  18 ticks (all bits have same mark)
 *   Zero space:   563 µs =  18 ticks
 *   One space:   1688 µs =  55 ticks
 */

/* Start burst detection */
#define STARTMARKMIN    270    /* 9000 µs - 765 µs = 8235 µs */
#define STARTMARKMAX    330    /* 9000 µs + 1065 µs = 10065 µs */

/* Start space detection */
#define STARTSPACEMIN   130    /* 4500 µs - 570 µs = 3970 µs */
#define STARTSPACEMAX   170    /* 4500 µs + 690 µs = 5190 µs */

/* Bit mark detection (all bit marks are ~563 µs) */
#define BITMARKMIN      12     /* 563 µs - 197 µs = 366 µs */
#define BITMARKMAX      28     /* 563 µs + 281 µs = 854 µs */

/* Logic 0 space detection (563 µs) */
#define ZEROBITMIN      12     /* 563 µs - 197 µs = 366 µs */
#define ZEROBITMAX      28     /* 563 µs + 281 µs = 854 µs */

/* Logic 1 space detection (1688 µs) */
#define ONEBITMIN       45     /* 1688 µs - 685 µs = 1374 µs */
#define ONEBITMAX       70     /* 1688 µs + 825 µs = 2134 µs */

/* ============================================================================
 * COMMAND DEFINITIONS (matching transmitter)
 * ============================================================================ */
#if IRCONTROLTYPE==1
/* NEC command bytes - MUST match transmitter */
#define CMD_FORWARD   0x10    /* Forward motion */
#define CMD_BACK      0x20    /* Backward motion */
#define CMD_LEFT      0x40    /* Left turn */
#define CMD_RIGHT     0x80    /* Right turn */

/* Motor control pins */
#define ENA_PIN  BIT2  /* P3.2 - Motor A Enable */
#define ENB_PIN  BIT3  /* P3.3 - Motor B Enable */
#define IN1_PIN  BIT0  /* P4.0 - Motor A Direction 1 */
#define IN2_PIN  BIT1  /* P4.1 - Motor A Direction 2 */
#define IN3_PIN  BIT4  /* P1.4 - Motor B Direction 1 */
#define IN4_PIN  BIT0  /* P2.0 - Motor B Direction 2 */

/* IR input pin on P3.7 → TB0.CCI3 */
#define IR_PIN   BIT7
#endif

/* ============================================================================
 * IR DECODE STATE AND FLAGS
 * ============================================================================ */
typedef enum {
    IR_NONE = 0,      /* No valid data */
    IR_REPEAT = 1,    /* Repeat code received */
    IR_DONE = 2       /* Complete frame decoded */
} IRStatus;

volatile IRStatus   IRready;
volatile uint32_t   IRdatatmp;      /* Assembled raw 32-bit LSB-first */
volatile uint8_t    bitCount;       /* Number of bits collected (0..32) */
volatile uint8_t    IRcommand;      /* Final command byte when ready */
volatile uint16_t   TimeInterval;   /* Captured interval between edges */
volatile uint8_t    xstate;         /* State machine index */
volatile uint8_t    expectingMark;  /* 1 = expecting mark edge, 0 = expecting space */

/* State machine states */
#define STATE_IDLE           0
#define STATE_START_MARK     1
#define STATE_START_SPACE    2
#define STATE_BITS           3

/* ============================================================================
 * FUNCTION PROTOTYPES
 * ============================================================================ */
void setupOutputs(void);
void setupTimer(void);
void stopMotors(void);
void setMotorForward(void);
void setMotorBackward(void);
void setMotorLeft(void);
void setMotorRight(void);

/* ============================================================================
 * GPIO INITIALIZATION
 * ============================================================================ */
void setupOutputs(void) {
    /* Configure motor control pins as outputs, initially low */
    P3DIR |= (ENA_PIN | ENB_PIN);
    P3OUT &= ~(ENA_PIN | ENB_PIN);

    P4DIR |= (IN1_PIN | IN2_PIN);
    P4OUT &= ~(IN1_PIN | IN2_PIN);

    P1DIR |= IN3_PIN;
    P1OUT &= ~IN3_PIN;

    P2DIR |= IN4_PIN;
    P2OUT &= ~IN4_PIN;

    /* Configure IR input pin for capture function */
    P3DIR &= ~IR_PIN;  /* Input */

    /* Select peripheral function for TB0.CCI3 */
#if defined(P3SEL0)
    P3SEL0 |= IR_PIN;      /* Select Timer function */
    #if defined(P3SEL1)
        P3SEL1 &= ~IR_PIN;
    #endif
#elif defined(P3SEL)
    P3SEL |= IR_PIN;       /* Select peripheral function */
    #if defined(P3SEL2)
        P3SEL2 &= ~IR_PIN;
    #endif
#else
    #warning "No PxSEL register found; check MCU header"
#endif
}

/* ============================================================================
 * TIMER INITIALIZATION
 * ============================================================================ */
void setupTimer(void) {
    /* TimerB0 CCR3: Capture both edges for IR decoding
     * CM_3 = capture on both edges
     * CCIS_0 = capture input select CCI3A
     * SCS = synchronize capture
     * CAP = capture mode
     * CCIE = capture interrupt enable
     */
    TB0CCTL3 = CM_3 | CCIS_0 | SCS | CAP | CCIE;
    TB0CCR3 = 0;

    /* CCR2: Watchdog timeout (~15ms at 32kHz)
     * If no edges for 15ms, reset state machine
     */
    TB0CCR2 = 500;
    TB0CCTL2 = CCIE;

    /* TimerB0: Continuous mode, ACLK source (~32.768 kHz)
     * TBSSEL_1 = ACLK
     * MC_2 = continuous mode
     * TBIE = overflow interrupt enable
     */
    TB0CTL = TBSSEL_1 | MC_2 | TBIE;
}

/* ============================================================================
 * MOTOR CONTROL FUNCTIONS
 * ============================================================================ */
void stopMotors(void) {
    P3OUT &= ~(ENA_PIN | ENB_PIN);  /* Disable both motors */
    P4OUT &= ~(IN1_PIN | IN2_PIN);  /* Clear all direction pins */
    P1OUT &= ~IN3_PIN;
    P2OUT &= ~IN4_PIN;
}

void setMotorForward(void) {
    /* Both motors forward */
    P4OUT |= IN1_PIN;  P4OUT &= ~IN2_PIN;  /* Motor A forward */
    P1OUT |= IN3_PIN;  P2OUT &= ~IN4_PIN;  /* Motor B forward */
    P3OUT |= (ENA_PIN | ENB_PIN);          /* Enable both motors */
}

void setMotorBackward(void) {
    /* Both motors backward */
    P4OUT &= ~IN1_PIN;  P4OUT |= IN2_PIN;  /* Motor A backward */
    P1OUT &= ~IN3_PIN;  P2OUT |= IN4_PIN;  /* Motor B backward */
    P3OUT |= (ENA_PIN | ENB_PIN);          /* Enable both motors */
}

void setMotorLeft(void) {
    /* Motor A backward, Motor B forward = turn left */
    P4OUT &= ~IN1_PIN;  P4OUT |= IN2_PIN;  /* Motor A backward */
    P1OUT |= IN3_PIN;   P2OUT &= ~IN4_PIN; /* Motor B forward */
    P3OUT |= (ENA_PIN | ENB_PIN);          /* Enable both motors */
}

void setMotorRight(void) {
    /* Motor A forward, Motor B backward = turn right */
    P4OUT |= IN1_PIN;   P4OUT &= ~IN2_PIN; /* Motor A forward */
    P1OUT &= ~IN3_PIN;  P2OUT |= IN4_PIN;  /* Motor B backward */
    P3OUT |= (ENA_PIN | ENB_PIN);          /* Enable both motors */
}

/* ============================================================================
 * MAIN PROGRAM
 * ============================================================================ */
int main(void) {
    /* Disable watchdog timer */
    WDTCTL = WDTPW | WDTHOLD;

    /* Initialize decode state */
    IRready = IR_NONE;
    IRdatatmp = 0;
    bitCount = 0;
    xstate = STATE_IDLE;
    expectingMark = 1;  /* After start space, we expect bit marks first */

    /* Initialize hardware */
    setupOutputs();
    setupTimer();

    /* Disable high-impedance mode (FR59xx/FR69xx only) */
#ifdef PM5CTL0
    PM5CTL0 &= ~LOCKLPM5;
#endif

    /* Enable global interrupts */
    __enable_interrupt();

    /* Main control loop */
    while (1) {
        /* Check if valid command received */
        if (IRready == IR_DONE) {
            /* Execute motor command based on received IR code */
            switch (IRcommand) {
                case CMD_FORWARD:
                    setMotorForward();
                    break;

                case CMD_BACK:
                    setMotorBackward();
                    break;

                case CMD_LEFT:
                    setMotorLeft();
                    break;

                case CMD_RIGHT:
                    setMotorRight();
                    break;

                default:
                    /* Unknown command, stop motors */
                    stopMotors();
                    break;
            }

            /* Clear the ready flag */
            IRready = IR_NONE;
        }

        /* Handle repeat code (optional - could extend motor action) */
        if (IRready == IR_REPEAT) {
            /* For now, just clear the flag
             * Could implement: extend current motor action timer
             */
            IRready = IR_NONE;
        }

        /* Enter low power mode 0 (CPU off, all clocks active) */
        __bis_SR_register(LPM0_bits | GIE);
    }
}

/* ============================================================================
 * TIMER B0 INTERRUPT SERVICE ROUTINE
 * ============================================================================ */
#pragma vector = TIMER0_B1_VECTOR
__interrupt void TIMER0_B1_ISR(void) {
    uint16_t iv = TB0IV;  /* Read interrupt vector and clear flag */

    switch (iv) {
        case 0x00: break;  /* No interrupt */
        case 0x02: break;  /* CCR1 not used */

        case 0x04:  /* CCR2 - Timeout watchdog */
            /* No edges received for ~15ms, reset decoder */
            TB0R = 0;
            xstate = STATE_IDLE;
            bitCount = 0;
            IRdatatmp = 0;
            expectingMark = 1;
            IRready = IR_NONE;
            break;

        case 0x06:  /* CCR3 - Capture event (IR edge detected) */
            /* Capture the time interval and reset timer */
            TimeInterval = TB0CCR3;
            TB0R = 0;

            /* State machine for NEC protocol decoding */
            switch (xstate) {
                case STATE_IDLE:
                    /* Waiting for start of frame (first edge) */
                    xstate = STATE_START_MARK;
                    break;

                case STATE_START_MARK:
                    /* Check if this is a valid start mark (~9ms) */
                    if (TimeInterval >= STARTMARKMIN && TimeInterval <= STARTMARKMAX) {
                        xstate = STATE_START_SPACE;
                    } else {
                        /* Invalid start mark, back to idle */
                        xstate = STATE_IDLE;
                    }
                    break;

                case STATE_START_SPACE:
                    /* Check if this is a valid start space (~4.5ms) or repeat (~2.25ms) */
                    if (TimeInterval >= STARTSPACEMIN && TimeInterval <= STARTSPACEMAX) {
                        /* Valid start space, begin collecting bits */
                        xstate = STATE_BITS;
                        bitCount = 0;
                        IRdatatmp = 0;
                        expectingMark = 1;  /* First edge will be a bit mark */
                    } else if (TimeInterval >= 60 && TimeInterval <= 90) {
                        /* Repeat code detected (~2.25ms) */
                        IRready = IR_REPEAT;
                        xstate = STATE_IDLE;
                    } else {
                        /* Invalid timing, reset */
                        xstate = STATE_IDLE;
                    }
                    break;

                case STATE_BITS:
                    /* Collecting 32 data bits (LSB first) */
                    if (expectingMark) {
                        /* This should be a bit mark (~563 µs) */
                        if (TimeInterval >= BITMARKMIN && TimeInterval <= BITMARKMAX) {
                            /* Valid mark, next edge will be space */
                            expectingMark = 0;
                        } else {
                            /* Invalid mark timing, abort frame */
                            xstate = STATE_IDLE;
                            bitCount = 0;
                            IRdatatmp = 0;
                            expectingMark = 1;
                        }
                    } else {
                        /* This should be a bit space (563 µs or 1688 µs) */
                        if (TimeInterval >= ZEROBITMIN && TimeInterval <= ZEROBITMAX) {
                            /* Logic 0 detected */
                            /* IRdatatmp |= (0UL << bitCount); */ /* Not needed, already 0 */
                            bitCount++;
                            expectingMark = 1;  /* Next edge is a mark */
                        } else if (TimeInterval >= ONEBITMIN && TimeInterval <= ONEBITMAX) {
                            /* Logic 1 detected */
                            IRdatatmp |= (1UL << bitCount);
                            bitCount++;
                            expectingMark = 1;  /* Next edge is a mark */
                        } else {
                            /* Invalid space timing, abort frame */
                            xstate = STATE_IDLE;
                            bitCount = 0;
                            IRdatatmp = 0;
                            expectingMark = 1;
                        }

                        /* Check if all 32 bits received */
                        if (bitCount >= 32) {
                            /* Extract frame components (LSB first) */
                            uint8_t addr        = (uint8_t)(IRdatatmp & 0xFF);
                            uint8_t addr_inv    = (uint8_t)((IRdatatmp >> 8) & 0xFF);
                            uint8_t command     = (uint8_t)((IRdatatmp >> 16) & 0xFF);
                            uint8_t command_inv = (uint8_t)((IRdatatmp >> 24) & 0xFF);

                            /* Validate frame integrity */
                            if ((addr ^ addr_inv) == 0xFF && (command ^ command_inv) == 0xFF) {
                                /* Valid frame, save command and signal completion */
                                IRcommand = command;
                                IRready = IR_DONE;

                                /* Wake up main loop */
                                __bic_SR_register_on_exit(LPM0_bits);
                            }

                            /* Reset for next frame */
                            xstate = STATE_IDLE;
                            bitCount = 0;
                            IRdatatmp = 0;
                            expectingMark = 1;
                        }
                    }
                    break;

                default:
                    /* Invalid state, reset */
                    xstate = STATE_IDLE;
                    bitCount = 0;
                    IRdatatmp = 0;
                    expectingMark = 1;
                    break;
            }
            break;

        case 0x08: break;  /* CCR4 not used */
        case 0x0A: break;  /* CCR5 not used */
        case 0x0C: break;  /* CCR6 not used */

        case 0x0E:  /* Timer overflow */
            /* Timer rolled over, reset decoder */
            TB0R = 0;
            xstate = STATE_IDLE;
            bitCount = 0;
            IRdatatmp = 0;
            expectingMark = 1;
            IRready = IR_NONE;
            break;

        default: break;
    }
}

/* ============================================================================
 * IMPROVEMENTS IN THIS VERSION
 * ============================================================================
 *
 * [✓] Updated command codes to match transmitter (0x10, 0x20, 0x40, 0x80)
 * [✓] Fixed bit decoding to properly track mark/space edges
 * [✓] Added expectingMark flag to differentiate edge types
 * [✓] Adjusted timing thresholds for accurate NEC protocol decoding
 * [✓] Improved state machine with clear STATE definitions
 * [✓] Added separate motor control functions for clarity
 * [✓] Proper validation of address and command inverse bytes
 * [✓] Wake from LPM on valid command reception
 * [✓] Robust timeout and overflow handling
 *
 * NEC PROTOCOL FRAME STRUCTURE (32 bits, LSB first):
 * ┌─────────────┬──────────────┬─────────────┬──────────────────┐
 * │  Address    │  ~Address    │   Command   │   ~Command       │
 * │  (8 bits)   │  (8 bits)    │   (8 bits)  │   (8 bits)       │
 * │   0x00      │    0xFF      │  0x10-0x80  │  inverse         │
 * └─────────────┴──────────────┴─────────────┴──────────────────┘
 *
 * TIMING:
 *   Start mark:  9000 µs (295 ticks @ 32.768 kHz)
 *   Start space: 4500 µs (147 ticks)
 *   Bit mark:     563 µs ( 18 ticks) - all bits
 *   Zero space:   563 µs ( 18 ticks) - logic 0
 *   One space:   1688 µs ( 55 ticks) - logic 1
 *
 * COMMAND MAPPING:
 *   0x10 -> Forward (both motors forward)
 *   0x20 -> Backward (both motors backward)
 *   0x40 -> Left (left motor back, right forward)
 *   0x80 -> Right (left motor forward, right back)
 *
 * ============================================================================ */

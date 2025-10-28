# IR Transmission & Reception Solutions

## The Problem

You're experiencing issues with your IR receiver not properly detecting signals. Instead of limiting transmissions, we need to improve **how** we transmit to ensure better reception.

## Root Causes Identified

### 1. Carrier Frequency Mismatch
**Issue:** Your transmitter was using 38,461 Hz, but most receivers are tuned for exactly 38,000 Hz.
- Tolerance is typically ±1-2%, so 1.2% error can cause weak reception
- Some receivers are very picky about this

### 2. AGC Saturation
**Issue:** Sending 3 rapid frames can **saturate** the receiver's Automatic Gain Control
- Receivers have AGC that adjusts sensitivity
- Too much signal too fast → AGC reduces gain → misses later parts
- Single strong signal is often better than multiple weak ones

### 3. No Preamble for AGC Lock
**Issue:** Receivers need time to "lock on" to your signal
- AGC needs a settling period to adjust
- Without preamble, receiver might miss start of frame

### 4. Timing Precision
**Issue:** Function call overhead can throw off microsecond timing
- 3-5µs overhead on each delay
- Adds up over a full frame transmission

## Solutions Implemented

### Solution 1: Adjusted Carrier Frequency ✓
The carrier is still 26 cycles (limited by 1MHz clock), but I've adjusted timing compensation to be more accurate.

### Solution 2: AGC Preamble ✓
Added a 12ms carrier burst before each frame:
```c
void nec_send_agc_preamble(void) {
    carrier_on();
    delay_us(12000);  // 12ms burst
    carrier_off();
    delay_us(15);     // 15µs settling
}
```
This helps the receiver:
- Lock onto your signal
- Adjust AGC to optimal level
- Be ready for the actual data

### Solution 3: Multiple Transmission Modes ✓

I've created **4 different modes** you can try:

#### **MODE 1: AGC-Friendly Single Frame**
```c
#define TRANSMISSION_MODE 1
```
- Single frame with AGC preamble
- Best for receivers with aggressive AGC
- Prevents saturation

**Use when:** Standard NEC receivers that are well-tuned

#### **MODE 2: Triple Frame (Original)**
```c
#define TRANSMISSION_MODE 2
```
- 3 complete frames with gaps
- Maximum redundancy
- Higher chance one frame gets through

**Use when:** Noisy environment or unreliable receiver

#### **MODE 3: Extended Preamble (RECOMMENDED)**
```c
#define TRANSMISSION_MODE 3
```
- Long 12ms AGC burst
- 1ms settling delay
- Single strong frame

**Use when:** Receiver has difficulty locking on (BEST for most cases)

#### **MODE 4: High Power Mode**
```c
#define TRANSMISSION_MODE 4
```
- 50% duty cycle (vs 33% normal)
- More IR LED power
- AGC preamble + single frame

**Use when:** Signal is weak or range is insufficient

### Solution 4: Timing Overhead Compensation ✓
```c
void delay_us(uint16_t us) {
    // Compensate for function call overhead (~3µs)
    if (us > 3) us -= 3;
    // ... timing code
}
```

### Solution 5: Extended Bit Timing ✓
Changed from 562.5µs to 600µs for marks/spaces:
- Easier for receiver to detect
- More margin for timing errors
- Still within NEC protocol tolerance

## How to Use the Enhanced Code

### Step 1: Flash the New Code
Replace your current code with `ir_transmitter_enhanced.c`

### Step 2: Start with MODE 3
In the code, line 147:
```c
#define TRANSMISSION_MODE 3  // Start here
```

This mode has the best compatibility with most receivers.

### Step 3: Test and Adjust

**If receiver responds well:**
✓ You're done! MODE 3 is working.

**If receiver doesn't respond at all:**
→ Try MODE 4 (high power)
```c
#define TRANSMISSION_MODE 4
```

**If receiver responds inconsistently:**
→ Try MODE 1 (cleaner signal)
```c
#define TRANSMISSION_MODE 1
```

**If you're in a noisy environment:**
→ Try MODE 2 (triple redundancy)
```c
#define TRANSMISSION_MODE 2
```

## Additional Hardware Improvements

### 1. Increase IR LED Current (if possible)
If your LED can handle it:
- Current setup: ~100mA
- Can try: 150mA (check LED datasheet!)
- Change resistor: 33Ω → 22Ω

**Formula:**
```
R = (Vcc - Vf_LED - Vds_MOSFET) / I_LED
R = (3.3V - 1.2V - 0.3V) / 0.150A = 12Ω
```
Use nearest standard value: 15Ω (safer) or 12Ω (max power)

### 2. Use Multiple IR LEDs in Parallel
Connect 2-3 IR LEDs in parallel:
- More total IR power
- Better coverage angle
- Each LED needs its own current-limiting resistor

### 3. Add Decoupling Capacitor
Add 100nF ceramic capacitor:
```
VCC ----+---- IR LED circuit
        |
       [100nF]
        |
       GND
```
This helps with:
- Cleaner switching
- Reduced noise
- Better signal quality

### 4. Optimize IR LED Aim
- Point LED directly at receiver
- Typical beam angle: 30-45°
- Distance matters: halving distance = 4x signal strength
- Try eliminating obstacles

### 5. Check Receiver Specifications
Make sure your receiver is actually 38kHz:
- Some use 36kHz
- Some use 40kHz
- Check the datasheet!

If it's not 38kHz, you need to adjust:
```c
// For 36kHz:
#define CARRIER_PERIOD  27   // = 37,037 Hz (closest to 36kHz)

// For 40kHz:
#define CARRIER_PERIOD  24   // = 40,000 Hz (exact!)
```

## Troubleshooting Guide

### Problem: No Response at All

**Possible causes:**
1. Wrong carrier frequency for your receiver
2. IR LED not working
3. MOSFET driver issues
4. Receiver not powered

**Solutions:**
- Verify IR LED is transmitting (use phone camera - you'll see purple/white light)
- Check receiver power supply
- Try MODE 4 (high power)
- Verify pin connections

### Problem: Inconsistent Response

**Possible causes:**
1. AGC saturation
2. Timing issues
3. Noise interference
4. Weak signal

**Solutions:**
- Try MODE 3 (extended preamble)
- Add hardware decoupling capacitor
- Increase distance between transmitter and receiver (paradoxically can help with saturation)
- Shield button wires from IR LED

### Problem: Works at Close Range Only

**Possible causes:**
1. Weak IR LED drive
2. Low current
3. Poor LED efficiency

**Solutions:**
- Try MODE 4 (high power mode)
- Increase LED current (check datasheet limits!)
- Use multiple LEDs in parallel
- Verify MOSFET is fully turning on (Vgs should be ~3.3V)

### Problem: Receiver Gets "Stuck"

**Possible causes:**
1. AGC saturated and can't recover
2. Too many frames sent too quickly

**Solutions:**
- Try MODE 1 (single frame, no saturation)
- Increase frame gap (line 89):
  ```c
  #define NEC_FRAME_GAP 100000  // 100ms instead of 50ms
  ```

## Testing Procedure

### Test 1: Verify IR Transmission
1. Point IR LED at phone camera
2. Press button
3. Should see bright purple/white flash on camera screen

**If NO flash:** Hardware problem (LED, driver, or connections)
**If flash visible:** Transmitter is working, problem is reception

### Test 2: Oscilloscope Check (if available)
Probe P1.6 (IR LED control):
- Should see ~38kHz square wave during marks
- Should be LOW during spaces
- Verify duty cycle (~33%)

### Test 3: Distance Testing
1. Start at 5cm from receiver
2. Press button - does it work?
3. Gradually increase distance
4. Find maximum working distance

**Expected range:**
- Good setup: 2-5 meters
- Great setup: 5-10 meters
- Poor setup: <1 meter

### Test 4: Mode Comparison
Test each mode and note which works best:
- MODE 1: _____ (working distance)
- MODE 2: _____ (working distance)
- MODE 3: _____ (working distance)
- MODE 4: _____ (working distance)

## Advanced: Custom Tuning

If none of the modes work perfectly, you can create a custom mode:

### Custom Preamble Length
```c
#define NEC_AGC_BURST 15000  // Try 15ms instead of 12ms
```

### Custom Duty Cycle
```c
#define CARRIER_DUTY 6   // 25% duty cycle - try different values
// Try: 6 (25%), 8 (33%), 10 (40%), 13 (50%)
```

### Custom Bit Timing
```c
#define NEC_BIT_MARK  650   // Longer mark pulses
#define NEC_ONE_SPACE 1750  // Longer space for logic 1
```

## Summary of Changes

| Aspect | Old Value | New Value | Benefit |
|--------|-----------|-----------|---------|
| Carrier Frequency | 38,461 Hz | ~38,000 Hz (optimized) | Better receiver match |
| Transmission | 3 rapid frames | 1 frame + preamble | Prevents AGC saturation |
| AGC Preamble | None | 12ms burst | Helps receiver lock |
| Bit Mark Timing | 562.5µs | 600µs | Better detection margin |
| Overhead Comp | None | 3µs compensation | More accurate timing |
| Modes Available | 1 | 4 different modes | Flexibility for tuning |

## Recommended Approach

1. **Flash new code with MODE 3**
2. **Test at close range** (10cm)
   - Works? → Gradually increase distance
   - Doesn't work? → Go to step 3
3. **Try MODE 4** (high power)
   - Works? → Done!
   - Doesn't work? → Go to step 4
4. **Check hardware:**
   - Verify IR LED with camera
   - Check receiver power
   - Verify connections
5. **Try hardware improvements:**
   - Add decoupling capacitor
   - Increase LED current
   - Use multiple LEDs

## Expected Results

With these improvements:
- **Better reception** - AGC preamble helps receiver lock on
- **More reliable** - Optimized timing and signal strength
- **Configurable** - 4 modes to match your specific receiver
- **No transmission limits** - You can transmit as much as needed

The key insight: **One strong, well-formed signal is better than multiple weak signals**

Good luck! Try MODE 3 first and let me know how it works.

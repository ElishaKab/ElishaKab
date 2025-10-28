# IR Transmitter Testing Guide

## Your Question: "Will sending only command bits work?"

**ANSWER: Probably NOT for standard NEC receivers**

The NEC IR protocol requires:
- **32 data bits**: Address (8) + Address Inverse (8) + Command (8) + Command Inverse (8)
- Most IR receivers expect the FULL frame

However, some simple toys or non-standard devices might accept shorter formats.

---

## Three Versions Provided

### 1. **ir_transmitter_test.c** - START HERE! ⭐
**Purpose:** Verify your hardware is working

**What it does:**
- Sends simple test patterns
- No complex protocol
- Visual feedback via LED and phone camera
- Four different test modes

**When to use:**
- First time testing
- Hardware troubleshooting
- Not sure if IR LED is working
- Want to verify 38kHz carrier

**How to test:**
1. Flash this code to your MSP430
2. Use phone camera pointed at IR LED
3. Press buttons and watch for IR flashes on camera
4. Status LED blinks during transmission

**Buttons:**
- **Forward (P3.0):** Sends 9ms burst (NEC start pulse)
- **Right (P3.1):** Sends 3 short bursts
- **Reverse (P2.4):** Sends bit pattern
- **Left (P2.5):** Sends 5-second continuous carrier

---

### 2. **ir_transmitter_simplified.c** - Try This Second
**Purpose:** Minimal protocol for faster transmission

**What it does:**
- Sends START BURST (9ms + 4.5ms) ✓
- Sends COMMAND byte (8 bits) ✓
- Sends COMMAND INVERSE (8 bits) ✓
- **SKIPS** Address bytes ✗
- Total: 16 data bits instead of 32

**Advantages:**
- Faster transmission (~25ms vs ~67ms)
- Less timing-sensitive
- Still has error detection
- May work with simple receivers

**Disadvantages:**
- NOT standard NEC protocol
- Won't work with strict NEC receivers
- No address differentiation

**Commands:**
- Forward: 0x10
- Back: 0x20
- Left: 0x40
- Right: 0x80

---

### 3. **ir_transmitter_improved.c** - Full Standard Protocol
**Purpose:** Complete NEC protocol implementation

**What it does:**
- Full 32-bit NEC frames
- Address: 0x00 / Inverse: 0xFF
- Command + Command Inverse
- Robust debouncing
- Startup settling time
- Repeat codes for held buttons

**When to use:**
- Your receiver requires full NEC protocol
- Need standard-compliant transmission
- Hardware is verified working
- Need reliable, professional implementation

---

## Testing Strategy

### Step 1: Hardware Verification
```
USE: ir_transmitter_test.c
```

1. Flash the test version
2. Use phone camera to see IR LED
3. Press buttons and verify you see flashes
4. If you DON'T see flashes → **Hardware problem**

**If hardware test FAILS:**
- Check IR LED polarity (cathode to driver)
- Verify P1.6 connection
- Check MOSFET gate connection
- Verify current limiting resistor (33Ω)
- Check power supply voltage

---

### Step 2: Protocol Testing
```
USE: ir_transmitter_simplified.c
```

**If hardware test PASSED:**
1. Flash the simplified version
2. Point at your IR receiver/toy
3. Press buttons
4. Check if device responds

**If simplified version WORKS:**
- Your receiver accepts non-standard formats
- Stick with simplified version
- Faster and simpler

**If simplified version DOESN'T WORK:**
- Receiver requires full protocol
- Move to Step 3

---

### Step 3: Full Protocol
```
USE: ir_transmitter_improved.c
```

1. Flash the full protocol version
2. Test with your device
3. If still doesn't work, may need to:
   - Try different address (currently 0x00)
   - Check receiver's expected protocol
   - Verify receiver is NEC-compatible
   - Check carrier frequency (38kHz vs 36kHz vs 40kHz)

---

## Hardware Connection Diagram

```
MSP430FR6989
     |
     P1.6 ----[10kΩ]---- MOSFET Gate
                              |
     VCC --------------- MOSFET Drain
                              |
                         MOSFET Source
                              |
                         [33Ω Resistor]
                              |
                         IR LED Cathode
                              |
     GND ----------------- IR LED Anode


Buttons (Active Low with Pullups):
- P3.0: Forward
- P3.1: Right
- P2.4: Reverse
- P2.5: Left

Status LED:
- P1.0: LED Anode (Cathode to GND via resistor)
```

---

## Common Problems & Solutions

### Problem: Can't see IR LED on camera
**Cause:** Hardware issue
**Solution:**
- Verify IR LED polarity
- Check MOSFET connections
- Measure voltage at P1.6 (should toggle)
- Check current limiting resistor

### Problem: IR LED works but receiver doesn't respond
**Cause:** Protocol mismatch
**Solution:**
- Try simplified version first
- Check receiver datasheet for protocol
- Try different address values
- Verify carrier frequency

### Problem: Works intermittently
**Cause:** Timing or power issues
**Solution:**
- Check power supply stability
- Verify 1MHz clock frequency
- Add decoupling capacitors
- Check for loose connections

### Problem: Button presses send multiple commands
**Cause:** Debouncing issue
**Solution:**
- Use improved version (has better debouncing)
- Increase DEBOUNCE_THRESHOLD
- Check button quality

---

## Quick Comparison Table

| Feature | Test Version | Simplified | Full Protocol |
|---------|-------------|------------|---------------|
| Purpose | Hardware check | Fast/simple | Standard NEC |
| Data bits | Variable | 16 bits | 32 bits |
| Transmission time | Varies | ~25ms | ~67ms |
| Address bytes | No | No | Yes (0x00/0xFF) |
| Standard compliant | No | Partial | Yes |
| Use for | Testing | Simple toys | Standard receivers |

---

## Next Steps

1. **Start with TEST version** to verify hardware
2. **If hardware works**, try SIMPLIFIED version
3. **If receiver needs full protocol**, use IMPROVED version
4. **If nothing works**, check:
   - Receiver protocol (might not be NEC)
   - Carrier frequency (might be 36kHz or 40kHz)
   - Address bytes (might need specific address)

---

## Need More Help?

**Still not working?** Check these:

1. **Receiver Type:** What device are you controlling?
   - Toy car? (Often uses simplified protocols)
   - TV/AC remote? (Usually standard NEC)
   - Arduino IR receiver? (Specify expected protocol)

2. **Carrier Frequency:** Most use 38kHz, but some use:
   - 36kHz (some Sony devices)
   - 40kHz (some appliances)
   - 56kHz (some RC toys)

3. **Protocol Type:** Might not be NEC at all:
   - RC5 (Philips)
   - RC6 (Philips)
   - SIRC (Sony)
   - Samsung protocol
   - Raw PWM signals

4. **Debugging Tools:**
   - Phone camera (verifies IR LED works)
   - Oscilloscope (checks carrier frequency)
   - Logic analyzer (verifies protocol timing)
   - Another IR receiver module (decodes signals)

---

## Files Summary

- **ir_transmitter_test.c** → Hardware verification ⭐ START HERE
- **ir_transmitter_simplified.c** → Fast 16-bit protocol
- **ir_transmitter_improved.c** → Full NEC protocol (your original)

Good luck! Test the hardware version first, then work your way up.

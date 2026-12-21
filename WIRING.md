# LittleRobot — электрическая схема и распиновка

Документ соответствует прошивке `src/main.cpp` для ESP32-WROOM-32, приёмника Microzone MC8RE-V2, TXS0108E, PCA9685 и внешних RC-модулей. Это схема сигнальных соединений и рекомендуемого распределения питания; силовые контакты реле и клеммы неизвестных модулей нужно сверить с маркировкой конкретных плат.

## 1. Общая архитектура

```text
Microzone MC8RE-V2 SBUS (3.3 V, inverted)
       |
       v
NPN hardware inverter (1 kΩ base, 10 kΩ collector pull-up to 3.3 V)
       |
       v
ESP32 GPIO16 / UART2 RX
       |
       +---- Wi-Fi access point + web controller
       |
       +---- GPIO14 -> transistor/relay driver -> main motor power relay
       |
       +---- GPIO23 -> PCA9685 OE (LOW = outputs enabled)
       |
       +---- GPIO21/22 -- TXS0108E A1/A2 <-> B1/B2 -- PCA9685 SDA/SCL
       |
       +---- GPIO25/26 -- TXS0108E A3/A4 -> B3/B4 -- stepper STEP/DIR

PCA9685 (VCC = regulated 5 V, push-pull outputs)
       |-- PWM0 -> left track RC throttle/reverse module
       |-- PWM1 -> right track RC throttle/reverse module
       |-- PWM2 -> 2-channel RC PWM relay module -> 12 V actuator
       |-- PWM3 -> brush RC throttle/reverse module
       '-- PWM4..15 spare
```

## 2. Microzone MC8RE-V2 — SBUS input

The MC8RE-V2 manual specifies SBUS logic high at 3.3 V, 100 kbaud, 8E2, 25-byte frames at approximately 14 ms intervals. The manual explicitly requires hardware signal inversion; software UART inversion is not a substitute.

| Receiver connection | Connect to |
|---|---|
| SBUS signal output | NPN base through 1 kΩ resistor |
| Receiver GND | Common GND |
| Receiver +V | Regulated 5 V (receiver supply range 4.5–6 V) |

NPN inverter wiring:

| NPN node | Connection |
|---|---|
| Base (B) | SBUS through 1 kΩ |
| Emitter (E) | GND |
| Collector (C) | ESP32 GPIO16 / UART2 RX |
| Pull-up | 10 kΩ from collector to ESP32 3.3 V |

Use a small-signal NPN transistor (for example 2N2222/BC547), but verify the actual B/C/E pinout for the exact transistor package. Do not pull the collector up to 5 V. Join receiver, transistor and ESP32 grounds.

Firmware setting: `SBUS_INVERTED = false`, because the external transistor performs the required inversion. Do not connect the SBUS line to TXS0108E.

## 3. ESP32-WROOM-32 pinout

| ESP32 pin | Function | Connection |
|---|---|---|
| GPIO16 | SBUS UART2 RX | NPN inverter collector |
| GPIO21 | I²C SDA, 3.3 V side | TXS0108E A1 / LV1 |
| GPIO22 | I²C SCL, 3.3 V side | TXS0108E A2 / LV2 |
| GPIO23 | PCA9685 OE | PCA9685 OE directly; held LOW |
| GPIO13 | Optional physical MIX switch | Disabled in current firmware (`MIX_SWITCH_ENABLED=false`) |
| GPIO14 | Main motor power relay command | Relay module input or transistor driver; active LOW |
| GPIO25 | Stepper STEP, 3.3 V side | TXS0108E A3 / LV3 |
| GPIO26 | Stepper DIR, 3.3 V side | TXS0108E A4 / LV4 |
| 3V3 | Logic supply | TXS0108E VCCA, SBUS collector pull-up |
| 5V/VIN | Regulated 5 V input rail | Receiver and TXS0108E VCCB/PCA9685 VCC, subject to supply capacity |
| GND | Common reference | All signal-side grounds |

Do not connect a relay coil directly to GPIO14. Use a suitable transistor/MOSFET driver or a relay input module. For a DC relay coil, provide a flyback diode unless the driver board already includes one. The main contactor must be rated for the actual DC voltage, continuous current and motor inrush current.

## 4. TXS0108E — all four level-shifted lines

TXS0108E is a bidirectional, non-inverting level translator. The A side follows VCCA and the B side follows VCCB. Its OE input is active HIGH.

| TXS0108E breakout pin | Connection |
|---|---|
| VCCA / LV | ESP32 3.3 V |
| VCCB / HV | Regulated 5 V |
| GND | Common GND |
| OE | 3.3 V (VCCA) to enable the translator |
| A1 / LV1 | ESP32 GPIO21 SDA |
| B1 / HV1 | PCA9685 SDA |
| A2 / LV2 | ESP32 GPIO22 SCL |
| B2 / HV2 | PCA9685 SCL |
| A3 / LV3 | ESP32 GPIO25 STEP |
| B3 / HV3 | Stepper driver STEP input |
| A4 / LV4 | ESP32 GPIO26 DIR |
| B4 / HV4 | Stepper driver DIR input |
| A5–A8 / LV5–LV8 | Spare |
| B5–B8 / HV5–HV8 | Spare |

Place 100 nF decoupling capacitors from VCCA to GND and VCCB to GND close to the module if the breakout does not already contain them. Keep the I²C wiring short; firmware uses 100 kHz.

TXS0108E is a logic translator, not a power driver. Before connecting STEP/DIR directly, check the stepper driver's input current and logic requirements. If the driver's optocoupler inputs need more current than the translator can safely provide, add a suitable 5 V buffer/driver stage.

## 5. PCA9685 — 5 V PWM outputs

| PCA9685 pin | Connection |
|---|---|
| VCC | Regulated 5 V logic supply |
| GND | Common GND |
| SDA | TXS0108E B1 / HV1 |
| SCL | TXS0108E B2 / HV2 |
| OE | ESP32 GPIO23; LOW keeps PWM outputs enabled |
| V+ | Not used for these signal-only modules; do not connect the motor battery here |

Firmware configures `pca.setOutputMode(true)` (push-pull/totem-pole) and 50 Hz PWM. With PCA9685 VCC supplied at 5 V, the PWM HIGH level is 5 V. PWM outputs are signal lines only; they do not power the connected modules. At startup firmware initializes all 16 PCA9685 channels to 1500 µs at 50 Hz. Channels 0–3 are actively controlled; channels 4–15 remain at neutral as spare outputs until assigned in firmware.

Keep PCA9685 OE LOW as configured. Add a 10 kΩ pull-down from OE to GND so outputs remain enabled while ESP32 GPIO23 is in reset/high-impedance state. GPIO23 is also driven LOW by firmware after boot.

| PCA9685 output | Device |
|---|---|
| PWM0 | Left track RC throttle/reverse converter |
| PWM1 | Right track RC throttle/reverse converter |
| PWM2 | Two-channel RC PWM relay module for the actuator |
| PWM3 | Brush RC throttle/reverse converter |
| PWM4–PWM15 | Spare PWM outputs; initialized to neutral 1500 µs at 50 Hz |

PWM calibration defaults to 1000/1500/2000 µs at 50 Hz. Calibrate each module's neutral and endpoints with a servo tester or oscilloscope before connecting motor power.

## 6. Motor modules and actuator power

- Each track/brush RC throttle-reverse converter receives its own PWM signal from PCA9685 PWM0, PWM1 or PWM3.
- Power these three converters only within the voltage range printed on the exact module (the supplied product description indicated 7–15 V). If the battery can exceed that maximum (for example a fully charged 4S pack), use a suitable DC-DC converter.
- The actuator's two-channel PWM relay module receives PCA9685 PWM2. Power the relay module itself only within its own marked input range (the supplied product description indicated 4.8–10 V).
- The relay contacts switch the actuator's separate 12 V supply and reverse polarity across the two actuator wires. Use a fuse in the actuator branch. Verify the contact diagram and ensure the two directions can never be energized simultaneously.
- GPIO14 controls the separate main motor-power relay/contactor. Its contacts switch the supply to the motor control modules. Use a DC-rated contactor with adequate inrush margin and a fuse close to the battery.
- Do not connect battery voltage to PCA9685 VCC, TXS0108E VCCB, ESP32 GPIO or the PWM signal pins.
- Join signal grounds unless a specific module is genuinely galvanically isolated and its manual requires isolated wiring. Do not assume isolation from the presence of relays.

## 7. Stepper driver

| Signal | Route |
|---|---|
| STEP | ESP32 GPIO25 -> TXS A3/B3 -> driver STEP |
| DIR | ESP32 GPIO26 -> TXS A4/B4 -> driver DIR |
| GND/reference | Common GND, unless the driver manual explicitly specifies isolated input wiring |
| Motor supply | Separate supply connected to the stepper driver power terminals, never to TXS0108E |

CH8 controls direction and step rate. Neutral stops STEP pulses. Current firmware generates approximately 80–1500 steps/s. Confirm the driver's required input current and whether its STEP/DIR inputs are common-anode, common-cathode or optically isolated before wiring.

## 8. SBUS channel assignment

| SBUS channel | Function |
|---|---|
| CH1 | Left track -> PCA9685 PWM0 |
| CH2 | Right track -> PCA9685 PWM1 |
| CH3 | Ignored |
| CH4 | Ignored |
| CH5 | Actuator -> PCA9685 PWM2 |
| CH6 | Three-position record/play switch: below 1475 µs = REC; 1475–1525 µs = STOP/arm; above 1525 µs = PLAY |
| CH7 | Brush -> PCA9685 PWM3 |
| CH8 | Stepper speed/direction -> GPIO25/26 |
| CH9–CH16 | Reserved |

For CH6, first move the switch to the centre after power-up to arm it. Centre stops recording/playback; lower position records; upper position plays the latest saved route.

## 9. Power and safety checklist

1. Use regulated 5 V for ESP32 VIN/5V, receiver (within its 4.5–6 V range), TXS0108E VCCB and PCA9685 VCC. Check the regulator current budget.
2. Use 3.3 V only for TXS0108E VCCA, NPN collector pull-up and ESP32-side logic.
3. Never apply 5 V to ESP32 GPIO16/21/22/25/26.
4. Keep motor/actuator supplies separate from logic supplies; size wiring, fuses and DC contactors for real stall/inrush current.
5. First test with motor power disconnected: verify SBUS frames and all 16 channels, I²C/PCA9685 detection, 5 V PWM HIGH level, STEP/DIR levels, relay polarity and neutral outputs.
6. Test loss of SBUS, Wi-Fi timeout, emergency STOP and power-relay drop-out.
7. PCA9685 continues its last PWM state if ESP32 freezes. The software STOP and PCA9685 OE are not substitutes for an independent emergency power disconnect. Use a physical emergency stop that removes motor power.

## References

- [Microzone MC8RE-V2 manual](https://device.report/m/2d0e321622ef9f84cf679a7d23d0f9bd4742e0e7595a50eb3c191b0033b7c49a.pdf)
- [Texas Instruments TXS0108E datasheet](https://www.ti.com/lit/ds/symlink/txs0108e.pdf)
- [Adafruit PCA9685 library — setOutputMode](https://adafruit.github.io/Adafruit-PWM-Servo-Driver-Library/html/class_adafruit___p_w_m_servo_driver.html)

# Autonomous Recycling Rover

A Raspberry Pi Pico (RP2040) rover that finds a washer of a target color, picks it up with an electromagnet arm, and delivers it to the matching bucket using an IR beacon and dead reckoning. It drives through a custom two-channel MOSFET H-bridge and is protected by an analog overcurrent board.

Class project, Texas Tech University, November 2026.

<p><img src="img/rover.jpg" alt="The finished rover with its electromagnet arm lowered" width="49%"> <img src="img/rover-arena.jpg" alt="The rover at the magenta bucket in the arena" width="49%"></p>

## How it works

The firmware is a MicroPython state machine:

1. **Search.** Drives a zigzag pattern, turning 120° when a reflectance sensor sees the arena's border tape. Ultrasonic sensors front and back avoid obstacles.
2. **Pick up.** When the TCS3200 color sensor classifies the target color, the electromagnet turns on and a 270° servo arm swings the washer over the bin. Colors are matched to taught samples using color shares and log brightness.
3. **Deliver.** Dead-reckons back to 50 cm in front of its start, sweeps to find the NEC-coded IR beacon, backs along that line, squares up to the bucket with the ultrasonic echo, and dumps.
4. **Protect.** The H-bridge driver never drives forward and reverse on one bridge at once and inserts a 10 ms dead time on direction changes. A comparator-based overcurrent board stops the motors when a wheel jams.

The remote's POWER button runs the full mission. FUNC/STOP runs the one-washer functionality test.

## Hardware

| Part | Details |
|---|---|
| Controller | Raspberry Pi Pico H (RP2040), MicroPython |
| Motor drive | Custom H-bridges: G45P40T P-channel high side, IRLZ44N N-channel low side, 4N25 optocouplers, 200 Hz PWM; 4 TT gear motors |
| Overcurrent protection | LM393 dual-comparator board with low-side shunt resistors |
| Sensors | TCS3200 color, QRE1113 reflectance (front digital, back analog), 2× HC-SR04 ultrasonic, TSOP38238 IR receiver |
| Actuators | 270° 20 kg servo (arm), MG996R servo (bin), MOSFET-switched electromagnet, RGB LED |
| Power | Tenergy 9.6 V 2000 mAh NiMH pack, buck converter |
| Mechanical | Custom parts modeled in Autodesk Fusion and 3D printed |

## The hardest problem: overcurrent protection that never tripped

Holding a wheel still never stopped the motors, even at the most sensitive setting. I found three separate causes.

1. **Characterizing the board.** With no bench instruments, I used the Pico itself: a PWM pin through an RC filter as a DAC to sweep the input, and pin interrupts to time the output. The trip threshold adjusts from 0.43 V to 2.60 V, with about 10 mV of hysteresis, and the two channels match within about 10 mV.
2. **Wrong sense point.** The sense input was on the high-side MOSFET's source, which sits near the 9.6 V battery voltage. I moved the shunt and sense input to the low-side IRLZ44N sources, near 0 V.
3. **Shunt too small.** A 0.1 Ω shunt needed 4.3 A to reach the 0.43 V minimum, so one stalled wheel never tripped it. I resized it to about 0.5 Ω using I = V / R and checked heating with P = I²R.
4. **PWM chopped the signal.** The 200 Hz motor PWM turned a steady stall into 2–3 ms comparator pulses, so a "HIGH for 300 ms" rule could never fire. The fix measures what fraction of each 300 ms window the output is HIGH, against a learned normal-driving baseline, and ignores start-up inrush.

| Condition | Comparator HIGH time |
|---|---|
| Normal driving | 0–3% (single windows up to 6–9%) |
| Wheel held | 15–41%, trips the stop |

## Measured results

- Forward speed: 226 mm/s at 55% PWM. Reverse: 165 mm/s at 45%.
- Turn rate constant: 5.58 °/s per % speed (a commanded 360° turn measured 300° before calibration).
- Arm: 240–254° puts the magnet over the bin.
- IR receiver decodes the beacon from about ±45° off-axis.

## Repository layout

```
rover_code/
  main.py            full mission and FUNC/STOP test mode
  TT_Motors.py       H-bridge driver with dead reckoning
  OverCurrent.py     duty-cycle jam detector
  Color_Sensor.py  Reflectance.py  Ultrasonic.py  IR_Receiver.py
  Servo.py  Electromagnet.py  RGB_LED.py
docs/
  Overcurrent_Board_Datasheet.pdf   7-page datasheet I wrote for other teams
img/                 photos
cad/
  rover_chassis_assembled.stl   chassis with lid, modeled in Autodesk Fusion
  rover_full.3mf                full rover with all parts and colors
```

## Running it

1. Flash MicroPython to the Pico.
2. Copy everything in `rover_code/` to the Pico with Thonny.
3. Calibrate the sensors first: color (`color_cal2.json`), reflectance (`refl_cal.json`), ultrasonic (`us_cal.json`) and the odometry rates in `TT_Motors.py`. The calibration test scripts are not in this repo yet.
4. Reset the Pico, then press POWER on the remote to start the mission.

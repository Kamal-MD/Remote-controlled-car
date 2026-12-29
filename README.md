# Bluetooth RC car with obstacle avoidance

Arduino Uno car driven from a phone through an HC-05. Driving forward into an obstacle makes it reverse on its own.

## Parts
Arduino Uno, HC-05, L298N, HC-SR04, two DC motors, caster ball, 4 x AA batteries, 1000 uF capacitor, three 1 kOhm resistors.

## Wiring
| Arduino | Connects to |
|---|---|
| D2 | HC-05 TXD |
| D3 (1k/2k divider) | HC-05 RXD |
| D4, D7 | HC-SR04 Trig, Echo |
| D5, D6 | L298N ENA, ENB |
| D8, D9, D10, D12 | L298N IN1 to IN4 |

## Run it
1. Upload `steer_avoid.ino` with the Arduino IDE.
2. Pair the phone with the HC-05 and open Arduino Bluetooth Control by broxcode.
3. Set the buttons to send F, B, L and R repeatedly while held.

## Known issue
Holding F at an obstacle: the car reverses, then drives forward again and can hit it.

## AI use
ChatGPT generated the code from my prompts; I reviewed and revised it. Claude helped with debugging and drafted this README.

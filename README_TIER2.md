# JTKJ Pico W Morse Communication Project – Tier 2

**AI assistance:** AI was used to help structure, format and write this README based on our project information, data, work, and to help design the state-machine diagram.

**Group members:** Emirhan and Shile

## 1. Project overview

The project uses a Raspberry Pi Pico W with the JTKJ HAT to send and receive Morse symbols. The program is written in C and uses FreeRTOS.

The user sends Morse symbols by tilting the HAT. The symbols are sent to the course Serial Client through USB. Symbols received from the Serial Client are shown on the OLED and played through the buzzer.

The program handles dots (`.`), dashes (`-`) and spaces. It does not translate Morse code into normal letters.

## 2. Sending Morse symbols

Keep the HAT flat after startup until the input is ready.

- Tilt in the positive direction and hold to send a dot (`.`).
- Tilt in the opposite direction and hold to send a dash (`-`).
- Return the HAT to the neutral position before sending the next symbol.
- Press SW1 to finish and send the message.

The program reads the accelerometer values on the X and Y axes and uses the axis with the larger absolute value. A filtered positive value above the threshold produces a dot, while a filtered negative value below the threshold produces a dash. An exponential moving average filter is used to make the readings more stable. The gyroscope values are read by the sensor function but are not used for symbol detection in this version.

The main settings are defined in `src/morse.c`:

| Setting | Value |
|---|---:|
| Sampling period | 20 ms |
| Tilt threshold | ±0.55 g |
| Release threshold | ±0.35 g |
| Neutral range | -0.25 g to +0.25 g |
| New-sample filter weight | 0.35 |
| Gesture hold time | 150 ms |
| Initial neutral time | 250 ms |
| Release neutral time | 120 ms |
| First space timing | 900 ms |
| Second space timing | 2100 ms |

After a symbol is sent, the HAT must return to neutral before another symbol can be detected. The program adds spaces based on the time between symbols. When SW1 is pressed, it adds any remaining spaces needed and ends the message with a line feed (`\n`).

## 3. Receiving Morse symbols

Incoming data is received through USB CDC1 and placed in a FreeRTOS queue. The display task reads the characters from the queue.

- The OLED shows the most recent received Morse symbols, up to 40 characters.
- The buzzer plays a short tone for a dot and a longer tone for a dash.
- A space creates a pause.
- A line feed (`\n`) marks the end of a message and triggers two short confirmation tones.
- Carriage return (`\r`) is ignored.

The received Morse symbols are displayed as symbols; they are not translated into letters.

## 4. FreeRTOS tasks

The program uses five tasks:

| Task | Function |
|---|---|
| `usb_task` | Runs the TinyUSB task. |
| `morse_task` | Reads the IMU, filters the accelerometer value and detects tilting input. |
| `communication_task` | Sends outgoing Morse characters through USB CDC1. |
| `display_task` | Receives incoming characters and updates the OLED. |
| `display_buzzer_task` | Plays sounds for received symbols. |

## 5. State machines

The program has an input state machine and a receive state machine.

### IMU input state machine

```text
INPUT_WAIT_FOR_NEUTRAL
          |
          | neutral for 250 ms
          v
     INPUT_READY
       /      \
 positive      negative
 tilt           tilt
  |              |
  v              v
INPUT_DOT_    INPUT_DASH_
PENDING       PENDING
  |              |
  | held for     | held for
  | 150 ms       | 150 ms
  v              v
 send '.'      send '-'
       \        /
        v      v
  INPUT_WAIT_FOR_RELEASE
          |
          | neutral for 120 ms
          v
     INPUT_READY
```

If the tilt returns below the release threshold before the 150 ms hold time is reached, the pending input is cancelled and the state returns to `INPUT_READY` without sending a symbol. SW1 finishes the current message.

### Receive state machine

```text
RX_IDLE
   |
   | receive a Morse character
   v
RX_RECEIVING <-------- receive another character
   |
   | receive line feed (\n)
   v
RX_COMPLETE
   |
   | receive the next normal character
   v
RX_RECEIVING
```

Carriage return (`\r`) is ignored. The next normal character after a completed message starts the next received message.

## 6. Queues and shared I2C bus

The program uses three FreeRTOS queues:

- `tx_queue` stores outgoing symbols before they are sent.
- `rx_queue` stores characters received from the Serial Client.
- `buzzer_queue` stores sound events for the buzzer task.

The IMU and OLED share the I2C bus. A mutex is used to prevent the tasks from accessing the bus at the same time.

The USB receive callback uses a non-blocking queue operation so it does not wait inside the callback. If the receive queue is full, some incoming characters can be lost.

## 7. USB communication and feedback

The project uses two USB CDC interfaces:

- **CDC0** is used for debugging.
- **CDC1** is used for Morse communication with the course Serial Client.

Outgoing messages use dots, dashes and spaces. A message ends with two spaces followed by a line feed (`\n`). After the message is written to USB, the red LED flashes twice. This indicates that the data was written to USB; it does not confirm that the Serial Client received or decoded it.

## 8. Main areas of work

We worked together on the project, especially during integration, debugging and testing. Our main areas of focus were:

**Shile**
- Mainly worked on `communication.c/.h`, including USB CDC communication and the transmit and receive queues.
- Mainly worked on `display.c/.h`, including OLED updates and buzzer output.

**Emirhan**
- Mainly worked on `morse.c/.h`, including IMU readings, filtering and the input state machine.
- Mainly worked on setting up the FreeRTOS tasks in `main.c`.

**Both members**
- Worked on planning and feature decisions.
- Integrated the modules and fixed issues found during testing.
- Compiled and tested the complete program together.

These are the main areas each member focused on; the project was developed and tested together.

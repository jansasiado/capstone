# Desk Robot — Capstone Plan (MAX78000FTHR)

Dec 2, 2026 · @Ty

## 1. Scope

A finals-week desk buddy that keeps its head on your face and gets mad when you doze off: angry eyes on the OLED, a head shake, and a buzzer that won't stop until you sit up. It is the Edge AI + RTOS capstone, built as a pair in about one week.

| Item | Decision |
| --- | --- |
| Board | MAX78000FTHR, on-board OVM7692 VGA camera |
| Team | Ty + Jansen (pair; contribution statement required) |
| Sensor | On-board camera |
| Actuators / outputs | Pan and tilt servos, 0.9in I2C OLED, buzzer |
| Edge AI | ADI's pre-trained face detector (adapted) + our own trained awake/dozing classifier |
| RTOS | To decide: Zephyr, or FreeRTOS inside ADI's MSDK (camera and CNN code already work there) |
| Time | About one week |
| Privacy | All frames processed on the board; none stored outside data-collection sessions |

Rubric weights to plan around: RTOS 30%, Edge AI 20%, integration 20%, sensor 10%, actuator 10%, documentation 10%.

## 2. Requirements

Targets are starting points; the measured values go in the final report.

| ID | Requirement | Target | Verified by |
| --- | --- | --- | --- |
| R1 | Classify awake vs dozing from the face | ≥ 85% accuracy and F1 on a held-out test set (split by person) | On-board test run |
| R2 | No false alarms for blinks or for looking down at notes | 0 alarms in a scripted 5-min reading/writing session | Scripted test |
| R3 | Alarm when eyes stay closed or the head drops | Alarm after the hold time (start at 3 s) | Scripted test |
| R4 | Keep the face centred while awake | Face centre stays inside the middle third of the frame | Telemetry log |
| R5 | End-to-end processing latency, frame to actuator, excluding the hold time | < 500 ms | GPIO + logic analyser |
| R6 | Servo angles never exceed the software limits | Never | Limit test |

## 3. One-week schedule

The order de-risks the unknowns first: tools and ADI's face demo on day 1, a first trained model by day 3, everything joined by day 4. Days assume the week runs Thu 3 Dec to Wed 9 Dec; shift them if the deadline differs. The split is proposed, and each person reviews the other's work so both can defend the whole system.

| Day | Jansen (firmware) | Ty (data + model) | Done when |
| --- | --- | --- | --- |
| 1 · Thu | Install MSDK; flash ADI's face demo; decide the OS; servo PWM and OLED hello | Install ai8x-training/synthesis; record session 1 (awake incl. reading/writing, dozing) | Face demo runs on the board; first clips recorded |
| 2 · Fri | RTOS skeleton: tasks, queues, CNN mutex; buzzer; PID on a fake target | Face-crop script; sort into awake/dozing; train v1 from the cats-vs-dogs template | v1 model trains; tasks run with dummy data |
| 3 · Sat | Camera windowing: capture the face crop at native resolution; live tracking | Quantize, synthesize, run v1 on the board with saved test images | Head follows a face; classifier gives correct known answers on the board |
| 4 · Sun | Integration: detect → crop → classify → behaviour → eyes, servos, buzzer | Same, plus record session 2 under a night-time desk lamp | End-to-end demo works once |
| 5 · Mon | Tune hold time and thresholds; head-down and dark-room cases | Retrain v2 with session 2; confusion matrix | No false alarm in the reading test |
| 6 · Tue | Timing: task response times, end-to-end latency | Test-set accuracy/F1, latency and footprint on the board | All numbers in the results table; demo video recorded |
| 7 · Wed | Docs, slides, AI disclosure | Docs, slides, contribution statement | Submitted |

## 4. System architecture

Each check is two CNN passes on one chip. ADI's face detector finds the face in a shrunk full frame, and the camera then re-captures just that box at native resolution for our doze classifier.

&#91;embedded content: data flow · camera to servos and eyes, one UART link to the PC\]

The face position keeps the head tracking you; the awake/dozing verdict drives everything else. A 640x480 frame (about 600 KB) won't fit in the chip's 128 KB of RAM, so both passes work on reduced or windowed images: the full frame is shrunk for detection, and only the face window is captured at full pixel density.

## 5. Electrical design

The FTHR carries the camera and its own debugger but no screen, so the external hardware is two servos, the OLED, an active buzzer switched by a small transistor, and a 5 V source from a wall socket or power bank.

**What the FTHR provides** ([Zephyr board page](https://docs.zephyrproject.org/latest/boards/adi/max78000fthr/doc/index.html))

| Block | On the FTHR | Notes for this project |
| --- | --- | --- |
| Camera | VGA CMOS image sensor on the board | Parallel camera interface (PCIF); moves with the board |
| Debug + USB serial | MAX32625 running DAPLink on the USB port | `west flash` / `west debug` over USB with OpenOCD; no separate probe needed |
| Power | MAX20303 PMIC, USB charging, LiPo input | J4 VBUS is 5 V from USB; J4 SYS is the switched battery/USB rail |
| Memory | 1 MB QSPI SRAM, microSD slot | Both on QSPI0 (P0.5–P0.9), the same pins the header SPI uses |
| Other | Mic, audio codec, RGB LEDs, buttons | LEDs and buttons for debug only |
| Not on the board | Screen | 0.9in OLED, see Screen below |

**Screen**

Ty's choice: a 0.9in monochrome OLED module with I2C/SPI interface (typically an SSD1306 controller, 128x32 or 128x64). Run it over I2C on the FTHR's I2C1 pins.

| Aspect | Detail |
| --- | --- |
| Interface | I2C1 on P0.16 (SCL) / P0.17 (SDA); 2 wires + 3V3 + GND |
| Level | Set the I2C1 level shifter to 3.3 V (R15/R20 on the FTHR) if the module runs at 3.3 V |
| Framebuffer | 128x64 x 1 bit = 1 KB, fits easily in RAM; whole-frame redraws are fine |
| Refresh | A full 1 KB frame at 400 kHz I2C takes roughly 25 ms, enough for simple eye animation |
| Driver | SSD1306 driver: built into Zephyr; on FreeRTOS, a small SSD1306 library over the MSDK's I2C driver |
| Why not SPI | SPI mode would share QSPI0 with the microSD and QSPI SRAM and cost 3 extra pins |

Confirm on the module: controller chip, resolution, I2C address, and whether it needs a solder bridge or resistor change to select I2C.

**Power**

- Board: 5 V USB from a wall adapter or power bank.
- Servos: a separate 5 V output, e.g. the second port of a two-port wall adapter or power bank, sized for both servos' stall current. Never feed servos from J4 VBUS, 3V3, or any MCU pin.
- Common ground between the servo supply and a FTHR GND pin.
- Bulk electrolytic capacitor across the servo supply at the servo connector.
- Power banks often switch off below a minimum load; test that yours stays on while the robot idles.

**Servo signal levels**

MAX78000 GPIOs run from VDDIO (1.8 V) or VDDIOH (3.3 V), set pin by pin. Servo signal pins must be set to VDDIOH; confirm the servo reads 3.3 V as high.

**Timing hooks**

Spare GPIOs toggled around capture, inference and servo update, read by a logic analyser.

## 6. Pin map

Only about 17 MCU pins reach the FTHR's two headers (J4, J8), so both servos, the screen and the timing pins have to fit there. Proposed: pan servo on P1.6 (TMR3A), tilt servo on P2.4 (LPTMR0B), and the OLED on I2C1 (P0.16/P0.17), which leaves the QSPI0 pins to the microSD and SRAM. Header pins come from the [Zephyr board page](https://docs.zephyrproject.org/latest/boards/adi/max78000fthr/doc/index.html). Timer functions come from the MAX78000 pin list; they are marked "Verify" until checked against the MAX78000 User Guide.

| Header pin | MCU pin | Functions | Proposed use | Status |
| --- | --- | --- | --- | --- |
| J4-4 | P1.6 | GPIO; TMR3A output | Pan servo PWM | Verify timer function |
| J8-6 | P2.4 | GPIO, AIN4; LPTMR0B output | Tilt servo PWM | Verify LPTMR gives 50 Hz with fine pulse steps |
| J4-11, 12 | P0.16, P0.17 | I2C1 SCL/SDA, behind a 1.8/3.3 V level shifter | OLED screen | Set level via R15/R20 |
| J8-5 | P2.3 | GPIO, AIN3 | Buzzer (through a transistor) | OK |
| J4-9 | P0.19 | GPIO | Timing GPIO 2 | OK |
| J4-10 | P3.1 | GPIO, wakeup; 3.3 V only | Timing GPIO 3, or wake button | OK |
| J8-14, 15 | P2.6, P2.7 | GPIO, LPUART RX/TX | Mode / calibrate buttons | OK |
| J8-7, 8 | P1.1, P1.0 | GPIO, UART2 TX/RX | Spare, or optional VSynC link | Zephyr's RISC-V console uses these if that core is built |
| J4-6, 7 | P0.9, P0.8 | QSPI0 SDIO3/2; TMR0B outputs | Fallback servo PWM | Only if SRAM/SD unused in quad mode. Verify |
| J8-11, 12, 13; J4-8 | P0.7, P0.5, P0.6, P0.11 | QSPI0, shared with microSD and QSPI SRAM | Not used | Free for SD logging later |
| J8-9, 10; J4-5 | MPC1–3 | PMIC GPIOs, set over I2C | Spare | Slow signals only |

Firmware rules: set both servo pins to VDDIOH, and give each servo its own timer. If a second timer output doesn't work out, one timer can generate both pulses from its interrupt; measure the jitter if so. Console and telemetry use the USB serial port from the on-board DAPLink, so no header pins go to it.

## 7. Mechanical design

The FTHR is 0.9in x 2.6in with the camera on the board, so the whole board and the screen can ride on the pan/tilt head. Camera and eyes then point the same way, and the tracker is a true closed loop: PID on the face's offset from frame centre.

| Part | Plan | Check |
| --- | --- | --- |
| Head | FTHR + screen on the tilt bracket | Which face of the board the lens looks out of; mount so lens and screen both face the user |
| Screen mount | Beside or just below the camera on the head front | Mount the OLED just below the lens so eyes and camera line up |
| Pan/tilt bracket | Ready-made bracket for micro servos | Fits the servo model chosen |
| Servos | Micro-size servos are enough for this load | Weigh the head; check torque margin |
| Base | Heavy or clamped, holds supply and capacitor | A fast pan must not tip it |
| Cables | USB to the board and servo leads | Strain relief at the pan axis; leave slack for full travel |

Limits: pan 0–180°, tilt limited in software to what the bracket reaches without hitting the frame; measure both on the built head.

## 8. Edge AI plan

The graded model is our own two-class classifier (awake vs dozing) on the face crop. ADI's face detector is used as a pre-trained, adapted front end.

**Dataset**

- **Source:** self-collected video. Ty, Jansen and 2–3 consenting friends at real desks; the board's own camera if image capture works on day 1, otherwise a phone mounted where the robot will sit (with the test set always from the board).
- **Labels:** each clip is one label. *Awake* includes reading and writing (eyes looking down), typing, looking at the screen, blinking. *Dozing* includes eyes closed upright, head drooping, leaning back asleep.
- **Conditions:** desk lamp at night, ceiling light, glasses on and off.
- **Processing:** frames at 3 per second; a short OpenCV script crops the face; crops sorted into `awake/` and `dozing/` with the person's name in each filename.
- **Split:** by person, e.g. 3 train / 1 validation / 1 test. Never a random split, since neighbouring frames are near-copies.
- **Size:** about 360 crops per person per label from 2 minutes of video; roughly 1,800 per label from 5 people.
- **Optional top-up:** CEW (face images labelled eyes open/closed, non-commercial use) for training variety only, never in the test set.

**Model and optimization**

- Start from ai8x-training's cats-vs-dogs example (already a 2-class image classifier); swap in our data loader.
- Small input (e.g. 64x64) to fit memory and keep latency low; brightness and crop augmentation.
- Quantization-aware training to 8-bit, then ai8x-synthesis to C for the CNN accelerator.
- Face detector: ADI's model as shipped first; adapt it (input size, confidence threshold, or fine-tuning on our frames) if it misses faces under the desk lamp.

**Metrics to report** (measured on the board): accuracy, F1 and confusion matrix on the test set; inference latency for each model; weight, RAM and flash footprint.

## 9. RTOS plan

OS to be decided (Zephyr, or FreeRTOS inside the MSDK). The design below works on either.

| Task | Priority | Trigger | Job |
| --- | --- | --- | --- |
| Capture | Highest | Camera frame-done interrupt | Alternate between the shrunk full frame and the face window |
| Detect | High | Full-frame queue | Face detector → face box to Track and to Capture (sets the window) |
| Classify | High | Crop queue | Doze classifier → label + confidence |
| Track | High, periodic | 50 Hz timer | PID on face position; head-shake pattern on alarm; angle limits |
| Behaviour | Medium | Result queue | State machine below; posts expressions and alarm level |
| Output | Low | Event flags | OLED eyes; buzzer pattern |
| Logger | Lowest | Ring buffer | Telemetry and timing over UART with DMA |

- **Shared CNN accelerator:** Detect and Classify both need it, so it is guarded by a mutex with priority inheritance. This is the project's clearest example of synchronization and of avoiding priority inversion.
- **Communication:** frames and crops pass by pointer through queues, never copied. Behaviour publishes states as event flags. No unprotected shared globals.
- **Timing:** GPIO toggles at each stage, read by a logic analyser.

**Behaviour states**

| State | Enter when | Eyes | Head | Buzzer |
| --- | --- | --- | --- | --- |
| Idle | No face for 10 s and no motion | Sleepy | Centre | Off |
| Watching | Face detected, awake | Normal, following you | Tracking | Off |
| Suspicious | Dozing for under the hold time | Squint | Tracking | Off |
| Mad | Dozing past the hold time, or face lost while motion continues (head down) | Angry | Shakes "no" | Beeps, getting louder |
| Smug | Awake again after Mad | "I'm watching you" | Tracking | Off |
| Too dark | Frame brightness below a threshold | "Turn on a light" | Hold | Off |

## 10. Verification and measurements

Every number in the report is measured on the board; none are estimated.

| What | How | Covers |
| --- | --- | --- |
| Test-set accuracy, F1, confusion matrix | Run the held-out test crops through the classifier on the board | R1 |
| Reading/writing false alarms | Scripted 5-min session of reading and writing, eyes down | R2 |
| Dozing detection | Scripted: eyes closed upright, head droop, head down on desk | R3 |
| Tracking | Log face-centre error while the person shifts left and right | R4 |
| End-to-end latency | GPIO high at frame capture, low at servo/buzzer update; logic analyser | R5 |
| Task response times | GPIO per task; logic analyser | RTOS criterion |
| Inference latency and footprint, both models | Timer around each CNN run; build map file | Edge AI criterion |
| Angle limits | Command beyond the limits at boot and in tracking | R6 |

**Non-ideal cases for the demo** (at least one is required): looking down at notes (should stay calm), a long blink (should stay calm), head down on the desk (alarm without a face), and a dark room (asks for a light).

**Deliverables checklist:** proposal, technical documentation, source repository with README, 3–5 min demo video, presentation and live demo, AI use disclosure, contribution statement.

## 11. Risks

| Risk | Effect | Mitigation |
| --- | --- | --- |
| ai8x tools take a day to install | Training starts late | Install on day 1; Linux or WSL with a GPU if available |
| Camera or CNN code hard to run under Zephyr | Days lost porting | Decide the OS on day 1; FreeRTOS inside the MSDK is the fallback |
| Switching the CNN between two models is slow or fiddly | Low check rate | Copy the structure of ADI's FTHR face-recognition demo; dozing is slow, so a few checks per second is enough |
| Camera windowing doesn't work | Crop too blurry for eyes | Classify the shrunk face crop instead and rely on head droop more than eyes |
| Looking down at notes reads as eyes closed | False alarms | Plenty of reading/writing clips labelled awake; hold time |
| Dim light at night | Noisy frames, missed faces | Night clips in the dataset; "turn on a light" state |
| Servo current spikes reset the board | Random resets | Separate 5 V supply, common ground, bulk capacitor |

## 12. Open decisions

- [ ] RTOS: Zephyr or FreeRTOS (decide day 1)
- [ ] Confirm the deadline and shift the schedule
- [ ] Confirm the split with Jansen
- [ ] Servo model and a 5 V supply for the servos
- [ ] Active buzzer and a small NPN transistor
- [ ] OLED module details: controller, resolution, I2C address
- [ ] MAX78000 User Guide check of the P1.6 and P2.4 timer outputs
- [ ] Logic analyser from the lab
- [ ] Consent from friends who appear in the dataset

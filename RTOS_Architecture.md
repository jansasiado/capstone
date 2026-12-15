# Desk Robot — Recommended RTOS System Architecture (MAX78000FTHR)

Based on the existing bare-metal firmware in `capstone/live/`, the design plan in `Desk Robot — Design Input (MAX78000 EVKIT) (1).md`, and the grading rubric in `capstone.pdf` (RTOS **30%**, Integration **20%**), this document outlines the recommended RTOS system architecture.

---

## 1. RTOS Choice: FreeRTOS on ADI MSDK (over Zephyr)

Use **FreeRTOS inside ADI's MSDK** (`LIB_FREERTOS = 1` in `live/project.mk`).

- **Zero porting risk:** The OV7692 PCIF/DMA camera pipeline, `cnn_1` face detector, and `cnn_doze` classifier already build and run on MSDK. Porting both CNN drivers and camera DMA to Zephyr would burn days for no rubric benefit.
- **Full rubric coverage:** FreeRTOS provides preemptive priority scheduling, mutexes with built-in priority inheritance, queues, mailboxes (`xQueueOverwrite`), event groups, stream buffers, and `vTaskDelayUntil()`.

---

## 2. Key Architectural Constraint from Existing Code

The early design draft assumed recapturing a windowed crop into a second buffer. In the actual working code (`facedetection.c`, `capture.c`, `doze.c`):
- The camera captures **one `224×168` RGB565 frame = 75,264 B (~73.5 KB)** out of the MAX78000's **128 KB SRAM**.
- `doze_classify()` streams `128×128` rows (`crop_row`, 384 B) directly from **that same camera buffer** into CNN FIFO 0.

Because only **one** frame buffer fits in RAM, the RTOS must enforce **strict buffer ownership** (Capture cannot start the next DMA frame until Classify—or Detect on a no-face frame—finishes reading the current buffer) alongside **mutex ownership** of the single CNN accelerator.

---

## 3. Recommended Task Architecture

Priorities follow **Rate Monotonic Scheduling (RMS)**—shortest period and tightest timing deadline gets the highest priority (moving `TrackTask` above the vision tasks compared to the initial draft).

| Task | Priority | Trigger / Period | Stack (est.) | Responsibility |
| :--- | :---: | :--- | :---: | :--- |
| **`TrackTask`** | **4 (Highest)** | Periodic, **50 Hz (20 ms)** via `vTaskDelayUntil` | 1.0 KB | Reads latest target/mode from mailbox; runs pan/tilt PID, head-shake pattern, software angle clamping (R6), updates hardware PWM registers. |
| **`CaptureTask`** | **3** | Event: `xFrameFreeSem` → Camera DMA ISR notify | 1.0 KB | Triggers `camera_start_capture_image()`, sleeps until DMA ISR wakes it, checks average frame brightness ("Too dark"), sends frame pointer to `DetectTask`. |
| **`DetectTask`** | **2** | Event: `q_frame_ready` | 2.5 KB | Acquires `xCnnMutex`, loads/runs `cnn_1`, sleeps on `xCnnDoneSem`, runs post-processing. Immediately pushes face box to `TrackTask` mailbox; if face found, forwards `(raw, box)` to `ClassifyTask`, else releases `xFrameFreeSem` and notifies `BehaviourTask`. |
| **`ClassifyTask`** | **2** | Event: `q_crop_job` | 2.5 KB | Acquires `xCnnMutex`, loads `cnn_doze`, streams `crop_row()` into FIFO 0, sleeps on `xCnnDoneSem`, computes softmax, releases `xFrameFreeSem`, posts result to `BehaviourTask`. |
| **`BehaviourTask`** | **2** | Event: `q_vision_result` (100 ms timeout) | 1.5 KB | Runs the 6-state FSM (`Idle`, `Watching`, `Suspicious`, `Mad`, `Smug`, `TooDark`), tracks hold/idle timers, updates `TrackTask` mode and `OutputTask` event flags. |
| **`OutputTask`** | **1 (Low)** | Event: `xOutputEvents` / 20 Hz anim tick | 1.5 KB | Exclusively owns I2C1 (SSD1306 OLED ~25 ms full redraw) and buzzer GPIO pattern. Low priority ensures slow I2C never blocks 50 Hz servos or camera/CNN. |
| **`LoggerTask`** | **0 (Lowest)** | Event: `xLogStreamBuf` | 1.5 KB | Drains formatted telemetry & timing records to UART (non-blocking / DMA). Keeps `printf()` out of real-time tasks. |

> **Why keep `DetectTask` and `ClassifyTask` separate?**
> 1. **Lower tracking latency:** `TrackTask` gets the new face bounding box as soon as `cnn_1` finishes, without waiting for `cnn_doze` to load weights and run.
> 2. **Strong rubric demonstration:** Two tasks contending for the single CNN accelerator via a priority-inheriting mutex (`xCnnMutex`) cleanly demonstrates synchronization and priority-inversion protection.

---

## 4. Data Flow & Synchronization Diagram

```mermaid
flowchart LR
    CAM_ISR["Camera DMA ISR"] -- "vTaskNotifyGiveFromISR" --> CAP["CaptureTask (P3)"]
    CNN_ISR["CNN_IRQHandler"] -- "xSemaphoreGiveFromISR<br/>(xCnnDoneSem)" --> DET["DetectTask (P2)"]
    CNN_ISR -- "xCnnDoneSem" --> CLS["ClassifyTask (P2)"]

    CAP -- "q_frame_ready<br/>(raw_ptr, luma)" --> DET
    DET -- "q_crop_job<br/>(raw_ptr, box)" --> CLS
    CLS -- "xFrameFreeSem<br/>(buffer returned)" --> CAP
    DET -. "xFrameFreeSem<br/>(if no face)" .-> CAP

    DET -- "xQueueOverwrite<br/>(q_face_box)" --> TRK["TrackTask (P4, 50 Hz)"]
    CLS -- "q_vision_result<br/>(face, permille)" --> BEH["BehaviourTask (P2)"]
    DET -. "q_vision_result<br/>(no face / dark)" .-> BEH

    BEH -- "xQueueOverwrite<br/>(q_track_mode)" --> TRK
    BEH -- "xOutputEvents<br/>(EventGroup)" --> OUT["OutputTask (P1)"]
    BEH -. "xLogStreamBuf" .-> LOG["LoggerTask (P0)"]

    DET <--> CNN_MTX(("xCnnMutex<br/>Priority Inheritance"))
    CLS <--> CNN_MTX
```

---

## 5. Concurrency & Safety Guarantees (for Panel Defense)

- **No unprotected globals:** Replace `face_detected`, `box[4]`, and static `bx/by/bw/bh` in `main.c` and `capture.c` with structs passed by value through queues (frame pixels pass by pointer, never copied).
- **Race-condition prevention:**
  - Single camera buffer is guarded by the binary token `xFrameFreeSem` (init = 1): `CaptureTask` takes it before starting DMA; `ClassifyTask` (or `DetectTask` when no face is found) gives it back after reading the last pixel.
  - Hardware peripherals have single-task ownership (`TrackTask` → PWM timers, `OutputTask` → I2C1 + buzzer, `LoggerTask` → UART), eliminating bus locks.
- **Priority-inversion prevention:** `xCnnMutex` is created with `xSemaphoreCreateMutex()`, enabling FreeRTOS priority inheritance. Slow peripherals (25 ms OLED I2C, UART) live in low-priority tasks and never hold resources needed by higher-priority tasks.
- **Deadlock prevention:** No task ever holds more than one mutex at a time. `xCnnMutex` is acquired immediately before `cnn_enable()` and released immediately after `cnn_disable()`—never held across a blocking queue send.

---

## 6. SRAM Budget Sanity Check (128 KB Total)

| Allocation | Size |
| :--- | :---: |
| Camera RGB565 frame buffer (`224×168×2`) | ~73.5 KB |
| Static buffers (post-process priors/boxes, 1 KB OLED FB, 384 B crop row, log buffer) | ~14 KB |
| FreeRTOS task stacks (7 tasks above) | ~11.5 KB |
| FreeRTOS TCBs, queues, semaphores, Idle/Timer stacks | ~5 KB |
| **Total** | **~104 KB / 128 KB (~24 KB headroom)** |

*Tip:* Disable `LIB_SDHC = 1` in `live/project.mk` for the live robot firmware if SD logging is not needed during live inference—that reclaims extra SRAM and flash.

---

## 7. Critical Code Changes When Porting `capstone/live/` to FreeRTOS

1. **Remove bare-metal sleep/WFI loops:**
   - In `src/facedetection.c`, replace `MXC_LP_EnterSleepMode()` with `ulTaskNotifyTake()` woken from the camera DMA ISR.
   - In `src/facedetection.c` and `src/doze.c`, replace `while (cnn_time == 0) __WFI();` with `xSemaphoreTake(xCnnDoneSem, ...)` given from `CNN_IRQHandler` via `xSemaphoreGiveFromISR()`. This lets `TrackTask` and `OutputTask` run **concurrently** while the CNN hardware computes.
2. **Set NVIC interrupt priorities correctly:** Any ISR calling FreeRTOS `...FromISR()` APIs (Camera DMA ISR, `CNN_IRQHandler`) must have an NVIC priority numerically `>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (e.g., priority 5 if max syscall is 5).
3. **Enable debug guards in `FreeRTOSConfig.h`:** Turn on `configCHECK_FOR_STACK_OVERFLOW 2`, `configUSE_MALLOC_FAILED_HOOK 1`, and `INCLUDE_uxTaskGetStackHighWaterMark 1` to measure and report actual stack usage in documentation.
4. **Instrument GPIO timing pins:** Toggle spare GPIOs (`P0.19`, `P3.1`, etc.) at `CaptureTask` frame-done, `DetectTask` done, `ClassifyTask` done, and `TrackTask` / `OutputTask` update to capture exact task response times and end-to-end latency (< 500 ms target) on the logic analyzer.

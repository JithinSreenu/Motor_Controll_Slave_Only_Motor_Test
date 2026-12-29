# Motor controll — Bidirectional H-Bridge Test Firmwares

Created specifically to isolate why the motors only spun in one direction on the main firmware (**even without SIN/COS sensors**).

## Why the Main Firmware Spun Only One Way Without SIN/COS
1. We checked `motor_driver.c`, `tim.c`, and `SlaveCard.pdf` (Pages 1 & 3): **the firmware PWM logic and pinout (`PC6=M1_IN1`, `PC7=M1_IN2`, `PC8=M2_IN1`, `PC9=M2_IN2`, `TIM3 AF2`, `DRV8411A U502`) are correct.**
2. **Root cause in normal UI mode:** `STANCE (35%)`, `SWING (0%)`, and the target sliders (`0..100%`) all feed into closed-loop `PID_Compute(target, spool_angle)`. With no SIN/COS sensor attached, `spool_angle` stays pinned near `0%` or `100%`, so `error = target - spool` **never flips sign**, driving the DRV8411A continuously in **one direction**.
3. These **open-loop** test firmwares remove PID, sensors, and Master complexity completely so you can verify **both FWD and REV** directly on the hardware in 30 seconds.

---

## Folder Contents

| Folder | Target MCU | Purpose |
|---|---|---|
| `Slave_Only_Motor_Test/` | **EM04 DMC** (`STM32U585ZIT6Q`) | Standalone auto FWD/STOP/REV test + UART4 CLI (no Master needed!) |
| `Master_Plus_Slave_Motor_Test/DMC_Receiver/` | **EM04 DMC** (`STM32U585ZIT6Q`) | Open-loop bidirectional receiver on `USART1` (`PB6/PG10`), 500 ms watchdog |
| `Master_Plus_Slave_Motor_Test/Master_Sender_BU585/` | **B-U585I-IOT02A** | Sends signed `FWD/STOP/REV` commands over `USART3` (`CN13 D1/D0`) + PC CLI |

Built `.elf`, `.bin`, and `.hex` binaries are placed inside each project's `build/` folder.

---

## Test 1 — `Slave_Only_Motor_Test` (Start Here!)

1. Flash `Slave_Only_Motor_Test/build/Slave_Only_Motor_Test.hex` (or `.elf`) to the **EM04 DMC**.
2. Power the motor rail (`SYS.LIVE`) and open the DMC VCP COM port at **115200 8N1** (`UART4`, `PC10/PC11`).
3. **No PC needed:** 2 seconds after boot it automatically cycles:
   `M1_FWD (+50%)` → `COAST` → `M1_REV (-50%)` → `COAST` → `M2_FWD` → `COAST` → `M2_REV` → `COAST` → `BOTH_FWD` → `COAST` → `BOTH_REV` → `COAST`.
4. Optional CLI commands:
   - `F1 50` / `R1 50` — Motor 1 Forward / Reverse 50%
   - `F2 50` / `R2 50` — Motor 2 Forward / Reverse 50%
   - `B 50` / `B -50` — Both Forward / Reverse
   - `S` — Stop (Hi-Z coast) | `A` — Resume Auto | `C` — Clear nFAULT | `P` — Status

### 10-Second Hardware Check (If Motor Still Runs Only One Way!)
Use a multimeter or oscilloscope while sending `F1 50` then `R1 50`:
- **PC6 (`M1_IN1`) & PC7 (`M1_IN2`):**
  - On `F1 50`: PC6 ≈ **1.65 V avg** (40 kHz 50% PWM), PC7 ≈ **0 V**
  - On `R1 50`: PC6 ≈ **0 V**, PC7 ≈ **1.65 V avg**
- **If PC6/PC7 toggle cleanly** → MCU firmware is 100% healthy! Check 0 Ω resistors `R229–R232` (SlaveCard.pdf p. 1) and `DRV8411A` outputs `TP502/TP505/TP507` (`M1_OUT_H/L`).
  - On `F1 50`: `M1_OUT_H > M1_OUT_L`
  - On `R1 50`: `M1_OUT_L > M1_OUT_H`
- **If PC6/PC7 flip but `OUT_H/OUT_L` don't** → suspect damaged `U502 DRV8411A`, unsoldered `R229–R232`, or short on `OUT_H/L`.

---

## Test 2 — `Master_Plus_Slave_Motor_Test`

### Wiring (`B-U585I-IOT02A` ↔ `EM04 DMC`)
| B-U585I-IOT02A | Wire | EM04 DMC |
|---|---|---|
| **CN13 D1** (`PD8`, `USART3_TX`) | ────▶ | **TP305** (`PG10`, `USART1_RX`) |
| **CN13 D0** (`PD9`, `USART3_RX`) | ◀──── | **TP304** (`PB6`, `USART1_TX`) |
| **GND** | ──── | **TP303** (`GND`) |

1. Flash `DMC_Receiver/build/DMC_Receiver.hex` to **EM04 DMC**.
2. Flash `Master_Sender_BU585/build/Master_Sender_BU585.hex` to **B-U585I-IOT02A**.
3. Open **B-U585I-IOT02A ST-Link COM** at **115200 8N1**:
   - Auto-cycles `FWD +50%` (GREEN LED ON) → `STOP` → `REV -50%` (RED LED ON) → `STOP` every 2 s.
   - Commands: `F`, `R`, `S`, `A`, `M1 -60`, `M2 40`, `B -50`.
   - You will see `[DMC] link=1 pkts=... M1=+50% M2=+50% nFLT=OK` echoed back live!
   - Unplugging TX immediately stops both motors within **500 ms** (`link=0`).

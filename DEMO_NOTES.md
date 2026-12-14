# Spider demo — parts 2 to 5 (sonar)

Part 1 (walking) is done. These notes cover what to say and show for parts 2–5.
The numbers come from the Lab 3 sonar project (`sonar.bdf`) and the spider code on
this branch.

| Part | Board | What runs |
|---|---|---|
| 2 Sensor signal | breadboard + scope | HC-SR04 driven by the FPGA trigger |
| 3 FPGA sensor circuit | DE1-SoC | Lab 3 `sonar` project (`fpga/sonar_de1/`), range on HEX0–2 |
| 4 Memory mapping + C++ | DE1-SoC or DE10 | `RangeTest.cpp` (`make rangetest`) |
| 5 Integration | DE10 (spider) | `spider` program, commands `f b l r` / `w` / `a` / `c` |

---

## Part 2 — Sensor signal on the breadboard

**Circuit**

| HC-SR04 pin | Connects to | Notes |
|---|---|---|
| Vcc | +3.3 V (DE10 GPIO_0 pin 29) | Spider handout uses 3.3 V. Lab 3 on the DE1 used the same pins. |
| Trig | FPGA output (DE10 GPIO_0[0], pin 1) | The FPGA drives this pulse |
| Echo | FPGA input (DE10 GPIO_0[2], pin 3) | High for as long as the sound takes to come back |
| GND | GND (pin 12) | Scope ground goes here too |

If a module only works at 5 V, its Echo output is 5 V: put a resistor divider
(for example 1 kΩ / 2 kΩ) on Echo before the FPGA pin. The FPGA I/O is 3.3 V LVTTL.

**How the sensor works (say this):**
1. A HIGH pulse of at least 10 µs on **Trig** starts a measurement.
2. The module sends eight 40 kHz ultrasonic cycles, then raises **Echo**.
3. Echo drops when the reflection comes back. The width of the Echo pulse is the
   round-trip time of the sound.
4. distance = (echo width × 343 m/s) / 2 → **58.3 µs per cm**.

**What the scope shows** (CH1 = Trig, CH2 = Echo, trigger the scope on CH1 rising):

| Signal | Expected |
|---|---|
| Trig | 1 ms HIGH pulse, every **100 ms** (10 Hz) |
| Echo, object at 10 cm | ≈ 0.58 ms wide |
| Echo, object at 20 cm | ≈ 1.17 ms wide |
| Echo, object at 50 cm | ≈ 2.9 ms wide |
| Echo, nothing in range | Long timeout pulse, tens of ms (depends on the module) |

Demo: move a book toward and away from the sensor. The Echo pulse grows and shrinks.
Use the cursors to measure one width and convert it out loud: width ÷ 58.3 µs = cm.

---

## Part 3 — FPGA sensor circuit (DE1-SoC, Lab 3 project)

Clock: 50 MHz, so 1 clock = 20 ns.

| Block | Megafunction / setting | Job |
|---|---|---|
| `trig_counter` | LPM_COUNTER, 27-bit, **modulus 5,000,000** | Counts 0 … 4,999,999 and wraps: one period = 5,000,000 × 20 ns = **100 ms** |
| `trig_compare` | LPM_COMPARE, `count < 50,000` | Output HIGH for the first 50,000 clocks = **1 ms** → this is **Trig** (≥ 10 µs required) |
| `echo_counter` | LPM_COUNTER, 32-bit; `cnt_en` = Echo, `sclr` = Trig | Cleared by every trigger pulse, then counts clocks while Echo is HIGH = echo width in 20 ns units |
| `conversion` | LPM_CONSTANT = **2915** | Clocks per cm: 58.3 µs ÷ 20 ns = 2915 |
| `time_cm` | LPM_DIVIDE, 32 / 12 bit | `count ÷ 2915` = **range in cm** |
| `display_8bits` | (DE1 only) | Range on HEX2–HEX0 |

Worked example: an object at 30 cm → Echo ≈ 1.75 ms → 87,450 clocks → ÷ 2915 = 30.

Demo: put the book at a measured distance (a ruler) and read the 7-segment display.

---

## Part 4 — Memory mapping and C++ (`RangeTest.cpp`)

**FPGA side (Platform Designer)**
- The sonar's 32-bit range output goes to a **PIO**, `pio_range`, at base address
  **0x180**, with its `s1` slave port on `h2f_lw_axi_master`.
- ⚠ **Set the PIO direction to Input.** The handout says OUTPUT, but the sonar drives
  the wire and the HPS reads it. An Output PIO would also drive `pio_range`, and the
  C++ would read back the PIO's own output register instead of the sonar.
- 7-segment blocks are removed. The top file connects the sonar to the PIO:
  `.pio_range_external_connection_export(pio_range)`.

**Software side — how the address is built (say this):**
1. `open("/dev/mem")` gives access to physical memory (needs `sudo`).
2. `mmap(…, LW_BRIDGE_SPAN = 64 MB, …, LW_BRIDGE_BASE = 0xFC000000)` returns `pBase`,
   a virtual pointer to that window.
3. The lightweight HPS-to-FPGA bridge is at physical 0xFF200000, which is
   `0xFF200000 − 0xFC000000 = 0x03200000` into the window.
4. The PIO register is at `pBase + 0x03200000 + 0x180`. The code computes
   `(LW_FPGASLVS_OFST + ofst) & LW_REGS_MASK`, which gives the same number.
5. It reads through a `volatile unsigned int *` so the compiler does a real bus read
   every time.

`int ReadRange(char *pBase)` is the handout's function; `ReadRangeBack` reads the
second sonar at 0x1A0.

**Run**
```bash
make rangetest
```
```bash
sudo ./rangetest
```
`r` prints both ranges, `c` prints 5 seconds of readings (good for moving a book in
and out), `s` exits.

**What raw readings look like.** The Lab 3 circuit has no output latch, so a single
read can show:
- **0**: the read landed inside the 1 ms trigger pulse (the trigger clears the counter).
- **a smaller number than the true range**: the read landed while Echo was still high
  and the counter was still climbing.

This is why `rangetest` shows the occasional low value. The spider code filters it
(part 5).

**If part 4 runs on the DE1-SoC:** the bridge addresses are the same on both Cyclone V
boards. Only `PIO_RANGE_OFST` must match the base address you gave the PIO in the DE1
Platform Designer system.

---

## Part 5 — Integration on the spider (DE10)

### Hardware

Two HC-SR04s are mounted back to back on a 28BYJ-48 stepper (ULN2003 driver) on top of
the spider. Wiring (also in `SonarHead.h`):

| Part | Signal | GPIO_0 | Pin | FPGA |
|---|---|---|---|---|
| Front sonar | trig / echo | D0 / D2 | 1 / 3 | `sonar` #1 → `pio_range` 0x180 (Input, 32-bit) |
| Back sonar | trig / echo | D4 / D6 | 5 / 7 | `sonar` #2 → `pio_range_back` 0x1A0 (Input, 32-bit) |
| ULN2003 | IN1–IN4 | D1, D3, D5, D7 | 2, 4, 6, 8 | `pio_stepper` 0x1C0 (Output, 4-bit) |
| Sonar Vcc | | | 29 | 3.3 V |
| ULN2003 + | | | 11 | 5 V (motor supply) |
| GND | | | 12 | |

**Top-file additions** (already applied in `fpga/spider_fpga/DE10_NANO_SPIDER.v`; the Platform Designer steps are in `fpga/README.md`). Next to the existing `wire [31:0] pio_range;`:

```verilog
wire [31:0] pio_range_back;
wire [3:0]  pio_stepper;
```

In the `soc_system u0 (...)` port list, next to `pio_range_external_connection_export`
(the exact port names are in the generated `soc_system/soc_system.v`; check them there):

```verilog
    .pio_range_back_external_connection_export ( pio_range_back ),
    .pio_stepper_external_connection_export    ( pio_stepper    ),
```

After the existing `sonar range(...)` instance:

```verilog
sonar range_back(
	.clk_50mhz(FPGA_CLK1_50),
	.trigger(GPIO_0[4]),
	.echo(GPIO_0[6]),
	.range(pio_range_back)
);

assign GPIO_0[1] = pio_stepper[0];   // ULN2003 IN1
assign GPIO_0[3] = pio_stepper[1];   // IN2
assign GPIO_0[5] = pio_stepper[2];   // IN3
assign GPIO_0[7] = pio_stepper[3];   // IN4
```

Then: compile → `quartus_cpf -c DE10_NANO_SPIDER.sof soc_system.rbf -o bitstream_compression=on`
→ replace `soc_system.rbf` on the microSD (keep the original as `soc_system.orig`).

**Optional FPGA fix for partial readings.** Add a register that copies the range only
when Echo falls, so the PIO always holds the last finished measurement:

```verilog
module range_latch(input clk, input echo, input [31:0] d, output reg [31:0] q);
	reg [1:0] sync;              // 2-flop synchronizer: echo is asynchronous
	reg       echo_d;
	always @(posedge clk) begin
		sync   <= {sync[0], echo};
		echo_d <= sync[1];
		if (echo_d & ~sync[1])   // falling edge of echo: measurement finished
			q <= d;
	end
endmodule
```

Not required: `Sonar::ReadCm()` already handles it in software.

### Software (this branch, `make` → `sudo ./spider`)

| File | Role |
|---|---|
| `Sonar.h/.cpp` | One sonar = one PIO read. `ReadCm()` samples 5 times over one 100 ms period and keeps the **largest** value. The raw register only under-reads (0 or partial), so the largest is the finished measurement. Below 2 cm counts as "no reading"; above 400 cm clamps to 400 (no echo = open space). |
| `Stepper.h/.cpp` | Writes the 8-entry half-step pattern to `pio_stepper`, 2 ms per half-step, 4096 half-steps per turn. The start-up position is home (0°). |
| `SonarHead.h/.cpp` | Both sonars + stepper. `Scan()` turns the head 0→165° in 15° slots; the front sonar fills 0–165°, the back sonar 180–345°, giving 24 ranges around the robot without wrapping the wires. |
| `Main.cpp` | Menu and the sensor behaviors below. All PIOs share **one** memory map (`MMap`), because every slave sits on the same lightweight bridge. |

**Sensor behaviors to explain** (`OBSTACLE_CM = 20`):

1. **Range before every command.** Front and back ranges print above each prompt.
2. **Forward is blocked inside 20 cm** (handout example 1). `f`, and each forward step
   in `p` (square), calls `frontBlocked()` first. It prints
   `WARNING: obstacle N cm ahead, not stepping forward` and does not move.
3. **`w` = wander** (handout example 2). Walks forward step by step until **KEY0**.
   Before each step it reads the front sonar. Under 20 cm:
   - stop (stand),
   - back up 2 steps, unless the **back** sonar sees something within 20 cm,
   - scan 360°, ignore the blocked ±45° in front, pick the most open 3-slot window,
   - turn toward it, then keep walking.
   KEY0 is read from the button PIO's edge-capture register, so a short press during a
   step is not missed. It also stops after 100 steps as a safety limit.
4. **`a` = avoid / `c` = scan.** One scan, then turn to the most open direction or just
   print all 24 ranges.
5. **Turns are measured with the sonar** (no gyro). After `Rotate()`, `turnTo()` scans
   again and finds how many 15° slots the surroundings shifted (`scanShift`), then
   corrects up to 3 times.

### Demo script
1. Rotate the head by hand so the front sonar faces the spider's front (this is home), then run `sudo ./spider`.
2. Hold a book 10 cm in front → press `f` → warning, no step. Move it to 40 cm → `f` walks.
3. Press `c` → the 24-direction table; point out the book's slot.
4. Put the spider facing a wall about 60 cm away → `w` → it walks, stops near 20 cm,
   backs up, scans, turns, keeps going. Press KEY0 to end. Then `s`.

### Before the demo — check on the robot
- `DEG_PER_TURN_STEP` in `Movement.h` is still a placeholder (15°). Turn N steps, measure
  the angle, divide, and enter it. `turnTo()` corrects with scans, but a good value
  saves scan time.
- If a positive stepper move turns the head counter-clockwise, set `STEPPER_DIRECTION = -1`
  in `Stepper.h`.
- Confirm the PIO base addresses (0x180, 0x1A0, 0x1C0) match your Platform Designer
  system. Reading an address with nothing behind it can hang the board.

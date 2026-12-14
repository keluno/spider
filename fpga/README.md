# FPGA projects

Quartus 18.1 Lite. Source files only: build output (`db/`, `output_files/`, `.sof`,
`.rbf`) and Platform Designer's generated `soc_system/` folder are not in git, and
Quartus recreates them.

| Folder | Board | Demo part |
|---|---|---|
| `sonar_de1/` | DE1-SoC (5CSEMA5F31C6) | 2 and 3: Lab 3 sonar, range on HEX2–HEX0 |
| `spider_fpga/` | DE10-Nano (5CSEBA6U23I7) | 5: 18 servo PWMs + 2 sonars + stepper |

## `sonar_de1/` — parts 2 and 3

Your Lab 3 project as it was. Open `sonar.qpf`, compile, program the DE1 with the
Programmer. Trigger, echo, and the `trig_scope` / `echo_scope` copies are on the pins in
`sonar.qsf`.

## `spider_fpga/` — part 5

Already done in this folder:
- `sonar.v`: the Lab 3 circuit as a module (`clk_50mhz`, `trigger`, `echo`,
  `range[31:0]`), without the 7-segment blocks. It uses the same five megafunctions,
  copied in next to it and listed in `DE10_NANO_SPIDER.qsf`.
- `DE10_NANO_SPIDER.v`: front sonar on GPIO_0 D0/D2 (provided by the course), plus a
  back sonar on D4/D6 and the stepper on D1/D3/D5/D7.

**Still to do in Platform Designer** (open `soc_system.qsys`). Add three PIOs from
*Processors and Peripherals → Peripherals → PIO (Parallel I/O)*:

| Name | Width | Direction | Base address |
|---|---|---|---|
| `pio_range` | 32 | **Input** | 0x0000_0180 |
| `pio_range_back` | 32 | **Input** | 0x0000_01A0 |
| `pio_stepper` | 4 | **Output** | 0x0000_01C0 |

For each one:
1. Connect `clk` and `reset` to the same clock and reset as the other PIOs.
2. Connect `s1` to `hps_0.h2f_lw_axi_master`.
3. Export `external_connection`, using the default name (for example
   `pio_range_external_connection`).

The range PIOs must be **Input**. The handout says OUTPUT, but the sonar drives the
wire and the processor reads it.

Then **Generate HDL** (Verilog). Check that the export names in
`soc_system/synthesis/soc_system.v` match the three `..._external_connection_export`
ports in `DE10_NANO_SPIDER.v`.

If you already built this system in Platform Designer, use your own `soc_system.qsys`
in place of this one. It only needs the three PIOs above at those addresses.

**Build and install**
1. Compile → `output_files/DE10_NANO_SPIDER.sof`.
2. Convert it with `sof_to_rbf/sof_to_rbf.bat`, or run:
   `quartus_cpf -c DE10_NANO_SPIDER.sof soc_system.rbf -o bitstream_compression=on`
3. Spider powered off → microSD into the PC → keep the old file as `soc_system.orig` →
   copy in the new `soc_system.rbf`.
4. Boot. The trigger and echo pulses should appear on the scope, and `sudo ./rangetest`
   should print ranges.

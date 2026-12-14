// sonar.v - Lab 3 sonar circuit for the spider's DE10 (Spider Sonar handout v1.1)
//
// Same blocks and wiring as fpga/sonar_de1/sonar.bdf, minus display_8bits and the
// trig_scope/echo_scope outputs (probe trigger/echo on the sonar's breadboard).
//
//   trig_counter  27-bit, modulus 5,000,000  -> wraps every 100 ms at 50 MHz
//   trig_compare  count < 50,000             -> trigger HIGH for 1 ms of each 100 ms
//   echo_counter  32-bit, sclr = trigger, cnt_en = echo
//                 -> cleared by each trigger, then counts 20 ns clocks while echo is HIGH
//   conversion    constant 2915              -> clocks per cm (58.3 us / 20 ns)
//   time_cm       count / 2915               -> range in cm
//
// range is not latched: it reads 0 during the trigger and climbs while echo is
// HIGH. Sonar::ReadCm() in the C++ samples a full 100 ms period to get the
// finished value.

module sonar(
	input  wire        clk_50mhz,
	output wire        trigger,
	input  wire        echo,
	output wire [31:0] range
);

	wire [26:0] trig_count;
	wire [31:0] echo_count;
	wire [11:0] clocks_per_cm;
	wire [11:0] remain_unused;

	trig_counter u_trig_counter(
		.clock (clk_50mhz),
		.q     (trig_count)
	);

	trig_compare u_trig_compare(
		.dataa (trig_count),
		.alb   (trigger)
	);

	echo_counter u_echo_counter(
		.clock  (clk_50mhz),
		.cnt_en (echo),
		.sclr   (trigger),
		.q      (echo_count)
	);

	conversion u_conversion(
		.result (clocks_per_cm)
	);

	time_cm u_time_cm(
		.denom    (clocks_per_cm),
		.numer    (echo_count),
		.quotient (range),
		.remain   (remain_unused)
	);

endmodule

# First tests on hardware

The driver and the firmware were written and tested without a UWB module. The
tests used a software module (`fake_dwm3000`) and a simulated radio
(`firmware/uwb-twr/tests/sim.rs`). The firmware compiles for the ESP32, but it
has not run on a board. Do these checks in sequence with the first two modules.

1. **Status.** Flash one module and open its port with the driver
   (`config/follower.yaml`, one port). The diagnostics must show the address of
   the module and "ok". "the module reports a radio failure" shows that the
   set-up of the DW3000 failed: examine the SPI pins and the reset pin
   (`docs/hardware.md`).
2. **One exchange.** Flash a second module with a different address. Run the
   driver with `double_sided: false`. `failed: no_response` shows that the
   responder does not answer or that the initiator does not hear it.
3. **Reply delay.** Look at `failed: tx_late` and `failed: no_report` with
   `double_sided: true`. If they occur, a module cannot prepare its answer in
   `REPLY_DELAY_US` (3 ms, `firmware/uwb-node/src/main.rs`). Increase the value
   on all modules, or increase `SPI_RUN_MHZ`.
4. **Sign of the clock offset.** Record `uwb/range_detail` in double-sided mode
   with the modules at a fixed distance. Calculate the single-sided range from
   `round1`, `reply1` and `clock_offset_ppm` (`single_sided_tof` in
   `firmware/uwb-twr/src/twr.rs`) and compare it with `raw_range`. If the two
   differ by metres and the difference changes its sign with the sign of
   `clock_offset_ppm`, the sign of the clock offset in the firmware is
   incorrect. Double-sided ranges do not use the clock offset.
5. **Range offsets.** Put two modules at known distances (for example 1 m to
   10 m, line of sight) and compare. Set `modules.range_offsets` so that the
   mean error is zero. With more than two modules, solve for one offset for
   each module from all pairs.
6. **Receive power.** `rx_power` and `first_path_power` use the equations of
   the DW3000 user manual with constants that were not confirmed. Examine
   them against the distance before you use them.
7. **Time of a range.** Examine `device_time` in `uwb/range_detail` (true after
   the first second) and the difference between `receive_stamp` and
   `header.stamp` (the exchange and the serial transfer, some milliseconds).
8. **Interference.** The thesis reports that the module must be a minimum of
   20 cm from the GNSS unit.

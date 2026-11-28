# One ranging exchange between two UWB modules, with the data that the
# calibration and the diagnosis of the link use.

std_msgs/Header header                 # Measurement time (see device_time).
builtin_interfaces/Time receive_stamp  # Host time at the arrival of the report.
bool device_time   # True: the measurement time comes from the module clock.

uint32 request_id
uint16 initiator_address   # Address of the module that started the exchange.
uint16 responder_address
uint8 initiator   # Vehicle id of the initiator module.
uint8 peer        # Vehicle id of the responder module.
uint8 tag_i       # Tag index of the initiator module on its vehicle.
uint8 tag_j       # Tag index of the responder module on its vehicle.

bool double_sided     # True: double-sided two-way ranging; false: single-sided.
float64 raw_range     # Distance that the module reported [m].
float64 range         # raw_range minus the range offsets of the two modules [m].

# Intervals of the exchange [DW3000 time units, 1 / (128 * 499.2e6) s].
uint32 round1   # Initiator: poll sent to response received.
uint32 reply1   # Responder: poll received to response sent.
uint32 round2   # Responder: response sent to final received (double-sided only).
uint32 reply2   # Initiator: response received to final sent (double-sided only).
float64 clock_offset_ppm   # Clock offset of the responder that the radio measured.

# Estimates from the receiver diagnostics, without the gain correction of the
# radio [dBm]. NaN if the module gave no diagnostics.
float32 rx_power
float32 first_path_power

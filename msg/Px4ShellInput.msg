# Companion -> NSH terminal over uXRCE-DDS (px4_shell_bridge).
# Published on /fmu/in/px4_shell_input.
# Every input is answered by exactly one px4_shell_output message.

uint64 timestamp        # time since system start (microseconds)

uint32 session_id       # chosen by the companion at OP_OPEN, non-zero
uint8 operation         # OP_* below
uint32 seq              # OP_OPEN: initial seq; OP_WRITE: previous seq + 1 (repeat = retransmit,
                        # the bytes are not written twice)
uint32 out_ack          # highest out_seq received by the companion (0 = none yet)
uint8 len               # valid bytes in data (OP_WRITE)
uint8[200] data         # stdin bytes (OP_WRITE), e.g. a command line ending in LF, or byte 3 for Ctrl-C

uint8 OP_OPEN = 0
uint8 OP_WRITE = 1
uint8 OP_POLL = 2       # only ack output / fetch more output
uint8 OP_CLOSE = 3

# NSH terminal -> companion over uXRCE-DDS (px4_shell_bridge).
# Published on /fmu/out/px4_shell_output.

uint64 timestamp        # time since system start (microseconds)

uint32 session_id       # echoed
uint8 operation         # echoed input operation
uint8 status            # STATUS_* below
uint32 ack_seq          # last input seq accepted (written to stdin)
uint32 out_seq          # sequence number of this output chunk (0 = no data in this message);
                        # the same chunk is resent until out_ack >= out_seq
uint8 flags             # FLAG_* below
uint8 len               # valid bytes in data
uint8[200] data         # stdout bytes

uint8 STATUS_OK = 0
uint8 STATUS_BUSY = 1           # another session is active
uint8 STATUS_NO_SESSION = 2     # unknown / expired session, send OP_OPEN
uint8 STATUS_BAD_SEQ = 3        # seq gap, data not written; resend from ack_seq + 1
uint8 STATUS_INPUT_OVERFLOW = 4 # stdin pipe full, data not written; retry later
uint8 STATUS_CLOSED = 5         # session closed (OP_CLOSE, timeout or shell exited)
uint8 STATUS_ERROR = 6

uint8 FLAG_MORE = 1             # more output is buffered, poll again

# Request to log_download_bridge: ULog catalog (list / open / remove).
# Companion publishes on /fmu/in/log_catalog_request.
# Reading an opened file goes through log_read_request_v2 with the returned transfer_id.

uint64 timestamp        # time since system start (microseconds)

uint32 request_id       # chosen by the companion, echoed in the response; a repeated
                        # request_id returns the cached result of the first execution
uint8 operation         # OP_* below
uint32 cursor           # OP_LIST: 0 = take a new snapshot and return the first page,
                        # otherwise the next_cursor returned by the previous page
uint32 file_id          # OP_OPEN / OP_REMOVE: file_id from an OP_LIST entry

uint8 OP_CAPABILITIES = 0
uint8 OP_LIST = 1
uint8 OP_OPEN = 2
uint8 OP_REMOVE = 3

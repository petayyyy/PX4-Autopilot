# Read a chunk of the file opened by log_catalog_request OP_OPEN.
# Companion publishes on /fmu/in/log_read_request_v2.

uint64 timestamp        # time since system start (microseconds)

uint16 transfer_id      # from log_catalog_response (OP_OPEN)
uint32 offset           # byte offset into the file
uint16 length           # bytes to read, capped to the response data size

uint8 ORB_QUEUE_LENGTH = 16

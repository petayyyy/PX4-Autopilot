# Chunk of the file opened by log_catalog_request OP_OPEN.
# Published on /fmu/out/log_read_response_v2.

uint64 timestamp        # time since system start (microseconds)

uint16 transfer_id      # echoed; responses of other transfers must be ignored
uint8 result            # RESULT_* below
uint32 file_size        # size of the opened file at open time (bytes)
uint32 offset           # echoed offset
uint16 length           # valid bytes in data
uint8[240] data

uint8 RESULT_OK = 0
uint8 RESULT_EOF = 1
uint8 RESULT_BAD_TRANSFER = 2   # transfer_id is not the currently opened file
uint8 RESULT_ERROR = 3

uint8 ORB_QUEUE_LENGTH = 16

# Response from log_download_bridge to log_catalog_request.
# Published on /fmu/out/log_catalog_response.

uint64 timestamp        # time since system start (microseconds)

uint32 request_id       # echoed request_id
uint8 operation         # echoed operation
uint8 result            # RESULT_* below

# OP_CAPABILITIES
uint32 capabilities     # CAP_* bitmask
uint16 protocol_version # PROTOCOL_VERSION

# OP_LIST: one page of the snapshot, newest log first
uint32 next_cursor      # pass back as cursor for the next page; 0 = end of list
uint16 total_count      # number of .ulg files in the snapshot
uint8 entry_count       # valid entries in this page (<= MAX_ENTRIES)
uint32[4] entry_file_id
uint32[4] entry_size    # bytes
uint8[4] entry_flags    # FLAG_* below
char[160] entry_names   # MAX_ENTRIES x NAME_LEN, relative to the log dir, NUL-padded

# OP_OPEN / OP_REMOVE: the selected file
uint32 file_id
uint32 file_size        # bytes (OP_OPEN: size at open time)
uint16 transfer_id      # OP_OPEN: pass to log_read_request_v2
uint8 file_flags        # FLAG_* below
char[40] name           # relative path, e.g. "2024-05-01/12_30_00.ulg" or "sess003/log001.ulg"

uint8 MAX_ENTRIES = 4
uint8 NAME_LEN = 40
uint16 PROTOCOL_VERSION = 1

uint32 CAP_LIST = 1
uint32 CAP_OPEN = 2
uint32 CAP_READ_V2 = 4
uint32 CAP_REMOVE = 8

uint8 FLAG_ACTIVE = 1   # file is currently being written by the logger

uint8 RESULT_OK = 0
uint8 RESULT_NO_FILE = 1        # file_id not found (or no log directory)
uint8 RESULT_AMBIGUOUS = 2      # file_id matches more than one file
uint8 RESULT_STALE_CURSOR = 3   # snapshot changed / unknown cursor: restart with cursor 0
uint8 RESULT_BUSY = 4           # OP_REMOVE: file is active or vehicle is not DISARMED
uint8 RESULT_DENIED = 5         # OP_REMOVE: arming state unknown / stale
uint8 RESULT_ERROR = 6
uint8 RESULT_UNSUPPORTED = 7

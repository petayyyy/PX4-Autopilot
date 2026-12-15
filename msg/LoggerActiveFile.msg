# Path of the ULog file the logger is currently writing (full log only).
# Internal topic (not exported over DDS); used by log_download_bridge to protect the active file.

uint64 timestamp        # time since system start (microseconds)

bool active             # a full log file is open for writing
char[40] name           # path relative to the log dir, e.g. "2024-05-01/12_30_00.ulg"

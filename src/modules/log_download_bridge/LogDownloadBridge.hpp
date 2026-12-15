/****************************************************************************
 * log_download_bridge — ULog access over uXRCE-DDS. Runs as its OWN TASK (not
 * a work-queue item) because it does blocking SD file I/O.
 *
 *  - legacy: log_download_request/response (OP_INFO = latest log, OP_READ)
 *  - catalog: log_catalog_request/response (CAPABILITIES, LIST, OPEN, REMOVE)
 *  - read of the file opened via the catalog: log_read_request_v2/response_v2
 *    (offset-addressed, tagged with transfer_id)
 ****************************************************************************/

#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/log_download_request.h>
#include <uORB/topics/log_download_response.h>
#include <uORB/topics/log_catalog_request.h>
#include <uORB/topics/log_catalog_response.h>
#include <uORB/topics/log_read_request_v2.h>
#include <uORB/topics/log_read_response_v2.h>
#include <uORB/topics/logger_active_file.h>
#include <uORB/topics/vehicle_status.h>

class LogDownloadBridge : public ModuleBase<LogDownloadBridge>
{
public:
	LogDownloadBridge() = default;
	~LogDownloadBridge() override;

	static int task_spawn(int argc, char *argv[]);
	static LogDownloadBridge *instantiate(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	void run() override;
	int print_status() override;

	static constexpr size_t NAME_LEN = sizeof(log_catalog_response_s::name);  // relative path incl. NUL
	static constexpr int MAX_SNAPSHOT = 128;

	struct Entry {
		char name[NAME_LEN];  // relative to LOG_ROOT
		uint32_t size;
		uint32_t id;
	};

	typedef void (*scan_cb_t)(const Entry &e, void *ctx);

private:
	// legacy
	void handle_request(const log_download_request_s &req);
	bool find_latest(char *out_path, size_t out_sz, uint32_t *out_size);

	// catalog
	void handle_catalog(const log_catalog_request_s &req);
	void catalog_list(const log_catalog_request_s &req, log_catalog_response_s &resp);
	void catalog_open(const log_catalog_request_s &req, log_catalog_response_s &resp);
	void catalog_remove(const log_catalog_request_s &req, log_catalog_response_s &resp);
	void handle_read_v2(const log_read_request_v2_s &req);

	static bool scan_logs(scan_cb_t cb, void *ctx);
	static uint32_t file_id_of(const char *rel_name);
	int lookup(uint32_t file_id, Entry &out);  // returns number of matches
	bool is_active(const char *rel_name);
	void close_v2();

	// legacy session
	int _fd{-1};
	uint32_t _file_size{0};
	char _legacy_rel[NAME_LEN] {};

	// catalog snapshot (newest first)
	Entry *_snapshot{nullptr};
	uint16_t _snapshot_count{0};
	uint16_t _snapshot_total{0};
	uint16_t _snapshot_gen{0};

	// v2 transfer
	int _v2_fd{-1};
	uint16_t _transfer_id{0};
	uint32_t _v2_size{0};
	uint32_t _v2_file_id{0};

	// duplicate request_id -> cached result
	static constexpr int CACHE_SIZE = 4;
	log_catalog_response_s _cache[CACHE_SIZE] {};
	bool _cache_valid[CACHE_SIZE] {};
	int _cache_next{0};

	uORB::Subscription _logger_active_sub{ORB_ID(logger_active_file)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<log_download_response_s> _response_pub{ORB_ID(log_download_response)};
	uORB::Publication<log_catalog_response_s> _catalog_pub{ORB_ID(log_catalog_response)};
	uORB::Publication<log_read_response_v2_s> _read_v2_pub{ORB_ID(log_read_response_v2)};
};

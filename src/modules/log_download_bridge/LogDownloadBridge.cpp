#include "LogDownloadBridge.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/posix.h>

#include <uORB/topics/log_download_request.h>
#include <uORB/topics/log_catalog_request.h>
#include <uORB/topics/log_read_request_v2.h>

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>

using namespace time_literals;

static constexpr const char *LOG_ROOT = PX4_STORAGEDIR "/log";
static constexpr size_t LOG_ROOT_LEN = sizeof(PX4_STORAGEDIR "/log") - 1;

LogDownloadBridge::~LogDownloadBridge()
{
	if (_fd >= 0) {
		close(_fd);
	}

	close_v2();
	delete[] _snapshot;
}

void LogDownloadBridge::run()
{
	int sub = orb_subscribe(ORB_ID(log_download_request));
	int cat_sub = orb_subscribe(ORB_ID(log_catalog_request));
	int read_sub = orb_subscribe(ORB_ID(log_read_request_v2));

	px4_pollfd_struct_t fds[3];
	fds[0].fd = sub;
	fds[0].events = POLLIN;
	fds[1].fd = cat_sub;
	fds[1].events = POLLIN;
	fds[2].fd = read_sub;
	fds[2].events = POLLIN;

	while (!should_exit()) {
		int pret = px4_poll(fds, 3, 1000);

		if (pret <= 0) {
			continue;
		}

		if (fds[0].revents & POLLIN) {
			log_download_request_s req;

			if (orb_copy(ORB_ID(log_download_request), sub, &req) == PX4_OK) {
				handle_request(req);
			}
		}

		if (fds[1].revents & POLLIN) {
			log_catalog_request_s req;

			if (orb_copy(ORB_ID(log_catalog_request), cat_sub, &req) == PX4_OK) {
				handle_catalog(req);
			}
		}

		if (fds[2].revents & POLLIN) {
			log_read_request_v2_s req;

			if (orb_copy(ORB_ID(log_read_request_v2), read_sub, &req) == PX4_OK) {
				handle_read_v2(req);
			}
		}
	}

	orb_unsubscribe(sub);
	orb_unsubscribe(cat_sub);
	orb_unsubscribe(read_sub);

	if (_fd >= 0) {
		close(_fd);
		_fd = -1;
	}

	close_v2();
}

bool LogDownloadBridge::find_latest(char *out_path, size_t out_sz, uint32_t *out_size)
{
	// PX4 log paths encode creation order in their NAME, not in mtime (without an
	// RTC the file timestamps are unreliable). Dated logs: /log/YYYY-MM-DD/HH_MM_SS.ulg;
	// undated: /log/sess%03u/log%03u.ulg (session index increments monotonically).
	// So the last-created log is the lexicographically-largest path.
	DIR *root = opendir(LOG_ROOT);

	if (root == nullptr) {
		return false;
	}

	char best_path[192] = {0};
	uint32_t best_size = 0;
	bool found = false;
	struct dirent *de;

	while ((de = readdir(root)) != nullptr) {
		if (de->d_name[0] == '.') {
			continue;
		}

		char subpath[128];
		snprintf(subpath, sizeof(subpath), "%s/%s", LOG_ROOT, de->d_name);

		struct stat st;

		if (stat(subpath, &st) != 0) {
			continue;
		}

		if (S_ISDIR(st.st_mode)) {
			DIR *sub = opendir(subpath);

			if (sub == nullptr) {
				continue;
			}

			struct dirent *fe;

			while ((fe = readdir(sub)) != nullptr) {
				const char *ext = strrchr(fe->d_name, '.');

				if (ext == nullptr || strcmp(ext, ".ulg") != 0) {
					continue;
				}

				char fpath[192];
				snprintf(fpath, sizeof(fpath), "%s/%s", subpath, fe->d_name);

				if (!found || strcmp(fpath, best_path) > 0) {
					struct stat fst;

					if (stat(fpath, &fst) == 0) {
						strncpy(best_path, fpath, sizeof(best_path) - 1);
						best_path[sizeof(best_path) - 1] = '\0';
						best_size = (uint32_t)fst.st_size;
						found = true;
					}
				}
			}

			closedir(sub);

		} else if (S_ISREG(st.st_mode)) {
			const char *ext = strrchr(de->d_name, '.');

			if (ext != nullptr && strcmp(ext, ".ulg") == 0
			    && (!found || strcmp(subpath, best_path) > 0)) {
				strncpy(best_path, subpath, sizeof(best_path) - 1);
				best_path[sizeof(best_path) - 1] = '\0';
				best_size = st.st_size;
				found = true;
			}
		}
	}

	closedir(root);

	if (found) {
		strncpy(out_path, best_path, out_sz - 1);
		out_path[out_sz - 1] = '\0';
		*out_size = best_size;
	}

	return found;
}

void LogDownloadBridge::handle_request(const log_download_request_s &req)
{
	log_download_response_s resp{};
	resp.operation = req.operation;
	resp.offset = req.offset;

	if (req.operation == log_download_request_s::OP_INFO) {
		char path[192];
		uint32_t size = 0;

		if (find_latest(path, sizeof(path), &size)) {
			if (_fd >= 0) {
				close(_fd);
				_fd = -1;
			}

			_fd = open(path, O_RDONLY);

			if (_fd < 0) {
				resp.result = log_download_response_s::RESULT_ERROR;

			} else {
				_file_size = size;
				strncpy(_legacy_rel, path + LOG_ROOT_LEN + 1, sizeof(_legacy_rel) - 1);
				_legacy_rel[sizeof(_legacy_rel) - 1] = '\0';
				resp.result = log_download_response_s::RESULT_OK;
				resp.file_size = size;
				const char *base = strrchr(path, '/');
				base = (base != nullptr) ? base + 1 : path;
				strncpy(resp.name, base, sizeof(resp.name) - 1);
				PX4_INFO("latest log: %s (%u bytes)", path, (unsigned)size);
			}

		} else {
			resp.result = log_download_response_s::RESULT_NO_FILE;
			PX4_WARN("no .ulg found under %s", LOG_ROOT);
		}

		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	if (req.operation != log_download_request_s::OP_READ) {
		resp.result = log_download_response_s::RESULT_ERROR;
		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	// OP_READ
	resp.file_size = _file_size;

	if (_fd < 0) {
		resp.result = log_download_response_s::RESULT_ERROR;
		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	if (req.length == 0) {
		resp.result = log_download_response_s::RESULT_ERROR;
		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	if (req.offset >= _file_size) {
		resp.result = log_download_response_s::RESULT_EOF;
		resp.length = 0;
		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	uint16_t want = req.length;

	if (want > sizeof(resp.data)) {
		want = sizeof(resp.data);
	}

	if (lseek(_fd, req.offset, SEEK_SET) != (off_t)req.offset) {
		resp.result = log_download_response_s::RESULT_ERROR;
		resp.timestamp = hrt_absolute_time();
		_response_pub.publish(resp);
		return;
	}

	ssize_t n = read(_fd, resp.data, want);

	if (n < 0) {
		resp.result = log_download_response_s::RESULT_ERROR;

	} else {
		resp.result = log_download_response_s::RESULT_OK;
		resp.length = (uint16_t)n;
	}

	resp.timestamp = hrt_absolute_time();
	_response_pub.publish(resp);
}

/* ------------------------------------------------------------------------ */
/* catalog                                                                    */
/* ------------------------------------------------------------------------ */

static bool is_ulg(const char *name)
{
	const char *ext = strrchr(name, '.');
	return ext != nullptr && strcmp(ext, ".ulg") == 0;
}

uint32_t LogDownloadBridge::file_id_of(const char *rel_name)
{
	// FNV-1a over the relative path: stable across reboots and listings,
	// collisions are detected on lookup (RESULT_AMBIGUOUS).
	uint32_t h = 2166136261u;

	for (const char *p = rel_name; *p; ++p) {
		h ^= (uint8_t)*p;
		h *= 16777619u;
	}

	return (h == 0) ? 1 : h;
}

bool LogDownloadBridge::scan_logs(scan_cb_t cb, void *ctx)
{
	// Layout: LOG_ROOT/<dir>/<file>.ulg (dated or sessNNN dirs) and LOG_ROOT/<file>.ulg.
	// Only regular files with a .ulg extension whose relative path fits NAME_LEN.
	DIR *root = opendir(LOG_ROOT);

	if (root == nullptr) {
		return false;
	}

	struct dirent *de;

	while ((de = readdir(root)) != nullptr) {
		if (de->d_name[0] == '.') {
			continue;
		}

		char subpath[128];

		if (snprintf(subpath, sizeof(subpath), "%s/%s", LOG_ROOT, de->d_name) >= (int)sizeof(subpath)) {
			continue;
		}

		struct stat st;

		if (stat(subpath, &st) != 0) {
			continue;
		}

		if (S_ISREG(st.st_mode)) {
			if (is_ulg(de->d_name) && strlen(de->d_name) < NAME_LEN) {
				Entry e{};
				strncpy(e.name, de->d_name, NAME_LEN - 1);
				e.size = (uint32_t)st.st_size;
				e.id = file_id_of(e.name);
				cb(e, ctx);
			}

			continue;
		}

		if (!S_ISDIR(st.st_mode)) {
			continue;
		}

		DIR *sub = opendir(subpath);

		if (sub == nullptr) {
			continue;
		}

		struct dirent *fe;

		while ((fe = readdir(sub)) != nullptr) {
			if (fe->d_name[0] == '.' || !is_ulg(fe->d_name)) {
				continue;
			}

			Entry e{};

			if (snprintf(e.name, NAME_LEN, "%s/%s", de->d_name, fe->d_name) >= (int)NAME_LEN) {
				continue;
			}

			char fpath[192];
			snprintf(fpath, sizeof(fpath), "%s/%s", LOG_ROOT, e.name);
			struct stat fst;

			if (stat(fpath, &fst) != 0 || !S_ISREG(fst.st_mode)) {
				continue;
			}

			e.size = (uint32_t)fst.st_size;
			e.id = file_id_of(e.name);
			cb(e, ctx);
		}

		closedir(sub);
	}

	closedir(root);
	return true;
}

bool LogDownloadBridge::is_active(const char *rel_name)
{
	logger_active_file_s af;

	if (_logger_active_sub.copy(&af) && af.active) {
		af.name[sizeof(af.name) - 1] = '\0';
		return strcmp(af.name, rel_name) == 0;
	}

	return false;
}

int LogDownloadBridge::lookup(uint32_t file_id, Entry &out)
{
	struct Ctx {
		uint32_t id;
		Entry *out;
		int matches;
	} ctx{file_id, &out, 0};

	scan_logs([](const Entry & e, void *c) {
		Ctx *x = (Ctx *)c;

		if (e.id == x->id) {
			if (x->matches == 0) {
				*x->out = e;
			}

			x->matches++;
		}
	}, &ctx);

	return ctx.matches;
}

void LogDownloadBridge::close_v2()
{
	if (_v2_fd >= 0) {
		close(_v2_fd);
		_v2_fd = -1;
	}

	_v2_file_id = 0;
	_v2_size = 0;
}

void LogDownloadBridge::catalog_list(const log_catalog_request_s &req, log_catalog_response_s &resp)
{
	uint16_t start = 0;

	if (req.cursor == 0) {
		// new snapshot, sorted newest first (largest path first: dated dirs / sess index
		// encode creation order, file mtimes are unreliable without an RTC)
		if (_snapshot == nullptr) {
			_snapshot = new Entry[MAX_SNAPSHOT];

			if (_snapshot == nullptr) {
				resp.result = log_catalog_response_s::RESULT_ERROR;
				return;
			}
		}

		struct Ctx {
			Entry *arr;
			uint16_t count;
			uint16_t total;
		} ctx{_snapshot, 0, 0};

		const bool have_root = scan_logs([](const Entry & e, void *c) {
			Ctx *x = (Ctx *)c;
			x->total++;

			// insertion sort, keep the MAX_SNAPSHOT newest
			int pos = x->count;

			while (pos > 0 && strcmp(x->arr[pos - 1].name, e.name) < 0) {
				pos--;
			}

			if (pos >= MAX_SNAPSHOT) {
				return;
			}

			int last = (x->count < MAX_SNAPSHOT) ? x->count : MAX_SNAPSHOT - 1;

			for (int i = last; i > pos; --i) {
				x->arr[i] = x->arr[i - 1];
			}

			x->arr[pos] = e;

			if (x->count < MAX_SNAPSHOT) {
				x->count++;
			}
		}, &ctx);

		_snapshot_count = ctx.count;
		_snapshot_total = ctx.total;
		_snapshot_gen = (uint16_t)(_snapshot_gen + 1);

		if (_snapshot_gen == 0) {
			_snapshot_gen = 1;
		}

		if (!have_root) {
			_snapshot_count = 0;
			_snapshot_total = 0;
		}

	} else {
		if (_snapshot == nullptr || (req.cursor >> 16) != _snapshot_gen || (req.cursor & 0xffff) > _snapshot_count) {
			resp.result = log_catalog_response_s::RESULT_STALE_CURSOR;
			return;
		}

		start = req.cursor & 0xffff;
	}

	logger_active_file_s af{};
	const bool have_active = _logger_active_sub.copy(&af) && af.active;
	af.name[sizeof(af.name) - 1] = '\0';

	uint8_t n = 0;

	for (uint16_t i = start; i < _snapshot_count && n < log_catalog_response_s::MAX_ENTRIES; ++i, ++n) {
		const Entry &e = _snapshot[i];
		resp.entry_file_id[n] = e.id;
		resp.entry_size[n] = e.size;
		resp.entry_flags[n] = (have_active && strcmp(af.name, e.name) == 0) ? log_catalog_response_s::FLAG_ACTIVE : 0;
		strncpy(&resp.entry_names[n * log_catalog_response_s::NAME_LEN], e.name, log_catalog_response_s::NAME_LEN);
	}

	const uint16_t next = start + n;
	resp.entry_count = n;
	resp.total_count = _snapshot_total;
	resp.next_cursor = (next < _snapshot_count) ? (((uint32_t)_snapshot_gen << 16) | next) : 0;
	resp.result = log_catalog_response_s::RESULT_OK;
}

void LogDownloadBridge::catalog_open(const log_catalog_request_s &req, log_catalog_response_s &resp)
{
	Entry e;
	const int matches = lookup(req.file_id, e);

	if (matches == 0) {
		resp.result = log_catalog_response_s::RESULT_NO_FILE;
		return;
	}

	if (matches > 1) {
		resp.result = log_catalog_response_s::RESULT_AMBIGUOUS;
		return;
	}

	close_v2();

	char path[192];
	snprintf(path, sizeof(path), "%s/%s", LOG_ROOT, e.name);
	_v2_fd = open(path, O_RDONLY);

	if (_v2_fd < 0) {
		resp.result = log_catalog_response_s::RESULT_ERROR;
		return;
	}

	_transfer_id = (uint16_t)(_transfer_id + 1);

	if (_transfer_id == 0) {
		_transfer_id = 1;
	}

	_v2_size = e.size;
	_v2_file_id = e.id;

	resp.result = log_catalog_response_s::RESULT_OK;
	resp.file_id = e.id;
	resp.file_size = e.size;
	resp.transfer_id = _transfer_id;
	resp.file_flags = is_active(e.name) ? log_catalog_response_s::FLAG_ACTIVE : 0;
	strncpy(resp.name, e.name, sizeof(resp.name) - 1);
	PX4_INFO("opened %s (%u bytes), transfer %u", path, (unsigned)e.size, (unsigned)_transfer_id);
}

void LogDownloadBridge::catalog_remove(const log_catalog_request_s &req, log_catalog_response_s &resp)
{
	vehicle_status_s vs;

	if (!_vehicle_status_sub.copy(&vs) || hrt_elapsed_time(&vs.timestamp) > 3_s) {
		resp.result = log_catalog_response_s::RESULT_DENIED;
		return;
	}

	if (vs.arming_state != vehicle_status_s::ARMING_STATE_DISARMED) {
		resp.result = log_catalog_response_s::RESULT_BUSY;
		return;
	}

	Entry e;
	const int matches = lookup(req.file_id, e);

	if (matches == 0) {
		resp.result = log_catalog_response_s::RESULT_NO_FILE;
		return;
	}

	if (matches > 1) {
		resp.result = log_catalog_response_s::RESULT_AMBIGUOUS;
		return;
	}

	resp.file_id = e.id;
	resp.file_size = e.size;
	strncpy(resp.name, e.name, sizeof(resp.name) - 1);

	if (is_active(e.name)) {
		resp.file_flags = log_catalog_response_s::FLAG_ACTIVE;
		resp.result = log_catalog_response_s::RESULT_BUSY;
		return;
	}

	// release our own handles on the file before unlinking
	if (_v2_file_id == e.id) {
		close_v2();
	}

	if (_fd >= 0 && strcmp(_legacy_rel, e.name) == 0) {
		close(_fd);
		_fd = -1;
		_legacy_rel[0] = '\0';
	}

	char path[192];
	snprintf(path, sizeof(path), "%s/%s", LOG_ROOT, e.name);

	if (unlink(path) != 0) {
		PX4_WARN("remove %s failed (%d)", path, errno);
		resp.result = log_catalog_response_s::RESULT_ERROR;
		return;
	}

	PX4_INFO("removed %s", path);
	resp.result = log_catalog_response_s::RESULT_OK;
}

void LogDownloadBridge::handle_catalog(const log_catalog_request_s &req)
{
	// a retransmitted request (lost response) returns the original result, so a
	// repeated REMOVE does not report NO_FILE after the first one succeeded
	for (int i = 0; i < CACHE_SIZE; ++i) {
		if (_cache_valid[i] && _cache[i].request_id == req.request_id && _cache[i].operation == req.operation) {
			_cache[i].timestamp = hrt_absolute_time();
			_catalog_pub.publish(_cache[i]);
			return;
		}
	}

	log_catalog_response_s resp{};
	resp.request_id = req.request_id;
	resp.operation = req.operation;

	switch (req.operation) {
	case log_catalog_request_s::OP_CAPABILITIES:
		resp.result = log_catalog_response_s::RESULT_OK;
		resp.protocol_version = log_catalog_response_s::PROTOCOL_VERSION;
		resp.capabilities = log_catalog_response_s::CAP_LIST | log_catalog_response_s::CAP_OPEN
				    | log_catalog_response_s::CAP_READ_V2 | log_catalog_response_s::CAP_REMOVE;
		break;

	case log_catalog_request_s::OP_LIST:
		catalog_list(req, resp);
		break;

	case log_catalog_request_s::OP_OPEN:
		catalog_open(req, resp);
		break;

	case log_catalog_request_s::OP_REMOVE:
		catalog_remove(req, resp);
		break;

	default:
		resp.result = log_catalog_response_s::RESULT_UNSUPPORTED;
		break;
	}

	resp.timestamp = hrt_absolute_time();
	_catalog_pub.publish(resp);

	_cache[_cache_next] = resp;
	_cache_valid[_cache_next] = true;
	_cache_next = (_cache_next + 1) % CACHE_SIZE;
}

void LogDownloadBridge::handle_read_v2(const log_read_request_v2_s &req)
{
	log_read_response_v2_s resp{};
	resp.transfer_id = req.transfer_id;
	resp.offset = req.offset;

	if (_v2_fd < 0 || req.transfer_id != _transfer_id) {
		resp.result = log_read_response_v2_s::RESULT_BAD_TRANSFER;

	} else if (req.length == 0) {
		resp.result = log_read_response_v2_s::RESULT_ERROR;
		resp.file_size = _v2_size;

	} else if (req.offset >= _v2_size) {
		resp.result = log_read_response_v2_s::RESULT_EOF;
		resp.file_size = _v2_size;

	} else {
		resp.file_size = _v2_size;
		uint32_t want = req.length;

		if (want > sizeof(resp.data)) {
			want = sizeof(resp.data);
		}

		if (want > _v2_size - req.offset) {
			want = _v2_size - req.offset;
		}

		ssize_t n = -1;

		if (lseek(_v2_fd, req.offset, SEEK_SET) == (off_t)req.offset) {
			n = read(_v2_fd, resp.data, want);
		}

		if (n < 0) {
			resp.result = log_read_response_v2_s::RESULT_ERROR;

		} else {
			resp.result = log_read_response_v2_s::RESULT_OK;
			resp.length = (uint16_t)n;
		}
	}

	resp.timestamp = hrt_absolute_time();
	_read_v2_pub.publish(resp);
}

int LogDownloadBridge::print_status()
{
	PX4_INFO("legacy: %s", (_fd >= 0) ? _legacy_rel : "closed");
	PX4_INFO("transfer %u: %s, %u bytes", (unsigned)_transfer_id, (_v2_fd >= 0) ? "open" : "closed", (unsigned)_v2_size);
	PX4_INFO("snapshot gen %u: %u/%u entries", (unsigned)_snapshot_gen, (unsigned)_snapshot_count,
		 (unsigned)_snapshot_total);
	return 0;
}

int LogDownloadBridge::task_spawn(int argc, char *argv[])
{
	_task_id = px4_task_spawn_cmd("log_download_bridge",
				      SCHED_DEFAULT,
				      SCHED_PRIORITY_DEFAULT,
				      PX4_STACK_ADJUSTED(3400),
				      (px4_main_t)&run_trampoline,
				      (char *const *)argv);

	if (_task_id < 0) {
		_task_id = -1;
		return -errno;
	}

	return 0;
}

LogDownloadBridge *LogDownloadBridge::instantiate(int argc, char *argv[])
{
	return new LogDownloadBridge();
}

int LogDownloadBridge::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int LogDownloadBridge::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
ULog access over uXRCE-DDS. Runs as its own task (blocking SD file I/O).
- log_download_request/response: latest .ulg, reliable pull by offset (legacy)
- log_catalog_request/response: list, open by file_id, remove a closed log (DISARMED only)
- log_read_request_v2/response_v2: read the file opened via the catalog, tagged by transfer_id
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("log_download_bridge", "communication");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int log_download_bridge_main(int argc, char *argv[])
{
	return LogDownloadBridge::main(argc, argv);
}

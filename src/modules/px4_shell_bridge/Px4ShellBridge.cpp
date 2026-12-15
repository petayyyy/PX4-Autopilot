#include "Px4ShellBridge.hpp"

#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#ifdef __PX4_NUTTX
#include <nshlib/nshlib.h>
#endif

#ifdef __PX4_POSIX
#include "../../../platforms/posix/src/px4/common/px4_daemon/pxh.h"
#endif

Px4ShellBridge::~Px4ShellBridge()
{
	stop_shell();
}

/* ------------------------------------------------------------------------ */
/* shell process (same mechanism as mavlink_shell.cpp)                       */
/* ------------------------------------------------------------------------ */

int Px4ShellBridge::start_shell()
{
#if !defined(__PX4_NUTTX) && !defined(__PX4_POSIX)
	return -1;
#else
	int p1[2], p2[2];

	if (pipe(p1) != 0) {
		return -errno;
	}

	if (pipe(p2) != 0) {
		close(p1[0]);
		close(p1[1]);
		return -errno;
	}

	int ret = 0;
	_from_shell_fd = p1[0];
	_to_shell_fd = p2[1];
	int shell_fds[2] = {p2[0], p1[1]};

	// NuttX only passes fds 0..2 to a new task: temporarily swap our stdin/stdout.
#ifdef __PX4_NUTTX
	sched_lock();
#endif

#ifdef __PX4_POSIX
	int remote_in_fd = dup(shell_fds[0]);
	int remote_out_fd = dup(shell_fds[1]);
	char r_in[32];
	char r_out[32];
	snprintf(r_in, sizeof(r_in), "%d", remote_in_fd);
	snprintf(r_out, sizeof(r_out), "%d", remote_out_fd);
	char *const argv[3] = {r_in, r_out, nullptr};
#else
	int fd_backups[2];

	for (int i = 0; i < 2; ++i) {
		fd_backups[i] = dup(i);

		if (fd_backups[i] == -1) {
			ret = -errno;
		}
	}

	dup2(shell_fds[0], 0);
	dup2(shell_fds[1], 1);
#endif

	if (ret == 0) {
		_task = px4_task_spawn_cmd("dds_shell",
					   SCHED_DEFAULT,
					   SCHED_PRIORITY_DEFAULT,
					   2048,
					   &Px4ShellBridge::shell_start_thread,
#ifdef __PX4_POSIX
					   argv);
#else
					   nullptr);
#endif

		if (_task < 0) {
			ret = -1;
		}
	}

#if !defined(__PX4_POSIX)

	for (int i = 0; i < 2; ++i) {
		if (fd_backups[i] >= 0) {
			dup2(fd_backups[i], i);
			close(fd_backups[i]);
		}
	}

#endif

	close(shell_fds[0]);
	close(shell_fds[1]);

#ifdef __PX4_NUTTX
	sched_unlock();
#endif

	if (ret != 0) {
		stop_shell();
		return ret;
	}

	// stdin writes must never block this task (the shell may be busy)
	int flags = fcntl(_to_shell_fd, F_GETFL, 0);

	if (flags >= 0) {
		fcntl(_to_shell_fd, F_SETFL, flags | O_NONBLOCK);
	}

	return 0;
#endif
}

int Px4ShellBridge::shell_start_thread(int argc, char *argv[])
{
#ifdef __PX4_NUTTX
	dup2(1, 2); // stderr -> stdout

	const int ret = nsh_consolemain(0, NULL);

	if (ret) {
		PX4_ERR("dds shell failed: %d", ret);
		return ret;
	}

#endif

#ifdef __PX4_POSIX

	if (argc != 3) {
		return -1;
	}

	px4_daemon::Pxh pxh;
	pxh.run_remote_pxh(atoi(argv[1]), atoi(argv[2]));
#endif

	return 0;
}

void Px4ShellBridge::stop_shell()
{
	// closing stdin makes nsh read EOF and exit; closing stdout's read end makes
	// further shell writes fail instead of blocking forever
	if (_to_shell_fd >= 0) {
		close(_to_shell_fd);
		_to_shell_fd = -1;
	}

	if (_from_shell_fd >= 0) {
		close(_from_shell_fd);
		_from_shell_fd = -1;
	}

	_task = -1;
	_active = false;
	_in_pending_len = 0;
	_chunk_len = 0;
	_chunk_seq = 0;
}

/* ------------------------------------------------------------------------ */
/* data path                                                                  */
/* ------------------------------------------------------------------------ */

void Px4ShellBridge::flush_pending_input()
{
	if (_in_pending_len == 0 || _to_shell_fd < 0) {
		return;
	}

	ssize_t n = ::write(_to_shell_fd, _in_pending, _in_pending_len);

	if (n > 0) {
		memmove(_in_pending, _in_pending + n, _in_pending_len - n);
		_in_pending_len -= n;
	}
}

void Px4ShellBridge::check_shell_alive()
{
	if (!_active || _from_shell_fd < 0 || _shell_exited) {
		return;
	}

	struct pollfd p {};
	p.fd = _from_shell_fd;
	p.events = POLLIN;

	if (::poll(&p, 1, 0) > 0 && (p.revents & POLLHUP)) {
		int avail = 0;

		if (ioctl(_from_shell_fd, FIONREAD, (unsigned long)&avail) != OK || avail <= 0) {
			// all writers closed (nsh exited, e.g. after "exit") and nothing left to read
			_shell_exited = true;
		}
	}
}

void Px4ShellBridge::fill_output(px4_shell_output_s &out)
{
	if (_chunk_seq == 0 && _from_shell_fd >= 0) {
		int avail = 0;

		if (ioctl(_from_shell_fd, FIONREAD, (unsigned long)&avail) == OK && avail > 0) {
			size_t want = (size_t)avail < sizeof(_chunk) ? (size_t)avail : sizeof(_chunk);
			ssize_t n = ::read(_from_shell_fd, _chunk, want);

			if (n > 0) {
				_chunk_len = n;
				_out_seq++;

				if (_out_seq == 0) {
					_out_seq = 1;
				}

				_chunk_seq = _out_seq;
			}
		}
	}

	if (_chunk_seq != 0) {
		out.out_seq = _chunk_seq;
		out.len = (uint8_t)_chunk_len;
		memcpy(out.data, _chunk, _chunk_len);
	}

	if (_from_shell_fd >= 0) {
		int avail = 0;

		if (ioctl(_from_shell_fd, FIONREAD, (unsigned long)&avail) == OK && avail > 0) {
			out.flags |= px4_shell_output_s::FLAG_MORE;
		}
	}
}

void Px4ShellBridge::handle_input(const px4_shell_input_s &in)
{
	const hrt_abstime now = hrt_absolute_time();

	px4_shell_output_s out{};
	out.session_id = in.session_id;
	out.operation = in.operation;
	out.status = px4_shell_output_s::STATUS_OK;

	if (in.operation == px4_shell_input_s::OP_OPEN) {
		if (_active && in.session_id == _session_id) {
			// retransmitted OPEN: idempotent

		} else if (_active && (now - _last_rx) < SESSION_TIMEOUT) {
			out.status = px4_shell_output_s::STATUS_BUSY;

		} else if (in.session_id == 0) {
			out.status = px4_shell_output_s::STATUS_ERROR;

		} else {
			stop_shell();
			_shell_exited = false;

			if (start_shell() == 0) {
				_active = true;
				_session_id = in.session_id;
				_last_in_seq = in.seq;
				_out_seq = 0;
				_last_rx = now;
				PX4_INFO("session %u opened", (unsigned)_session_id);

			} else {
				out.status = px4_shell_output_s::STATUS_ERROR;
			}
		}

		out.ack_seq = _last_in_seq;

		if (out.status == px4_shell_output_s::STATUS_OK) {
			fill_output(out);
		}

		out.timestamp = hrt_absolute_time();
		_output_pub.publish(out);
		return;
	}

	if (!_active || in.session_id != _session_id) {
		out.status = (in.session_id == _session_id && _session_id != 0) ? px4_shell_output_s::STATUS_CLOSED
			     : px4_shell_output_s::STATUS_NO_SESSION;
		out.timestamp = hrt_absolute_time();
		_output_pub.publish(out);
		return;
	}

	_last_rx = now;

	// output acknowledged by the companion -> free the chunk in flight
	if (_chunk_seq != 0 && (int32_t)(in.out_ack - _chunk_seq) >= 0) {
		_chunk_seq = 0;
		_chunk_len = 0;
	}

	switch (in.operation) {
	case px4_shell_input_s::OP_WRITE:
		if (in.seq == _last_in_seq) {
			// retransmission of data already accepted: ack again, do not write twice

		} else if (in.seq != _last_in_seq + 1) {
			out.status = px4_shell_output_s::STATUS_BAD_SEQ;

		} else if (in.len > sizeof(in.data)) {
			out.status = px4_shell_output_s::STATUS_ERROR;

		} else {
			flush_pending_input();

			if (_in_pending_len != 0) {
				out.status = px4_shell_output_s::STATUS_INPUT_OVERFLOW;

			} else {
				ssize_t n = ::write(_to_shell_fd, in.data, in.len);

				if (n < 0) {
					n = 0;
				}

				// keep whatever did not fit; it is flushed before the next write
				memcpy(_in_pending, in.data + n, in.len - n);
				_in_pending_len = in.len - n;
				_last_in_seq = in.seq;
			}
		}

		break;

	case px4_shell_input_s::OP_POLL:
		break;

	case px4_shell_input_s::OP_CLOSE:
		PX4_INFO("session %u closed", (unsigned)_session_id);
		stop_shell();
		out.status = px4_shell_output_s::STATUS_CLOSED;
		break;

	default:
		out.status = px4_shell_output_s::STATUS_ERROR;
		break;
	}

	out.ack_seq = _last_in_seq;

	if (_active) {
		fill_output(out);

		// shell exited and all its output was delivered
		if (_shell_exited && _chunk_seq == 0 && !(out.flags & px4_shell_output_s::FLAG_MORE)) {
			PX4_INFO("session %u: shell exited", (unsigned)_session_id);
			stop_shell();
			out.status = px4_shell_output_s::STATUS_CLOSED;
		}
	}

	out.timestamp = hrt_absolute_time();
	_output_pub.publish(out);
}

void Px4ShellBridge::run()
{
	int sub = orb_subscribe(ORB_ID(px4_shell_input));

	px4_pollfd_struct_t fds[1];
	fds[0].fd = sub;
	fds[0].events = POLLIN;

	while (!should_exit()) {
		int pret = px4_poll(fds, 1, 50);

		if (pret > 0 && (fds[0].revents & POLLIN)) {
			px4_shell_input_s in;

			if (orb_copy(ORB_ID(px4_shell_input), sub, &in) == PX4_OK) {
				handle_input(in);
			}
		}

		if (_active) {
			flush_pending_input();
			check_shell_alive();

			if (hrt_elapsed_time(&_last_rx) > SESSION_TIMEOUT) {
				PX4_INFO("session %u timed out", (unsigned)_session_id);
				stop_shell();
			}
		}
	}

	orb_unsubscribe(sub);
	stop_shell();
}

int Px4ShellBridge::print_status()
{
	if (_active) {
		PX4_INFO("session %u: in seq %u, out seq %u, chunk in flight: %s%s", (unsigned)_session_id,
			 (unsigned)_last_in_seq, (unsigned)_out_seq, _chunk_seq ? "yes" : "no", _shell_exited ? ", shell exited" : "");

	} else {
		PX4_INFO("no session");
	}

	return 0;
}

int Px4ShellBridge::task_spawn(int argc, char *argv[])
{
	_task_id = px4_task_spawn_cmd("px4_shell_bridge",
				      SCHED_DEFAULT,
				      SCHED_PRIORITY_DEFAULT,
				      PX4_STACK_ADJUSTED(2500),
				      (px4_main_t)&run_trampoline,
				      (char *const *)argv);

	if (_task_id < 0) {
		_task_id = -1;
		return -errno;
	}

	return 0;
}

Px4ShellBridge *Px4ShellBridge::instantiate(int argc, char *argv[])
{
	return new Px4ShellBridge();
}

int Px4ShellBridge::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int Px4ShellBridge::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Interactive NSH terminal over uXRCE-DDS (px4_shell_input / px4_shell_output).
One session at a time, closed after 10 s without input.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("px4_shell_bridge", "communication");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int px4_shell_bridge_main(int argc, char *argv[])
{
	return Px4ShellBridge::main(argc, argv);
}

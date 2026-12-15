/****************************************************************************
 * px4_shell_bridge — interactive NSH terminal over uXRCE-DDS.
 *
 * The companion sends px4_shell_input (OPEN / WRITE / POLL / CLOSE), every
 * input is answered by one px4_shell_output. The shell is started like
 * mavlink_shell: nsh_consolemain() with stdin/stdout redirected to pipes.
 *
 * Reliability on a best-effort link:
 *  - input: WRITE carries seq; a repeated seq is acknowledged but not written
 *    twice, a gap is rejected (STATUS_BAD_SEQ).
 *  - output: one chunk is in flight; it is resent with every response until
 *    the companion acknowledges its out_seq via out_ack. While unacknowledged,
 *    the pipe is not drained, so the shell blocks instead of losing output.
 *  - one session at a time; closed after SESSION_TIMEOUT without input.
 ****************************************************************************/

#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/px4_shell_input.h>
#include <uORB/topics/px4_shell_output.h>

class Px4ShellBridge : public ModuleBase<Px4ShellBridge>
{
public:
	Px4ShellBridge() = default;
	~Px4ShellBridge() override;

	static int task_spawn(int argc, char *argv[]);
	static Px4ShellBridge *instantiate(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	void run() override;
	int print_status() override;

private:
	static constexpr hrt_abstime SESSION_TIMEOUT = 10 * 1000 * 1000;

	void handle_input(const px4_shell_input_s &in);
	void fill_output(px4_shell_output_s &out);
	void flush_pending_input();
	void check_shell_alive();

	int start_shell();
	void stop_shell();
	static int shell_start_thread(int argc, char *argv[]);

	bool _active{false};
	bool _shell_exited{false};
	uint32_t _session_id{0};
	uint32_t _last_in_seq{0};
	hrt_abstime _last_rx{0};

	int _to_shell_fd{-1};
	int _from_shell_fd{-1};
	int _task{-1};

	// stdin bytes accepted (ack'ed) but not yet fitting into the pipe
	uint8_t _in_pending[sizeof(px4_shell_input_s::data)] {};
	size_t _in_pending_len{0};

	// output chunk in flight
	uint8_t _chunk[sizeof(px4_shell_output_s::data)] {};
	size_t _chunk_len{0};
	uint32_t _chunk_seq{0};   // 0 = no chunk in flight
	uint32_t _out_seq{0};

	uORB::Publication<px4_shell_output_s> _output_pub{ORB_ID(px4_shell_output)};
};

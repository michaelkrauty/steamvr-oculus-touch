// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

#include "haptics.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#ifndef _WIN32
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include "cv1touch_shm.h"
#ifdef _WIN32
#include <aclapi.h>
#endif
#include "log.h"

namespace cv1t {

HapticCommand clamp_haptic(int hand, float d, float f, float a)
{
	HapticCommand c{hand, d, f, a};
	if (!std::isfinite(c.duration_s) || c.duration_s <= 0.0f)
		c.duration_s = 0.01f;
	if (c.duration_s < 0.001f)
		c.duration_s = 0.001f; // the command prints 4 decimals: shorter would read as 0
	if (c.duration_s > 10.0f)
		c.duration_s = 10.0f;
	if (!std::isfinite(c.frequency_hz) || c.frequency_hz <= 0.0f)
		c.frequency_hz = 320.0f;
	if (c.frequency_hz < 1.0f)
		c.frequency_hz = 1.0f; // printed with 1 decimal
	if (c.frequency_hz > 1000.0f)
		c.frequency_hz = 1000.0f;
	if (!std::isfinite(c.amplitude) || c.amplitude < 0.0f)
		c.amplitude = 0.0f;
	if (c.amplitude > 1.0f)
		c.amplitude = 1.0f;
	return c;
}

std::string haptic_line(const HapticCommand &c)
{
	char buf[96];
	snprintf(buf, sizeof buf, "haptic %s %.4f %.1f %.3f\n", c.hand == CV1T_HAND_LEFT ? "left" : "right", c.duration_s, c.frequency_hz, c.amplitude);
	return buf;
}

#ifdef _WIN32
static std::wstring widen(const std::string &s)
{
	const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
	std::wstring w(static_cast<size_t>(n), L'\0');
	MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
	return w;
}

static std::string narrow(const std::wstring &w)
{
	const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
	std::string s(static_cast<size_t>(n), '\0');
	WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
	return s;
}

/* cv1touchd's runtime directory: %LOCALAPPDATA%\cv1touch, else the temp directory's cv1touch. */
std::string HapticSender::default_socket_path()
{
	wchar_t buf[MAX_PATH + 1];
	DWORD n = GetEnvironmentVariableW(L"LOCALAPPDATA", buf, MAX_PATH + 1);
	if (n == 0 || n > MAX_PATH)
		n = GetTempPathW(MAX_PATH + 1, buf);
	std::wstring dir(buf, n <= MAX_PATH ? n : 0);
	if (!dir.empty() && dir.back() != L'\\' && dir.back() != L'/')
		dir += L'\\';
	return narrow(dir + L"cv1touch\\control.sock");
}

std::wstring control_pipe_name(const std::string &path)
{
	std::wstring name = L"\\\\.\\pipe\\cv1touch-";
	for (wchar_t c : widen(path))
		name += c == L'\\' ? L'/' : c;
	return name.size() <= 256 ? name : std::wstring();
}
#else
std::string HapticSender::default_socket_path()
{
	const char *rt = std::getenv("XDG_RUNTIME_DIR");
	std::string dir = rt && *rt ? rt : "/run/user/" + std::to_string(getuid());
	return dir + "/cv1touch/control.sock";
}
#endif

HapticSender::HapticSender(uint32_t timeout_ms) : control_(timeout_ms) {}

HapticSender::HapticSender(std::string socket_path, std::string fallback, uint32_t timeout_ms)
    : control_(std::move(socket_path), std::move(fallback), timeout_ms) {}

ControlClient::ControlClient(uint32_t timeout_ms) : ControlClient(HapticSender::default_socket_path(), {}, timeout_ms)
{
#ifndef _WIN32
	paths_[1] = container_socket_path(geteuid());
#endif
}

ControlClient::ControlClient(std::string path, std::string fallback, uint32_t timeout_ms)
    : paths_{std::move(path), std::move(fallback)}, timeout_ms_(timeout_ms) {}

#ifndef _WIN32
std::string container_socket_path(uint32_t uid)
{
	const char *base = "/dev/shm";
#ifdef CV1T_DRIVER_TEST
	// Default-constructor regressions use their own sockets, never the installed daemon.
	if (const char *fixture = std::getenv("CV1T_TEST_CONTROL_SHM_DIR"); fixture && *fixture)
		base = fixture;
#endif
	return std::string(base) + "/cv1touch-control-" + std::to_string(uid) + "/control.sock";
}

bool control_directory_is_private(const std::string &dir, uint32_t uid)
{
	struct stat st {};
	if (lstat(dir.c_str(), &st) != 0)
		return false;
	if (!S_ISDIR(st.st_mode) || st.st_uid != uid || (st.st_mode & 07777) != 0700) {
		errno = EACCES;
		return false;
	}
	return true;
}
#endif

HapticSender::~HapticSender() { stop(); }

void HapticSender::start()
{
	std::lock_guard<std::mutex> g(mu_);
	if (running_)
		return;
	running_ = true;
	worker_ = std::thread([this] {
		try {
			run();
		} catch (...) {
			cv1t_log("cv1touch: haptic worker stopped by an exception");
		}
	});
}

void HapticSender::stop()
{
	{
		std::lock_guard<std::mutex> g(mu_);
		running_ = false;
	}
	cv_.notify_all();
	if (worker_.joinable())
		worker_.join();
}

void HapticSender::submit(int hand, float d, float f, float a)
{
	if (hand < 0 || hand > 1)
		return;
	{
		std::lock_guard<std::mutex> g(mu_);
		cmd_[hand] = clamp_haptic(hand, d, f, a);
		pending_[hand] = true;
	}
	cv_.notify_one();
}

bool HapticSender::take(int hand, HapticCommand *out)
{
	std::lock_guard<std::mutex> g(mu_);
	if (!pending_[hand])
		return false;
	pending_[hand] = false;
	*out = cmd_[hand];
	return true;
}

bool HapticSender::take_warning(uint64_t now_ns)
{
	if (!warned_ || now_ns - last_warn_ns_ > 60'000'000'000ull) {
		warned_ = true;
		last_warn_ns_ = now_ns;
		return true;
	}
	return false;
}

/* A complete reply is one line; anything after it (or no newline at all) leaves the stream
 * out of step, so the caller drops the connection. */
static ControlResult finish_reply(const std::string &reply, std::string *reply_out)
{
	const size_t end = reply.find('\n');
	if (end == std::string::npos || end + 1 != reply.size() || reply.compare(0, 2, "ok") != 0)
		return ControlResult::failed;
	if (reply_out)
		*reply_out = reply;
	return ControlResult::ok;
}

#ifdef _WIN32
/* One overlapped read or write on the pipe, given up after ms. */
static bool pipe_io(HANDLE pipe, HANDLE event, bool write, void *buf, DWORD len, DWORD *moved, DWORD ms)
{
	OVERLAPPED ov{};
	ov.hEvent = event;
	ResetEvent(event);
	const BOOL done = write ? WriteFile(pipe, buf, len, nullptr, &ov) : ReadFile(pipe, buf, len, nullptr, &ov);
	if (!done && GetLastError() != ERROR_IO_PENDING)
		return false;
	if (WaitForSingleObject(event, ms) != WAIT_OBJECT_0) {
		CancelIoEx(pipe, &ov);
		GetOverlappedResult(pipe, &ov, moved, TRUE); // the buffer is in use until the cancel lands
		return false;
	}
	return GetOverlappedResult(pipe, &ov, moved, FALSE) != 0;
}

/* Pipe names are global, so another account could create the daemon's pipe first. The daemon
 * makes its user the owner of its pipe (src/platform/windows.rs, served_by): a pipe owned by
 * anyone else is not the daemon's. */
static bool owned_by_this_user(HANDLE pipe)
{
	HANDLE token = nullptr;
	if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token))
		return false;
	alignas(TOKEN_USER) unsigned char user[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE];
	DWORD size = 0;
	const bool have_user = GetTokenInformation(token, TokenUser, user, sizeof user, &size) != 0;
	CloseHandle(token);
	PSID owner = nullptr;
	PSECURITY_DESCRIPTOR descriptor = nullptr;
	if (!have_user || GetSecurityInfo(pipe, SE_KERNEL_OBJECT, OWNER_SECURITY_INFORMATION, &owner, nullptr, nullptr, nullptr,
					  &descriptor) != ERROR_SUCCESS)
		return false;
	const bool ours = EqualSid(owner, reinterpret_cast<TOKEN_USER *>(user)->User.Sid) != 0;
	LocalFree(descriptor);
	return ours;
}

/* The daemon's pipe, or INVALID_HANDLE_VALUE. */
static HANDLE open_control_pipe(const std::string &path, uint32_t timeout_ms)
{
	const std::wstring name = control_pipe_name(path);
	if (name.empty() || !timeout_ms)
		return INVALID_HANDLE_VALUE;
	auto open = [&] {
		// identification only: the server may check who we are, not act as us
		return CreateFileW(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
				   FILE_FLAG_OVERLAPPED | SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION, nullptr);
	};
	HANDLE pipe = open();
	// every instance busy for a moment: the daemon offers the next one as it accepts
	if (pipe == INVALID_HANDLE_VALUE && GetLastError() == ERROR_PIPE_BUSY && WaitNamedPipeW(name.c_str(), timeout_ms))
		pipe = open();
	if (pipe != INVALID_HANDLE_VALUE && !owned_by_this_user(pipe)) {
		CloseHandle(pipe);
		pipe = INVALID_HANDLE_VALUE;
	}
	return pipe;
}

static bool pipe_closed(DWORD error)
{
	return error == ERROR_NO_DATA || error == ERROR_BROKEN_PIPE || error == ERROR_PIPE_NOT_CONNECTED;
}

/* One request, one reply line; the 100 ms default keeps a stuck daemon from piling commands up. */
static ControlResult exchange_control_line(HANDLE pipe, HANDLE event, const std::string &line, uint32_t timeout_ms,
					   std::string *reply_out)
{
	DWORD moved = 0;
	if (!pipe_io(pipe, event, true, const_cast<char *>(line.data()), static_cast<DWORD>(line.size()), &moved, timeout_ms))
		return pipe_closed(GetLastError()) ? ControlResult::lost : ControlResult::failed;
	if (moved != line.size())
		return ControlResult::failed;
	// The request was written, so it may have been handled: from here any failure is final.
	std::string reply;
	const uint64_t deadline = cv1t_now_ns() + uint64_t(timeout_ms) * 1'000'000ull;
	char buf[256];
	while (reply.find('\n') == std::string::npos && reply.size() < 256) {
		const uint64_t now = cv1t_now_ns();
		if (now >= deadline || !pipe_io(pipe, event, false, buf, sizeof buf, &moved,
						static_cast<DWORD>((deadline - now + 999'999) / 1'000'000)) || !moved)
			return ControlResult::failed;
		reply.append(buf, moved);
	}
	return finish_reply(reply, reply_out);
}

bool send_control_line(const std::string &path, const std::string &line, uint32_t timeout_ms, std::string *reply)
{
	HANDLE pipe = open_control_pipe(path, timeout_ms);
	if (pipe == INVALID_HANDLE_VALUE)
		return false;
	HANDLE event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	const bool ok = event && exchange_control_line(pipe, event, line, timeout_ms, reply) == ControlResult::ok;
	if (event)
		CloseHandle(event);
	CloseHandle(pipe);
	return ok;
}
#else
static void report_long_control_path(const std::string &path, size_t limit)
{
	// The driver reads only XDG_RUNTIME_DIR (default_socket_path) and takes no options, so the
	// daemon's --runtime-dir is no remedy here.
	cv1t_log("cv1touch: SteamVR cannot reach cv1touchd: the path of its control socket is too long (%zu bytes; Linux allows at most %zu bytes), so haptics and base station updates are not delivered. The path is built from XDG_RUNTIME_DIR: start SteamVR and cv1touchd with a shorter one.",
		 path.size(), limit);
	// Bound each log call, without discarding a path larger than the logger's line buffer.
	for (size_t offset = 0; offset < path.size();) {
		size_t count = std::min<size_t>(384, path.size() - offset);
		if (offset + count < path.size()) {
			while (count && (static_cast<unsigned char>(path[offset + count]) & 0xc0) == 0x80)
				count--;
		}
		if (!count) // arbitrary non-UTF-8 path bytes must still make progress
			count = std::min<size_t>(384, path.size() - offset);
		cv1t_log("cv1touch: control socket path%s: %.*s", offset ? " (continued)" : "",
			 static_cast<int>(count), path.data() + offset);
		offset += count;
	}
}

/* Only an error from connect may select another endpoint. Once connected, a failed write or
 * reply does not say whether the command arrived, so it must never be sent a second time. */
static int connect_control_socket(const std::string &path, int *connect_error, uint32_t timeout_ms)
{
	*connect_error = 0;
	sockaddr_un addr{};
	if (path.size() >= sizeof addr.sun_path || !timeout_ms)
		return -1;
	const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (fd < 0)
		return -1;
	timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	addr.sun_family = AF_UNIX;
	std::strcpy(addr.sun_path, path.c_str());
	if (connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0) {
		*connect_error = errno;
		close(fd);
		return -1;
	}
	return fd;
}

/* One request, one reply line; the 100 ms default keeps a stuck daemon from piling commands up. */
static ControlResult exchange_control_line(int fd, const std::string &line, uint32_t timeout_ms,
					   std::string *reply_out)
{
	const ssize_t sent = send(fd, line.data(), line.size(), MSG_NOSIGNAL);
	if (sent < 0)
		return errno == EPIPE || errno == ECONNRESET ? ControlResult::lost : ControlResult::failed;
	if (sent != static_cast<ssize_t>(line.size()))
		return ControlResult::failed;
	// The request was written, so it may have been handled: from here any failure is final.
	std::string reply;
	const uint64_t deadline = cv1t_now_ns() + uint64_t(timeout_ms) * 1'000'000ull;
	char buf[256];
	while (reply.find('\n') == std::string::npos && reply.size() < 256) {
		const uint64_t now = cv1t_now_ns();
		pollfd p{fd, POLLIN, 0};
		if (now >= deadline || poll(&p, 1, static_cast<int>((deadline - now + 999'999) / 1'000'000)) <= 0)
			return ControlResult::failed;
		const ssize_t n = read(fd, buf, sizeof buf);
		if (n <= 0)
			return ControlResult::failed;
		reply.append(buf, static_cast<size_t>(n));
	}
	return finish_reply(reply, reply_out);
}

bool send_control_line(const std::string &path, const std::string &line, uint32_t timeout_ms, std::string *reply)
{
	int error = 0;
	const int fd = connect_control_socket(path, &error, timeout_ms);
	if (fd < 0)
		return false;
	const bool ok = exchange_control_line(fd, line, timeout_ms, reply) == ControlResult::ok;
	close(fd);
	return ok;
}
#endif

ControlClient::~ControlClient() { disconnect(); }

void ControlClient::disconnect()
{
#ifdef _WIN32
	if (event_)
		CloseHandle(event_);
	if (pipe_)
		CloseHandle(pipe_);
	pipe_ = event_ = nullptr;
#else
	if (fd_ >= 0)
		close(fd_);
	fd_ = -1;
#endif
}

/* The daemon keeps a connection open between requests and closes it after two idle seconds, so
 * a connection is reused only well within that. Only a write the peer refused as closed reports
 * the request lost and sends it again on a new connection; once it is written, a missing or
 * partial reply fails it and drops the connection, so no command is ever handled twice. */
ControlResult ControlClient::reuse(const std::string &line, std::string *reply)
{
	constexpr uint64_t reuse_ns = 1'500'000'000ull;
#ifdef _WIN32
	const bool open = pipe_ != nullptr;
#else
	const bool open = fd_ >= 0;
#endif
	if (!open)
		return ControlResult::lost;
	ControlResult r = ControlResult::lost;
	if (cv1t_now_ns() - used_ns_ < reuse_ns) {
#ifdef _WIN32
		r = exchange_control_line(pipe_, event_, line, timeout_ms_, reply);
#else
		r = exchange_control_line(fd_, line, timeout_ms_, reply);
#endif
	}
	if (r == ControlResult::ok)
		used_ns_ = cv1t_now_ns();
	else
		disconnect();
	return r;
}

bool ControlClient::send(const std::string &line, std::string *reply)
{
	if (const ControlResult r = reuse(line, reply); r != ControlResult::lost)
		return r == ControlResult::ok;
#ifdef _WIN32
	HANDLE pipe = open_control_pipe(paths_[0], timeout_ms_);
	if (pipe == INVALID_HANDLE_VALUE)
		return false;
	pipe_ = pipe;
	event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	if (!event_) {
		disconnect();
		return false;
	}
	used_ns_ = cv1t_now_ns();
	return reuse(line, reply) == ControlResult::ok;
#else
	path_too_long_ = false;
	for (unsigned attempt = 0; attempt < 2; attempt++) {
		const unsigned which = (last_ + attempt) % 2;
		const auto &path = paths_[which];
		if (path.empty())
			return false;
		constexpr size_t limit = sizeof(sockaddr_un{}.sun_path) - 1;
		if (path.size() > limit) {
			path_too_long_ = true;
			const unsigned warned = 1u << which;
			if (!(warned_long_paths_ & warned)) {
				report_long_control_path(path, limit);
				warned_long_paths_ |= warned;
			}
			return false;
		}
		int error = 0, fd = -1;
		if (which == 1 && !control_directory_is_private(path.substr(0, path.rfind('/')), geteuid())) {
			if (errno != ENOENT)
				return false;
			error = ENOENT; // a vanished cached directory can fail back; never connect without validation
		} else {
			fd = connect_control_socket(path, &error, timeout_ms_);
		}
		if (fd >= 0) {
			last_ = which;
			fd_ = fd;
			used_ns_ = cv1t_now_ns();
			return reuse(line, reply) == ControlResult::ok;
		}
		if (error != ENOENT && error != ECONNREFUSED)
			return false;
	}
	return false;
#endif
}

void HapticSender::run()
{
	for (;;) {
		{
			std::unique_lock<std::mutex> lk(mu_);
			cv_.wait(lk, [this] { return !running_ || pending_[0] || pending_[1]; });
			if (!running_)
				return;
		}
		for (int h = 0; h < 2; h++) {
			HapticCommand c{};
			if (!take(h, &c))
				continue;
			if (!control_.send(haptic_line(c))) {
#ifndef _WIN32
				if (control_.path_too_long())
					continue; // the client already named the rejected endpoint and its remedy
#endif
				if (take_warning(cv1t_now_ns())) {
					cv1t_log("cv1touch: haptic command not delivered to %s (daemon not running?)", control_.path().c_str());
				}
			}
		}
	}
}

} // namespace cv1t

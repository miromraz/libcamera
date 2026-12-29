/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * How the phone turns and lies, for the exposure and the autofocus
 */

#pragma once

#include <cmath>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

#include <libcamera/base/utils.h>

namespace libcamera::camss {

/*
 * The stock camera subscribes to the gyroscope itself, at 50 Hz, and once a
 * frame its focus library takes the length of the newest sample, whatever its
 * age (com.google.3abase.so 0x6864 and 0x64c8, libg3a_gaf_v2.so 0x12a5d8).
 * So does its exposure library, for the front camera as well (libg3a_gabc.so
 * 0x127048 and 0x124dd4).
 * The focus library takes the gravity along the optical axis in the same way.
 * On this phone both sensors are behind the Sensing Hub, and sunfish-imu
 * prints their samples: "g BOOTTIME_NS X Y Z", in rad/s, and "a ..." in m/s2.
 * The sensors are on only as long as that program runs.
 *
 * The Hub turns the samples into the axes of the phone: z points out of the
 * screen, so it is below 0 when the rear camera looks up.
 *
 * ponytail: Android computes its gravity from both sensors, the Hub has none.
 * At rest the accelerometer shows the same. It differs while the phone is
 * shaken; fuse the two here if the autofocus gets a rule that matters then.
 */
class Gyro
{
public:
	Gyro() = default;
	~Gyro() { stop(); }

	/* Without \a program, or without a sensor, there is just never a value. */
	bool start(const char *program = "/usr/bin/sunfish-imu")
	{
		stop();

		int fds[2];
		if (pipe2(fds, O_CLOEXEC))
			return false;
		fcntl(fds[0], F_SETFL, O_NONBLOCK);

		posix_spawn_file_actions_t files;
		posix_spawn_file_actions_init(&files);
		posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
		posix_spawn_file_actions_adddup2(&files, fds[1], STDOUT_FILENO);
		posix_spawn_file_actions_addopen(&files, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
#ifdef __GLIBC__
		/* It must not hold open what the application forgot to mark. */
		posix_spawn_file_actions_addclosefrom_np(&files, STDERR_FILENO + 1);
#endif

		/* Signals the application blocks must still stop the program. */
		posix_spawnattr_t attributes;
		posix_spawnattr_init(&attributes);
		sigset_t none;
		sigemptyset(&none);
		posix_spawnattr_setsigmask(&attributes, &none);
		posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGMASK);

		const char *args[] = { program, "--rate", "50", nullptr };
		if (posix_spawn(&pid_, program, &files, &attributes,
				const_cast<char **>(args), environ))
			pid_ = -1;

		posix_spawnattr_destroy(&attributes);
		posix_spawn_file_actions_destroy(&files);
		close(fds[1]);
		if (pid_ < 0) {
			close(fds[0]);
			return false;
		}
		fd_ = fds[0];
		return true;
	}

	void stop()
	{
		rate_ = gravity_ = NAN;
		text_.clear();
		if (pid_ < 0)
			return;

		/*
		 * SIGTERM lets it switch the sensors off, which takes a few ms.
		 * If it is gone already its number may be another program's.
		 */
		close(fd_);
		for (unsigned int i = 0; !waitpid(pid_, nullptr, WNOHANG); i++) {
			if (!i)
				kill(pid_, SIGTERM);
			else if (i == 100)
				kill(pid_, SIGKILL);
			usleep(2000);
		}
		pid_ = -1;
	}

	/* The length of the newest turn rate in rad/s, or NaN if there is none */
	float rate()
	{
		update();
		return rate_;
	}

	/* The newest gravity along the z axis in m/s2, or NaN if there is none */
	float gravity()
	{
		update();
		return gravity_;
	}

private:
	void update()
	{
		if (pid_ < 0)
			return;

		char data[4096];
		ssize_t size;
		while ((size = read(fd_, data, sizeof(data))) > 0)
			text_.append(data, size);

		size_t start = 0;
		for (size_t end; (end = text_.find('\n', start)) != std::string::npos; start = end + 1)
			parse(text_.c_str() + start);
		text_.erase(0, start);
		if (!size)
			stop();
	}

	void parse(const char *line)
	{
		if ((line[0] != 'g' && line[0] != 'a') || line[1] != ' ')
			return;

		/* Not sscanf(): the application's locale may want a decimal comma. */
		char *next = const_cast<char *>(line) + 2;
		float v[4];
		for (float &value : v) {
			const char *start = next;
			value = utils::strtod(start, &next);
			if (next == start || !std::isfinite(value))
				return;
		}
		if (line[0] == 'g')
			rate_ = std::hypot(v[1], v[2], v[3]);
		else
			gravity_ = v[3];
	}

	pid_t pid_ = -1;
	int fd_ = -1;
	std::string text_;
	float rate_ = NAN, gravity_ = NAN;
};

} /* namespace libcamera::camss */

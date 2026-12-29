/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * A process started by libcamera ends when the application is killed
 */

#include <array>
#include <iostream>
#include <poll.h>
#include <signal.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

#include "libcamera/internal/process.h"

#include "test.h"

using namespace libcamera;
using namespace std;

class ProcessOrphanTest : public Test
{
protected:
	int run()
	{
		int fds[2];
		if (pipe(fds))
			return TestFail;

		pid_t app = fork();
		if (!app) {
			/* The application: starts a process that holds the pipe, then is killed. */
			Process proc;
			std::array args{ string("child") };
			std::array keep{ fds[1] };
			if (proc.start(self(), args, keep))
				_exit(1);

			usleep(100000);
			raise(SIGKILL);
		}

		close(fds[1]);

		int status;
		if (waitpid(app, &status, 0) != app || !WIFSIGNALED(status)) {
			cerr << "failed to start process" << endl;
			return TestFail;
		}

		/* The end of file comes when nobody holds the other end any more. */
		struct pollfd pfd = { fds[0], POLLIN, 0 };
		if (poll(&pfd, 1, 2000) != 1) {
			cerr << "the process outlives the application" << endl;
			return TestFail;
		}

		return TestPass;
	}
};

int main(int argc, char **argv)
{
	if (argc == 2) {
		sleep(5);
		return 0;
	}

	ProcessOrphanTest test;
	test.setArgs(argc, argv);
	return test.execute();
}

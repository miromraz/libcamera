/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <fcntl.h>
#include <string>
#include <unistd.h>
#include <vector>

namespace libcamera::camss {

/* Diagnostic only. Own the bytes before IPA dispatch/requeue; write after stop.
 * No background writer, unbounded queue, or reference to a driver-owned plane.
 */
class StatsObserver
{
public:
	StatsObserver() = default;
	StatsObserver(const StatsObserver &) = delete;
	StatsObserver &operator=(const StatsObserver &) = delete;
	~StatsObserver() { if (dir_ >= 0) ::close(dir_); }
	bool enabled() const { return dir_ >= 0; }
	int start(const char *path)
	{
		if (enabled())
			return -EBUSY;
		if (!path || !*path)
			return 0;
		dir_ = ::open(path, O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW);
		if (dir_ < 0)
			return -errno;
		/* A retained claim makes each output directory single-use. A crash or
		 * output failure cannot leave an older successful manifest to reuse. */
		int claim = ::openat(dir_, "stats-observer.claim", O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
		if (claim < 0) {
			int ret = -errno;
			::close(dir_);
			dir_ = -1;
			return ret;
		}
		::close(claim);
		records_.clear();
		dropped_ = 0;
		invalid_ = 0;
		error_ = 0;
		return 0;
	}
	void record(uint32_t sequence, uint32_t cookie, uint64_t timestamp,
		    const uint8_t *data, size_t size)
	{
		if (!enabled())
			return;
		if (!data || !size || size > 512 * 1024) {
			++invalid_;
			error_ = -EINVAL;
			return;
		}
		if (records_.size() == 16) {
			++dropped_;
			return;
		}
		records_.push_back({ sequence, cookie, timestamp,
				     std::vector<uint8_t>(data, data + size) });
	}
	int finish()
	{
		if (!enabled())
			return 0;
		int ret = error_;
		std::string manifest = "{\"version\":1,\"stage\":\"before-ipa-dispatch\",\"dropped\":" +
			std::to_string(dropped_) + ",\"invalid\":" + std::to_string(invalid_) + ",\"records\":[";
		for (size_t i = 0; i < records_.size(); ++i) {
			const Record &r = records_[i];
			std::string name = "stats-" + std::to_string(i) + ".qcis";
			int result = write(name.c_str(), r.bytes.data(), r.bytes.size());
			if (result && !ret)
				ret = result;
			if (i)
				manifest += ",";
			manifest += "{\"file\":\"" + name + "\",\"sequence\":" + std::to_string(r.sequence) +
				",\"cookie\":" + std::to_string(r.cookie) + ",\"timestamp_ns\":" +
				std::to_string(r.timestamp) + ",\"bytesused\":" + std::to_string(r.bytes.size()) +
				",\"write_error\":" + std::to_string(result) + "}";
		}
		manifest += "],\"error\":" + std::to_string(ret) + "}\n";
		int result = write("stats-observer.json", reinterpret_cast<const uint8_t *>(manifest.data()), manifest.size());
		if (result && !ret)
			ret = result;
		::close(dir_);
		dir_ = -1;
		records_.clear();
		return ret;
	}
private:
	struct Record {
		uint32_t sequence, cookie;
		uint64_t timestamp;
		std::vector<uint8_t> bytes;
	};
	int write(const char *name, const uint8_t *data, size_t size)
	{
		int fd = ::openat(dir_, name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
		if (fd < 0)
			return -errno;
		int ret = 0;
		while (size) {
			ssize_t n = ::write(fd, data, size);
			if (n < 0 && errno == EINTR)
				continue;
			if (n <= 0) {
				ret = n < 0 ? -errno : -EIO;
				break;
			}
			data += n;
			size -= n;
		}
		if (::close(fd) && !ret)
			ret = -errno;
		return ret;
	}
	int dir_ = -1;
	int error_ = 0;
	uint64_t dropped_ = 0;
	uint64_t invalid_ = 0;
	std::vector<Record> records_;
};

} /* namespace libcamera::camss */

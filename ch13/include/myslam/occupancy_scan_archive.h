#pragma once

#include <Eigen/Core>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace myslam {

// Session-local backing store for camera-local depth measurements. The explicit
// format avoids serializing Eigen padding. This is not a SLAM checkpoint format:
// the caller retains the Record index and poses for the lifetime of the session.
// Like stdio itself, this object requires externally serialized access.
class OccupancyScanArchive {
 public:
    using Points = std::vector<Eigen::Vector3f>;
    struct Record {
        uint64_t offset = 0;
        uint64_t count = 0;
        int64_t stamp = 0;
    };

    explicit OccupancyScanArchive(std::string filename_prefix = "")
        : prefix_(std::move(filename_prefix)) {}

    ~OccupancyScanArchive() {
        if (file_) std::fclose(file_);
    }
    OccupancyScanArchive(const OccupancyScanArchive&) = delete;
    OccupancyScanArchive& operator=(const OccupancyScanArchive&) = delete;

    Record Append(int64_t stamp, const Points& points) {
        if (write_failed_) Fail("append", "archive has an earlier write failure");
        Open();
        if (points.size() > (std::numeric_limits<uint64_t>::max() -
                             bytes_ - kRecordBytes) / kPointBytes ||
            points.size() > std::numeric_limits<size_t>::max() / kPointBytes) {
            Fail("append", "point count overflows archive size");
        }
        const uint64_t end = bytes_ + kRecordBytes +
                             static_cast<uint64_t>(points.size()) * kPointBytes;
        if (end > static_cast<uint64_t>(std::numeric_limits<off_t>::max()))
            Fail("append", "archive exceeds seekable file size");
        // A preceding Read changes stdio direction and its position. Seek to
        // the committed end explicitly before every append.
        CheckFileSize(bytes_, "append");
        Seek(bytes_, "append seek");
        const Record record{bytes_, static_cast<uint64_t>(points.size()), stamp};
        std::vector<float> xyz;
        xyz.reserve(points.size() * 3);
        for (const auto& point : points) {
            xyz.push_back(point.x());
            xyz.push_back(point.y());
            xyz.push_back(point.z());
        }
        Write(&stamp, sizeof(stamp), "append timestamp");
        Write(&record.count, sizeof(record.count), "append point count");
        if (!xyz.empty()) Write(xyz.data(), xyz.size() * sizeof(float), "append points");
        if (std::fflush(file_) != 0) {
            write_failed_ = true;
            FailErrno("flush appended scan");
        }
        bytes_ = end;
        return record;
    }

    Points Read(const Record& record) const {
        if (!file_) Fail("read", "archive has not been opened");
        if (record.offset < kHeaderBytes || record.offset > bytes_ ||
            bytes_ - record.offset < kRecordBytes ||
            record.count > (bytes_ - record.offset - kRecordBytes) / kPointBytes ||
            record.count > std::numeric_limits<size_t>::max() / kPointBytes) {
            Fail("read", "record index is outside the committed archive");
        }
        const uint64_t end = record.offset + kRecordBytes + record.count * kPointBytes;
        CheckFileSize(end, "read");
        ValidateHeader();
        Seek(record.offset, "read seek");
        int64_t stamp;
        uint64_t count;
        ReadBytes(&stamp, sizeof(stamp), "read timestamp");
        ReadBytes(&count, sizeof(count), "read point count");
        if (stamp != record.stamp || count != record.count)
            Fail("read", "record timestamp or point count does not match its index");
        std::vector<float> xyz(static_cast<size_t>(count) * 3);
        if (!xyz.empty()) ReadBytes(xyz.data(), xyz.size() * sizeof(float), "read points");
        Points points;
        points.reserve(static_cast<size_t>(count));
        for (size_t i = 0; i < xyz.size(); i += 3)
            points.emplace_back(xyz[i], xyz[i + 1], xyz[i + 2]);
        return points;
    }

    uint64_t bytes() const { return bytes_; }
    // Empty for an unopened archive or an anonymous temporary archive.
    std::string path() const { return path_; }

 private:
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "The scan archive requires IEEE-754 float32");
    static_assert(sizeof(off_t) >= 8, "The scan archive requires 64-bit file offsets");
    static constexpr uint64_t kHeaderBytes = 24;
    static constexpr uint64_t kRecordBytes = 16;
    static constexpr uint64_t kPointBytes = 12;

    std::string Description() const {
        if (!path_.empty()) return path_;
        return prefix_.empty() ? "<anonymous temporary archive>" : prefix_;
    }
    [[noreturn]] void Fail(const char* operation, const std::string& detail) const {
        throw std::runtime_error(std::string("Occupancy scan archive ") + operation +
                                 " [" + Description() + "]: " + detail);
    }
    [[noreturn]] void FailErrno(const char* operation) const {
        const int error = errno;
        Fail(operation, error ? std::strerror(error) : "stdio operation failed");
    }

    void Open() {
        if (file_) return;
        if (prefix_.empty()) {
            file_ = std::tmpfile();
            if (!file_) FailErrno("open temporary file");
        } else {
            std::string pattern = prefix_ + ".XXXXXX";
            std::vector<char> filename(pattern.begin(), pattern.end());
            filename.push_back('\0');
            const int fd = ::mkstemp(filename.data());
            if (fd < 0) FailErrno("create file");
            path_ = filename.data();
            file_ = ::fdopen(fd, "w+b");
            if (!file_) {
                const int error = errno;
                ::close(fd);
                ::unlink(path_.c_str());
                errno = error;
                FailErrno("open created file");
            }
        }
        const char magic[8] = {'M', 'Y', 'S', 'L', 'S', 'C', 'A', 'N'};
        const uint32_t version = 1, endian = 0x01020304, scalar_bytes = 4, reserved = 0;
        Write(magic, sizeof(magic), "write file header");
        Write(&version, sizeof(version), "write version");
        Write(&endian, sizeof(endian), "write byte order");
        Write(&scalar_bytes, sizeof(scalar_bytes), "write scalar size");
        Write(&reserved, sizeof(reserved), "write reserved header");
        if (std::fflush(file_) != 0) {
            write_failed_ = true;
            FailErrno("flush file header");
        }
        bytes_ = kHeaderBytes;
    }

    void ValidateHeader() const {
        Seek(0, "read header seek");
        char magic[8];
        uint32_t version, endian, scalar_bytes, reserved;
        ReadBytes(magic, sizeof(magic), "read file header");
        ReadBytes(&version, sizeof(version), "read version");
        ReadBytes(&endian, sizeof(endian), "read byte order");
        ReadBytes(&scalar_bytes, sizeof(scalar_bytes), "read scalar size");
        ReadBytes(&reserved, sizeof(reserved), "read reserved header");
        const char expected[8] = {'M', 'Y', 'S', 'L', 'S', 'C', 'A', 'N'};
        if (std::memcmp(magic, expected, sizeof(expected)) != 0 || version != 1 ||
            endian != 0x01020304 || scalar_bytes != 4 || reserved != 0)
            Fail("read header", "unsupported or corrupt archive header");
    }

    void CheckFileSize(uint64_t minimum, const char* operation) const {
        struct stat status;
        if (::fstat(::fileno(file_), &status) != 0) FailErrno(operation);
        if (status.st_size < 0 || static_cast<uint64_t>(status.st_size) < minimum)
            Fail(operation, "short read: archive file was truncated");
    }
    void Seek(uint64_t offset, const char* operation) const {
        if (offset > static_cast<uint64_t>(std::numeric_limits<off_t>::max()))
            Fail(operation, "offset exceeds seekable file size");
        if (::fseeko(file_, static_cast<off_t>(offset), SEEK_SET) != 0)
            FailErrno(operation);
    }
    void Write(const void* data, size_t bytes, const char* operation) {
        if (std::fwrite(data, 1, bytes, file_) != bytes) {
            write_failed_ = true;
            FailErrno(operation);
        }
    }
    void ReadBytes(void* data, size_t bytes, const char* operation) const {
        if (std::fread(data, 1, bytes, file_) != bytes) {
            if (std::ferror(file_)) FailErrno(operation);
            Fail(operation, "short read at end of archive");
        }
    }

    std::string prefix_, path_;
    FILE* file_ = nullptr;
    uint64_t bytes_ = 0;
    bool write_failed_ = false;
};

}  // namespace myslam

#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include "myslam/occupancy_scan_archive.h"

namespace {
using Archive = myslam::OccupancyScanArchive;

struct TemporaryDirectory {
    TemporaryDirectory() {
        char pattern[] = "/tmp/ch13-scan-archive-test.XXXXXX";
        char* result = ::mkdtemp(pattern);
        if (!result) throw std::runtime_error("Cannot create archive test directory");
        path = result;
    }
    ~TemporaryDirectory() { ::rmdir(path.c_str()); }
    std::string path;
};

void ExpectPointsEqual(const Archive::Points& actual, const Archive::Points& expected) {
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t i = 0; i < actual.size(); ++i) {
        for (int axis = 0; axis < 3; ++axis) {
            const float a = actual[i][axis], b = expected[i][axis];
            // Bit equality also checks signed zero and exceptional sensor values.
            EXPECT_EQ(std::memcmp(&a, &b, sizeof(float)), 0)
                << "point " << i << ", axis " << axis;
        }
    }
}

TEST(OccupancyScanArchive, OpensLazilyAndRoundTripsEmptyScan) {
    Archive archive;
    EXPECT_EQ(archive.bytes(), 0u);
    EXPECT_TRUE(archive.path().empty());
    const auto empty = archive.Append(123456789, {});
    EXPECT_EQ(empty.stamp, 123456789);
    EXPECT_EQ(empty.count, 0u);
    EXPECT_GT(empty.offset, 0u);
    EXPECT_EQ(archive.bytes(), empty.offset + 16);
    EXPECT_TRUE(archive.Read(empty).empty());
    EXPECT_TRUE(archive.path().empty());
}

TEST(OccupancyScanArchive, PreservesFloatBitsAcrossRandomReadsAndFurtherAppends) {
    Archive archive;
    const Archive::Points first{{0.0f, -0.0f, 1.0f},
                                {1.25f, -9.125f, std::numeric_limits<float>::denorm_min()},
                                {std::numeric_limits<float>::infinity(),
                                 -std::numeric_limits<float>::infinity(),
                                 std::numeric_limits<float>::quiet_NaN()}};
    const Archive::Points second{{-1.0e20f, 1.0e-20f, 1.234567f}};
    Archive::Points third;
    for (int i = 0; i < 2000; ++i) third.emplace_back(i * 0.123f, -i * 2.0f, i % 7);
    const auto a = archive.Append(-17, first);
    const auto b = archive.Append(999999999999LL, second);
    const uint64_t after_two = archive.bytes();
    ExpectPointsEqual(archive.Read(b), second);
    ExpectPointsEqual(archive.Read(a), first);
    EXPECT_EQ(archive.bytes(), after_two);
    const auto c = archive.Append(1000000000000LL, third);
    EXPECT_EQ(c.offset, after_two);
    EXPECT_EQ(archive.bytes(), c.offset + 16 + third.size() * 12);
    ExpectPointsEqual(archive.Read(c), third);
    ExpectPointsEqual(archive.Read(a), first);
    ExpectPointsEqual(archive.Read(b), second);
    ExpectPointsEqual(archive.Read(c), third);
}

TEST(OccupancyScanArchive, CreatesExclusiveNamedFilesAndRetainsThemOnClose) {
    TemporaryDirectory directory;
    std::string first_path, second_path;
    {
        Archive first(directory.path + "/scans");
        Archive second(directory.path + "/scans");
        EXPECT_TRUE(first.path().empty());
        first.Append(1, {{1, 2, 3}});
        second.Append(2, {{4, 5, 6}});
        first_path = first.path();
        second_path = second.path();
        EXPECT_NE(first_path, second_path);
        EXPECT_EQ(first_path.find(directory.path + "/scans."), 0u);
        struct stat status;
        ASSERT_EQ(::stat(first_path.c_str(), &status), 0);
        EXPECT_EQ(static_cast<uint64_t>(status.st_size), first.bytes());
    }
    EXPECT_EQ(::access(first_path.c_str(), F_OK), 0);
    EXPECT_EQ(::access(second_path.c_str(), F_OK), 0);
    EXPECT_EQ(::unlink(first_path.c_str()), 0);
    EXPECT_EQ(::unlink(second_path.c_str()), 0);
}

TEST(OccupancyScanArchive, ReportsBadDirectoryWithOperationAndPath) {
    TemporaryDirectory directory;
    const std::string prefix = directory.path + "/missing/scans";
    Archive archive(prefix);
    EXPECT_EQ(archive.bytes(), 0u);
    try {
        archive.Append(1, {{1, 2, 3}});
        FAIL() << "Expected missing-directory failure";
    } catch (const std::runtime_error& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("create file"), std::string::npos);
        EXPECT_NE(message.find(prefix), std::string::npos);
    }
}

TEST(OccupancyScanArchive, RejectsTruncationEvenAfterEarlierBufferedRead) {
    TemporaryDirectory directory;
    Archive archive(directory.path + "/scans");
    const auto a = archive.Append(1, {{1, 2, 3}});
    const auto b = archive.Append(2, {{4, 5, 6}, {7, 8, 9}});
    ASSERT_EQ(archive.Read(b).size(), 2u);
    ASSERT_EQ(::truncate(archive.path().c_str(), static_cast<off_t>(archive.bytes() - 1)), 0);
    try {
        archive.Read(b);
        FAIL() << "Expected truncated-archive failure";
    } catch (const std::runtime_error& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("short read"), std::string::npos);
        EXPECT_NE(message.find(archive.path()), std::string::npos);
    }
    ExpectPointsEqual(archive.Read(a), {{1, 2, 3}});
    EXPECT_THROW(archive.Append(3, {{10, 11, 12}}), std::runtime_error);
    EXPECT_EQ(::unlink(archive.path().c_str()), 0);
}

TEST(OccupancyScanArchive, RejectsInvalidRecordIndex) {
    Archive archive;
    EXPECT_THROW(archive.Read({}), std::runtime_error);
    auto record = archive.Append(43, {{1, 2, 3}});
    auto incorrect = record;
    incorrect.stamp = 44;
    EXPECT_THROW(archive.Read(incorrect), std::runtime_error);
    incorrect = record;
    incorrect.count = std::numeric_limits<uint64_t>::max();
    EXPECT_THROW(archive.Read(incorrect), std::runtime_error);
    incorrect = record;
    incorrect.offset = std::numeric_limits<uint64_t>::max();
    EXPECT_THROW(archive.Read(incorrect), std::runtime_error);
}
}  // namespace

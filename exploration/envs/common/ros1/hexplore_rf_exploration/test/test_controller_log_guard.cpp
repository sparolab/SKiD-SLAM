#include <gtest/gtest.h>
#include <ios>
#include <ostream>
#include <streambuf>
#include "hexplore_rf_exploration/controller_log_guard.hpp"

namespace {
namespace guard = hexplore_rf_exploration::controller_log;

// Virtual positions avoid allocating or writing 128 MiB merely to test a gate.
class PositionBuffer : public std::streambuf {
 public:
  std::streamoff position{0};
  int position_queries{0};
 protected:
  pos_type seekoff(off_type, std::ios_base::seekdir, std::ios_base::openmode) override {
    ++position_queries;
    return pos_type(position);
  }
};

class FailedWriteBuffer : public std::streambuf {
 protected:
  int_type overflow(int_type) override { return traits_type::eof(); }
  int sync() override { return -1; }
};

TEST(ControllerLogGuard, DefaultPreservesStrictSizeBoundary) {
  PositionBuffer buffer;
  std::ostream stream(&buffer);
  for (const auto bytes : {std::streamoff(0), guard::kSizeStopBytes - 1, guard::kSizeStopBytes}) {
    buffer.position = bytes;
    EXPECT_FALSE(guard::stopRequired(stream));
  }
  buffer.position = guard::kSizeStopBytes + 1;
  EXPECT_TRUE(guard::stopRequired(stream));
}

TEST(ControllerLogGuard, ExplicitEnabledMatchesDefault) {
  PositionBuffer buffer;
  std::ostream stream(&buffer);
  buffer.position = guard::kSizeStopBytes + 1;
  EXPECT_TRUE(guard::stopRequired(stream, true));
}

TEST(ControllerLogGuard, DisabledDoesNotQueryOrStopOnSize) {
  PositionBuffer buffer;
  std::ostream stream(&buffer);
  buffer.position = guard::kSizeStopBytes * 32;
  EXPECT_FALSE(guard::stopRequired(stream, false));
  EXPECT_EQ(buffer.position_queries, 0);
}

TEST(ControllerLogGuard, StreamFailureRemainsTerminalInBothModes) {
  for (bool enabled : {false, true}) {
    PositionBuffer buffer;
    std::ostream stream(&buffer);
    stream.setstate(std::ios::badbit);
    EXPECT_TRUE(guard::stopRequired(stream, enabled));
    EXPECT_EQ(buffer.position_queries, 0);
    stream.clear(std::ios::failbit);
    EXPECT_TRUE(guard::stopRequired(stream, enabled));
  }
}

TEST(ControllerLogGuard, ActualWriteFailureRemainsTerminalInBothModes) {
  for (bool enabled : {false, true}) {
    FailedWriteBuffer buffer;
    std::ostream stream(&buffer);
    stream << "event\n";
    stream.flush();
    ASSERT_FALSE(stream.good());
    EXPECT_TRUE(guard::stopRequired(stream, enabled));
  }
}
TEST(ControllerLogGuard, UntilMergedSuspendsOnlyDiagnosticFileAtCapacity) {
  PositionBuffer buffer;std::ostream stream(&buffer);
  buffer.position=guard::kSizeStopBytes;
  EXPECT_EQ(guard::Action::Continue,guard::action(stream,true,true));
  buffer.position=guard::kSizeStopBytes+1;
  EXPECT_EQ(guard::Action::SuspendDiagnosticFile,guard::action(stream,true,true));
  EXPECT_EQ(guard::Action::SuspendDiagnosticFile,guard::action(stream,false,true));
  EXPECT_EQ(guard::Action::StopController,guard::action(stream,true,false));
  EXPECT_EQ(guard::Action::Continue,guard::action(stream,false,false));
}
TEST(ControllerLogGuard, UntilMergedIOFailureCannotStopController) {
  FailedWriteBuffer buffer;std::ostream stream(&buffer);
  stream << "event\n";stream.flush();ASSERT_FALSE(stream.good());
  EXPECT_EQ(guard::Action::SuspendDiagnosticFile,guard::action(stream,true,true));
  EXPECT_EQ(guard::Action::SuspendDiagnosticFile,guard::action(stream,false,true));
  EXPECT_EQ(guard::Action::StopController,guard::action(stream,false,false));
}
}  // namespace

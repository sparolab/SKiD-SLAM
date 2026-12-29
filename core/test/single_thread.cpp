// The tests compare transcripts exactly: KISS-Matcher's TBB and OpenMP loops (and small_gicp, gicp_num_threads 1 in
// the configs) run on one thread, so a run gives the same numbers every time.
#include <tbb/global_control.h>

extern "C" void omp_set_num_threads(int);

namespace {
struct SingleThread
{
    tbb::global_control tbb_threads{tbb::global_control::max_allowed_parallelism, 1};
    SingleThread() { omp_set_num_threads(1); }
};
const SingleThread single_thread;
}  // namespace

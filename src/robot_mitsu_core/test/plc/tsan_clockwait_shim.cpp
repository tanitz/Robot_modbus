// test/plc/tsan_clockwait_shim.cpp - ThreadSanitizer builds only; empty otherwise.
//
// libstdc++ 11 implements condition_variable::wait_until(steady_clock) with
// pthread_cond_clockwait(), which the libtsan of GCC 11 does not intercept:
// TSan then believes that a thread waiting on a condition variable still
// HOLDS the mutex and reports "double lock of a mutex" plus a data race for
// everything that mutex protects (79 false reports in the plc tests).
// This shim routes the call through pthread_cond_timedwait(), which TSan does
// intercept. Build with
//   --cmake-args -DRMC_LOWER_REAL=OFF "-DCMAKE_CXX_FLAGS=-fsanitize=thread -g -O1"
//                "-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=thread"
#if defined(__SANITIZE_THREAD__)

#include <pthread.h>
#include <time.h>

extern "C" int pthread_cond_clockwait(pthread_cond_t* cond, pthread_mutex_t* mutex, clockid_t clock,
                                      const struct timespec* abstime) {
  struct timespec now_clock {};
  struct timespec now_real {};
  clock_gettime(clock, &now_clock);
  clock_gettime(CLOCK_REALTIME, &now_real);
  // the same deadline on the realtime clock (the default clock of a condition variable)
  long long ns = (static_cast<long long>(abstime->tv_sec) - now_clock.tv_sec) * 1000000000LL +
                 (abstime->tv_nsec - now_clock.tv_nsec);
  if (ns < 0) ns = 0;
  ns += static_cast<long long>(now_real.tv_sec) * 1000000000LL + now_real.tv_nsec;
  struct timespec real {};
  real.tv_sec = static_cast<time_t>(ns / 1000000000LL);
  real.tv_nsec = static_cast<long>(ns % 1000000000LL);
  return pthread_cond_timedwait(cond, mutex, &real);
}

#endif  // __SANITIZE_THREAD__

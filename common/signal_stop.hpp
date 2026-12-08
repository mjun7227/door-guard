#ifndef MEP_COMMON_SIGNAL_STOP_HPP_
#define MEP_COMMON_SIGNAL_STOP_HPP_

#include <csignal>

namespace {
volatile sig_atomic_t g_stop_requested = 0;

void StopSignalHandler(int) {
    g_stop_requested = 1;
}
}

inline bool InstallStopHandler() {
    struct sigaction action {};
    action.sa_handler = StopSignalHandler;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;

    return sigaction(SIGINT, &action, nullptr) == 0 &&
           sigaction(SIGTERM, &action, nullptr) == 0;
}

inline bool StopRequested() {
    return g_stop_requested != 0;
}

#endif

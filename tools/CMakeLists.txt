# SPDX-License-Identifier: GPL-3.0-or-later
# Developer tool: the signal engine on the command line.
qt_add_executable(sdrint-probe sdrint_probe.cpp)
target_link_libraries(sdrint-probe PRIVATE sdrint_core)

# records the transmissions on one channel, and tells what they look like
qt_add_executable(burst-capture burst_capture.cpp)
target_link_libraries(burst-capture PRIVATE sdrint_core)

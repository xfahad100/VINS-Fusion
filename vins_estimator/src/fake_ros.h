#pragma once

#include "navbridge/session_log.hpp"
#include <assert.h>
#include <cstdio>
#include <iostream>
#include <sstream>

// Console output is unchanged (journald still receives it). Every ROS_WARN/ROS_INFO message is ALSO written,
// with a timestamp, to this process's session log file (see navbridge/session_log.hpp). Before the session log
// has been started, or if it is disabled, the extra write is a no-op.
#define ROS_WARN(...) \
do { \
    printf(__VA_ARGS__); \
    ::navbridge::logf(::navbridge::LogLevel::Warn, "vins", __VA_ARGS__); \
} while (0)
#define ROS_INFO(...) \
do { \
    printf(__VA_ARGS__); \
    ::navbridge::logf(::navbridge::LogLevel::Info, "vins", __VA_ARGS__); \
} while (0)
#define ROS_DEBUG(...)
#define ROS_INFO_STREAM(args) \
do { \
    std::ostringstream ros_stream_text_; \
    ros_stream_text_ << args; \
    std::cout << ros_stream_text_.str() << "\n"; \
    ::navbridge::log_line(::navbridge::LogLevel::Info, "vins", ros_stream_text_.str()); \
} while (0)
#define ROS_WARN_STREAM(args) \
do { \
    std::ostringstream ros_stream_text_; \
    ros_stream_text_ << args; \
    std::cout << ros_stream_text_.str() << "\n"; \
    ::navbridge::log_line(::navbridge::LogLevel::Warn, "vins", ros_stream_text_.str()); \
} while (0)
#define ROS_DEBUG_STREAM(args) std::cout << args << "\n"
#define ROS_ASSERT(cond) \
do { \
    if (!(cond)) { \
        printf("ASSERTION FAILED\n\tfile = %s\n\tline = %d\n\tcond = %s\n", __FILE__, __LINE__, #cond); \
        ::navbridge::logf(::navbridge::LogLevel::Error, "vins", "ASSERTION FAILED file=%s line=%d cond=%s", __FILE__, __LINE__, #cond); \
        ::navbridge::session_log().flush(500); \
        assert(false); \
    } \
} while (0)
#define ROS_BREAK() \
do { \
     printf("BREAKPOINT HIT\n\tfile = %s\n\tline=%d\n", __FILE__, __LINE__); \
     ::navbridge::logf(::navbridge::LogLevel::Error, "vins", "BREAKPOINT HIT file=%s line=%d", __FILE__, __LINE__); \
     ::navbridge::session_log().flush(500); \
     assert(false); \
} while (0)

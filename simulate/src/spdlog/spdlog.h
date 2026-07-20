#pragma once

#include <iostream>
#include <sstream>
#include <string>
#include <utility>

namespace spdlog {
namespace detail {

inline void AppendFormatted(std::ostringstream& out, const std::string& fmt) {
  out << fmt;
}

template <typename T, typename... Rest>
void AppendFormatted(std::ostringstream& out, const std::string& fmt, T&& value,
                     Rest&&... rest) {
  std::size_t pos = fmt.find("{}");
  if (pos == std::string::npos) {
    out << fmt;
    return;
  }

  out << fmt.substr(0, pos);
  out << std::forward<T>(value);
  AppendFormatted(out, fmt.substr(pos + 2), std::forward<Rest>(rest)...);
}

template <typename... Args>
void Log(std::ostream& stream, const char* level, const std::string& fmt,
         Args&&... args) {
  std::ostringstream out;
  out << "[" << level << "] ";
  AppendFormatted(out, fmt, std::forward<Args>(args)...);
  stream << out.str() << std::endl;
}

}  // namespace detail

template <typename... Args>
void warn(const std::string& fmt, Args&&... args) {
  detail::Log(std::cerr, "warn", fmt, std::forward<Args>(args)...);
}

template <typename... Args>
void info(const std::string& fmt, Args&&... args) {
  detail::Log(std::cout, "info", fmt, std::forward<Args>(args)...);
}

}  // namespace spdlog

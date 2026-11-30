#pragma once

#include <cstddef>
#include <deque>
#include <stdexcept>

namespace rf2o {

template<typename T>
std::size_t enqueueBoundedScan(std::deque<T>& queue, const T& scan, std::size_t capacity)
{
  if (capacity == 0) {
    throw std::invalid_argument("RF2O scan queue capacity must be positive.");
  }

  std::size_t dropped_count = 0;
  if (queue.size() >= capacity) {
    dropped_count = queue.size();
    queue.clear();
  }
  queue.push_back(scan);
  return dropped_count;
}

}  // namespace rf2o

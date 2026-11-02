#pragma once
#include <stddef.h>
#include <cstring>
#include <deque>
#include <vector>

struct TestQueue
{
  size_t capacity;
  size_t itemSize;
  std::deque<std::vector<unsigned char>> items;
};
using QueueHandle_t = TestQueue *;
inline QueueHandle_t xQueueCreate(size_t capacity, size_t itemSize)
{
  return new TestQueue{capacity, itemSize, {}};
}
inline void vQueueDelete(QueueHandle_t queue) { delete queue; }
inline int xQueueSend(QueueHandle_t queue, const void *item, int)
{
  if (queue->items.size() == queue->capacity) return 0;
  const auto *bytes = static_cast<const unsigned char *>(item);
  queue->items.emplace_back(bytes, bytes + queue->itemSize);
  return 1;
}
inline int xQueueReceive(QueueHandle_t queue, void *item, int)
{
  if (queue->items.empty()) return 0;
  std::memcpy(item, queue->items.front().data(), queue->itemSize);
  queue->items.pop_front();
  return 1;
}

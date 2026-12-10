// Temporary observation-goal deferrals for the car adapter. Frontier search stays upstream.
#ifndef EXPLORE_RETRY_QUEUE_H_
#define EXPLORE_RETRY_QUEUE_H_

#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <vector>

namespace explore
{
class RetryQueue
{
public:
  void defer(const geometry_msgs::msg::Point& point, double now, double radius)
  {
    auto found = std::find_if(entries_.begin(), entries_.end(),
        [&](const Entry& e) { return near(e.point, point, radius); });
    if (found == entries_.end()) {
      if (entries_.size() >= 256) entries_.erase(entries_.begin());
      entries_.push_back({point, 0, 0});
      found = entries_.end() - 1;
    }
    found->attempts = std::min(found->attempts + 1, 4u);
    found->until = now + std::min(30.0, 5.0 * (1u << (found->attempts - 1)));
  }

  bool contains(const geometry_msgs::msg::Point& point, double now, double radius) const
  {
    return std::any_of(entries_.begin(), entries_.end(), [&](const Entry& e) {
      return e.until > now && near(e.point, point, radius);
    });
  }

  size_t size(double now) const
  {
    return std::count_if(entries_.begin(), entries_.end(),
        [now](const Entry& e) { return e.until > now; });
  }

  double retryAfter(double now) const
  {
    double delay = 30.0;
    bool waiting = false;
    for (const auto& e : entries_) {
      if (e.until <= now) continue;
      delay = std::min(delay, e.until - now);
      waiting = true;
    }
    return waiting ? delay : 0.0;
  }

  void clear() { entries_.clear(); }

private:
  struct Entry {
    geometry_msgs::msg::Point point;
    unsigned attempts;
    double until;
  };
  static bool near(const geometry_msgs::msg::Point& a,
                   const geometry_msgs::msg::Point& b, double radius)
  {
    return std::hypot(a.x - b.x, a.y - b.y) <= radius;
  }
  std::vector<Entry> entries_;
};
}  // namespace explore
#endif

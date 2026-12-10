#include <gtest/gtest.h>
#include <explore/retry_queue.h>

geometry_msgs::msg::Point point(double x, double y)
{
  geometry_msgs::msg::Point p;
  p.x = x; p.y = y;
  return p;
}

TEST(FrontierRetry, FailureExpiresAndDoesNotExcludeUnrelatedFrontier)
{
  explore::RetryQueue queue;
  queue.defer(point(1, 2), 100, .25);
  EXPECT_TRUE(queue.contains(point(1.05, 2), 104.9, .25));
  EXPECT_FALSE(queue.contains(point(2, 2), 101, .25));
  EXPECT_FALSE(queue.contains(point(1, 2), 105, .25));
  EXPECT_EQ(queue.size(105), 0u);
}

TEST(FrontierRetry, RepeatedFailuresBackOffToBoundedDelay)
{
  explore::RetryQueue queue;
  const auto goal = point(1, 2);
  double now = 100;
  for (double expected : {5., 10., 20., 30., 30.}) {
    queue.defer(goal, now, .25);
    EXPECT_DOUBLE_EQ(queue.retryAfter(now), expected);
    now += expected;
    EXPECT_FALSE(queue.contains(goal, now, .25));
  }
}

TEST(FrontierRetry, ExplicitResumeCanDiscardPreviousMapDecisions)
{
  explore::RetryQueue queue;
  queue.defer(point(1, 2), 100, .25);
  queue.clear();
  EXPECT_FALSE(queue.contains(point(1, 2), 101, .25));
  EXPECT_EQ(queue.size(101), 0u);
  queue.defer(point(1, 2), 101, .25);
  EXPECT_DOUBLE_EQ(queue.retryAfter(101), 5);
}

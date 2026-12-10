#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <vector>

#include <explore/costmap_updates.h>

namespace
{
using Update = map_msgs::msg::OccupancyGridUpdate;

Update rectangle(int x, int y, unsigned width, unsigned height,
                 std::vector<int8_t> values)
{
  Update update;
  update.x = x;
  update.y = y;
  update.width = width;
  update.height = height;
  update.data = std::move(values);
  return update;
}

unsigned char identity(unsigned char value) { return value; }

void expectUntouched(const nav2_costmap_2d::Costmap2D& map)
{
  for (unsigned y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned x = 0; x < map.getSizeInCellsX(); ++x) {
      EXPECT_EQ(map.getCost(x, y), 7);
    }
  }
}
}  // namespace

TEST(CostmapUpdates, RightClippingKeepsOriginalSourceStride)
{
  nav2_costmap_2d::Costmap2D map(4, 3, 1.0, 0, 0, 7);
  const auto update = rectangle(3, 0, 3, 3, {10, 11, 12, 20, 21, 22, 30, 31, 32});
  ASSERT_TRUE(explore::applyPartialMap(map, update, identity));
  EXPECT_EQ(map.getCost(3, 0), 10);
  EXPECT_EQ(map.getCost(3, 1), 20);
  EXPECT_EQ(map.getCost(3, 2), 30);
  EXPECT_EQ(map.getCost(2, 1), 7);
}

TEST(CostmapUpdates, BottomClippingAndTranslationPreserveUnknownCells)
{
  nav2_costmap_2d::Costmap2D map(4, 3, 1.0, 0, 0, 7);
  const auto update = rectangle(1, 2, 2, 2, {-1, 25, 40, 50});
  ASSERT_TRUE(explore::applyPartialMap(map, update, [](unsigned char value) {
    return value == 255 ? 255 : static_cast<unsigned char>(value + 1);
  }));
  EXPECT_EQ(map.getCost(1, 2), 255);
  EXPECT_EQ(map.getCost(2, 2), 26);
  EXPECT_EQ(map.getCost(1, 1), 7);
}

TEST(CostmapUpdates, InvalidRectanglesNeverPartiallyChangeMap)
{
  nav2_costmap_2d::Costmap2D map(4, 3, 1.0, 0, 0, 7);
  for (const auto& update : {
      rectangle(0, 0, 2, 2, {1, 2, 3}),
      rectangle(-1, 0, 1, 1, {1}),
      rectangle(0, -1, 1, 1, {1}),
      rectangle(4, 0, 1, 1, {1}),
      rectangle(0, 3, 1, 1, {1}),
      rectangle(0, 0, 0, 1, {}),
      rectangle(0, 0, 2, 2, {1, 2, 3, 4, 5}),
      rectangle(0, 0, UINT32_MAX, UINT32_MAX, {})}) {
    EXPECT_FALSE(explore::applyPartialMap(map, update, identity));
    expectUntouched(map);
  }
}

TEST(CostmapUpdates, ResizedMapUsesCurrentBounds)
{
  nav2_costmap_2d::Costmap2D map(4, 3, 1.0, 0, 0, 7);
  map.resizeMap(2, 1, 1.0, 0, 0);
  const auto update = rectangle(1, 0, 3, 2, {1, 2, 3, 4, 5, 6});
  ASSERT_TRUE(explore::applyPartialMap(map, update, identity));
  EXPECT_EQ(map.getCost(1, 0), 1);
  EXPECT_FALSE(explore::applyPartialMap(map, rectangle(2, 0, 1, 1, {9}), identity));
}

TEST(CostmapUpdates, FullMapRequiresCompleteDataAndFiniteGeometry)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 2;
  grid.info.height = 2;
  grid.info.resolution = .05;
  grid.data = {0, 100, -1, 50};
  EXPECT_TRUE(explore::validFullMap(grid));
  grid.data.pop_back();
  EXPECT_FALSE(explore::validFullMap(grid));
  grid.data.push_back(0);
  grid.info.resolution = 0;
  EXPECT_FALSE(explore::validFullMap(grid));
  grid.info.resolution = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(explore::validFullMap(grid));
  grid.info.resolution = .05;
  grid.info.origin.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(explore::validFullMap(grid));
  grid.info.origin.position.x = 0;
  grid.info.width = 0;
  EXPECT_FALSE(explore::validFullMap(grid));
}

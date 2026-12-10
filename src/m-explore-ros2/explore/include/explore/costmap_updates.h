/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#ifndef EXPLORE_COSTMAP_UPDATES_H_
#define EXPLORE_COSTMAP_UPDATES_H_

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <limits>
#include <mutex>

#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>

namespace explore
{
inline bool validFullMap(const nav_msgs::msg::OccupancyGrid& message)
{
  const size_t width = message.info.width, height = message.info.height;
  return width != 0 && height != 0 &&
      width <= std::numeric_limits<size_t>::max() / height &&
      message.data.size() == width * height &&
      std::isfinite(message.info.resolution) && message.info.resolution > 0 &&
      std::isfinite(message.info.origin.position.x) &&
      std::isfinite(message.info.origin.position.y);
}

// Clip the destination without changing the source message's row stride.
// Validate the complete source rectangle before changing any cells.
template <typename Translate>
bool applyPartialMap(nav2_costmap_2d::Costmap2D& map,
                     const map_msgs::msg::OccupancyGridUpdate& update,
                     Translate translate)
{
  const size_t width = update.width, height = update.height;
  if (update.x < 0 || update.y < 0 || width == 0 || height == 0 ||
      width > std::numeric_limits<size_t>::max() / height ||
      update.data.size() != width * height) {
    return false;
  }

  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map.getMutex());
  const size_t x0 = update.x, y0 = update.y;
  const size_t map_width = map.getSizeInCellsX(), map_height = map.getSizeInCellsY();
  if (x0 >= map_width || y0 >= map_height) return false;
  const size_t columns = std::min(width, map_width - x0);
  const size_t rows = std::min(height, map_height - y0);
  auto* cells = map.getCharMap();
  for (size_t y = 0; y < rows; ++y) {
    for (size_t x = 0; x < columns; ++x) {
      cells[(y0 + y) * map_width + x0 + x] =
          translate(static_cast<unsigned char>(update.data[y * width + x]));
    }
  }
  return true;
}
}  // namespace explore
#endif

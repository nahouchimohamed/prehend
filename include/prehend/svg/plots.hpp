#pragma once

#include "prehend/cell/shelf.hpp"
#include "prehend/svg/svg.hpp"

#include <vector>

namespace prehend {
namespace svg {

inline std::string path_shelf_clearance(const cell::Shelf& shelf,
                                        const std::vector<std::pair<double, double>>& path_mm) {
  Builder b;
  b.width = 500;
  b.height = 400;
  for (int i = 0; i < shelf.slot_count(); ++i) {
    auto xy = shelf.slot_xy(i);
    b.rect(xy.first * 0.5, xy.second * 0.5, 20, 20, "#ccddee");
  }
  b.path(path_mm, "#224466");
  return b.str();
}

}  // namespace svg
}  // namespace prehend

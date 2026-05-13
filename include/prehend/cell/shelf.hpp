#pragma once

#include <utility>
#include <vector>

namespace prehend {
namespace cell {

struct Shelf {
  double origin_x_mm = 0, origin_y_mm = 0, origin_z_mm = 0;
  double pitch_x_mm = 80, pitch_y_mm = 100;
  int rows = 1, cols = 1;

  std::pair<double, double> slot_xy(int index) const {
    const int r = index / cols;
    const int c = index % cols;
    return {origin_x_mm + c * pitch_x_mm, origin_y_mm + r * pitch_y_mm};
  }

  int slot_count() const { return rows * cols; }
};

}  // namespace cell
}  // namespace prehend

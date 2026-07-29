#pragma once

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace prehend {
namespace svg {

inline std::string fixed2(double v) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2) << v;
  return os.str();
}

struct Builder {
  int width = 400;
  int height = 400;
  std::ostringstream body;

  void circle(double cx, double cy, double r, const std::string& fill) {
    body << "<circle cx=\"" << fixed2(cx) << "\" cy=\"" << fixed2(cy) << "\" r=\"" << fixed2(r)
         << "\" fill=\"" << fill << "\"/>";
  }
  void rect(double x, double y, double w, double h, const std::string& fill) {
    body << "<rect x=\"" << fixed2(x) << "\" y=\"" << fixed2(y) << "\" width=\"" << fixed2(w)
         << "\" height=\"" << fixed2(h) << "\" fill=\"" << fill << "\"/>";
  }
  void path(const std::vector<std::pair<double, double>>& pts, const std::string& stroke) {
    if (pts.empty()) return;
    body << "<path d=\"M";
    for (std::size_t i = 0; i < pts.size(); ++i) {
      if (i) body << " L";
      body << fixed2(pts[i].first) << " " << fixed2(pts[i].second);
    }
    body << "\" fill=\"none\" stroke=\"" << stroke << "\"/>";
  }
  std::string str() const {
    std::ostringstream os;
    os << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << width << "\" height=\"" << height
       << "\">" << body.str() << "</svg>";
    return os.str();
  }
};

inline std::string workspace_annulus(double l1, double l2) {
  Builder b;
  const double cx = 200, cy = 200, scale = 300.0;
  b.circle(cx, cy, (l1 + l2) * scale, "#ddeecc");
  b.circle(cx, cy, std::fabs(l1 - l2) * scale, "#ffffff");
  return b.str();
}

}  // namespace svg
}  // namespace prehend

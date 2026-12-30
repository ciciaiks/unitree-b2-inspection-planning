#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace b2_gazebo
{
struct XY {
  double x, y;
  XY operator+(XY b) const {return {x+b.x, y+b.y};}
  XY operator-(XY b) const {return {x-b.x, y-b.y};}
  XY operator*(double a) const {return {a*x, a*y};}
  double dot(XY b) const {return x*b.x+y*b.y;}
  double norm() const {return std::hypot(x, y);}
  XY left() const {return {-y, x};}
};

inline XY axis(double a) {return {std::cos(a), std::sin(a)};}

struct Body {
  XY p, u;
  double hx, hy;  // hy=0 denotes a disk of radius hx.
  double projection(XY a) const {
    return hx*std::abs(u.dot(a)) + hy*std::abs(u.left().dot(a));
  }
  double pointGap(XY q) const {
    const XY d = q-p;
    return std::hypot(std::max(0., std::abs(d.dot(u))-hx),
                      std::max(0., std::abs(d.dot(u.left()))-hy));
  }
};

// Positive = Euclidean clearance. Nonpositive = touching/overlapping envelopes.
inline double gap(const Body & robot, const Body & other)
{
  if (other.hy == 0) return robot.pointGap(other.p)-other.hx;
  double separation = -1e9;
  for (XY a : {robot.u, robot.u.left(), other.u, other.u.left()}) {
    separation = std::max(separation, std::abs((robot.p-other.p).dot(a)) -
      robot.projection(a)-other.projection(a));
  }
  if (separation <= 0) return separation;
  double dist = 1e9;
  for (double i : {-1., 1.}) {
    for (double j : {-1., 1.}) {
      dist = std::min({dist,
        robot.pointGap(other.p+other.u*(i*other.hx)+other.u.left()*(j*other.hy)),
        other.pointGap(robot.p+robot.u*(i*robot.hx)+robot.u.left()*(j*robot.hy))});
    }
  }
  return dist;
}

struct Crossing {
  XY point{}, heading{};
  double arc = -1., travel = 0.;
};

// Search only the path ahead. For a moving model intersect two finite segments,
// interpolating between poses. For a parked obstacle sweep the B2 footprint.
inline Crossing intersect(const std::vector<XY> & path, const Body & robot,
                          const Body & start, double length)
{
  size_t first = 0;
  double nearest = 1e9;
  for (size_t i=0; i<path.size(); ++i) {
    const double d = (path[i]-robot.p).norm();
    if (d < nearest) {nearest = d; first = i;}
  }
  if (nearest > 1.2) return {};
  double arc = 0;
  for (size_t i=first+1; i<path.size() && arc<10; ++i) {
    const XY p = path[i-1], delta = path[i]-p;
    const double ds = delta.norm();
    if (ds < 1e-6) continue;
    const XY heading = delta*(1/ds);
    if (length > 0) {
      const XY normal = start.u.left();
      const double rate = heading.dot(normal);
      if (std::abs(rate) > .45) {
        const double step = (start.p-p).dot(normal)/rate;
        const XY q = p+heading*step;
        const double dist = (q-start.p).dot(start.u);
        if (step >= -1e-6 && step <= ds+1e-6 && dist>.5 && dist<length-.5) {
          return {q, heading, arc+step, dist};
        }
      }
    } else {
      const double step = std::clamp((start.p-p).dot(heading), 0., ds);
      const XY q = p+heading*step;
      if (gap({q, heading, robot.hx, robot.hy}, start)<=0) {
        return {start.p, heading, arc+step, 0};
      }
    }
    arc += ds;
  }
  return {};
}
}  // namespace b2_gazebo

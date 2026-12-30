// Standalone regression test, no ROS/Gazebo dependencies.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include "../src/encounter_geometry.hpp"

using namespace b2_gazebo;

int main()
{
  Body b2{{0,0}, {1,0}, .56,.28};
  Body person{{1.,0}, {0,1}, .29,0};
  assert(std::abs(gap(b2, person)-.15)<1e-8);
  person.p = {.56,.28};
  assert(gap(b2, person)<0);
  Body crate{{1.56,1.28},{1,0},.5,.5};
  assert(std::abs(gap(b2,crate)-std::sqrt(.5))<1e-8);
  crate.p = {.7,.2};
  crate.u = axis(.54);
  assert(gap(b2,crate)<0);

  // A gate between path poses, an endpoint outside the finite lane, a
  // parallel path, and a crossing already behind the nearest path pose.
  std::vector<XY> path{{0,0},{2,0},{6,0}};
  person.p = {3,-2};
  auto hit = intersect(path,b2,person,5);
  assert(hit.arc==3 && hit.travel==2 && hit.point.y==0);
  assert(intersect(path,b2,person,1).arc<0);
  assert(intersect({{0,0},{0,6}},b2,person,5).arc<0);
  b2.p = {6,0};
  assert(intersect(path,b2,person,5).arc<0);
  b2.p = {0,0};
  crate.p = {3,.3};
  assert(intersect(path,b2,crate,0).arc>0);
  crate.p = {3,2};
  assert(intersect(path,b2,crate,0).arc<0);
}

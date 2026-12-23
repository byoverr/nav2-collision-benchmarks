// Differential test against the pinned Nav2 perimeter checker.
#include <cmath>
#include <cstdio>
#include <random>
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "bitmask/footprint_bitmask.hpp"

using Point = geometry_msgs::msg::Point;
using Polygon = std::vector<Point>;
using namespace nav2_costmap_2d;

Point point(double x, double y) {
  Point p;
  p.x = x;
  p.y = y;
  return p;
}

int main() {
  std::mt19937 rng(6910);
  mppi::FootprintBitmask mask;
  mask.configure({}, .05, 128, 2);
  if (mask.ready()) {
    return 2;
  }
  std::vector<Polygon> shapes{
      {point(.18, .17), point(-.22, .17), point(-.22, -.17), point(.18, -.17)},
      {point(.6, .17), point(-.6, .17), point(-.6, -.17), point(.6, -.17)},
      {point(.25, .15), point(.25, -.15), point(-.25, 0)},
      {point(-.3, -.25), point(.35, -.25), point(.35, 0), point(0, 0), point(0, .35),
       point(-.3, .35)},
      {point(-.7, .06), point(.8, .06), point(.8, -.06), point(-.7, -.06), point(-.7, .06)}};
  Polygon circle;
  for (int i = 0; i < 24; ++i) {
    circle.push_back(point(.22 * cos(i * M_PI / 12), .22 * sin(i * M_PI / 12)));
  }
  shapes.push_back(circle);
  for (double invalid : {0.0, -0.05, std::nan(""), HUGE_VAL}) {
    mask.configure(shapes.front(), invalid, 128, 2);
    if (mask.ready()) {
      return 4;
    }
  }
  mask.configure(shapes.front(), .05, 128, 2);
  // Unprepared or stale geometry must always defer to the exact checker.
  if (!mask.mayCollide(2, 2, 0)) {
    return 6;
  }
  Costmap2D empty(80, 80, .05, 0, 0, 0);
  mask.buildPlane(empty, false);
  if (mask.mayCollide(2, 2, 0)) {
    return 7;
  }
  mask.configure(shapes.front(), .025, 128, 2);
  if (!mask.mayCollide(2, 2, 0)) {
    return 8;
  }
  mask.buildPlane(empty, false);
  if (!mask.mayCollide(2, 2, 0)) {
    return 9;
  }
  mask.configure(shapes.front(), .05, 128, 2);
  mask.buildPlane(empty, false);
  for (double invalid : {std::nan(""), HUGE_VAL, -HUGE_VAL, 1e12, -1e12}) {
    if (!mask.mayCollide(2, 2, invalid)) {
      return 5;
    }
  }
  size_t total = 0, clear = 0, hits = 0, missed = 0;
  for (const auto & shape : shapes) {
    for (double resolution : {.10, .05, .02, .01}) {
      mask.configure(shape, resolution, 128, 2);
      if (!mask.ready()) {
        return 3;
      }
      for (int width : {1, 31, 63, 64, 65, 127, 128, 129, 193, 320}) {
        for (bool track : {true, false}) {
          Costmap2D map(width, 183, resolution, -4.317, 2.185, 0);
          FootprintCollisionChecker<Costmap2D *> checker(&map);
          for (int scene = 0; scene < 6; ++scene) {
            map.updateOrigin(-4.317 + scene * resolution * 3, 2.185 - scene * resolution * 2);
            for (int i = 0; i < width * 183; ++i) {
              unsigned v = rng() % 1000;
              unsigned char cost = 0;
              if (scene == 1 && i % width == width / 2) {
                cost = 254;
              }
              if (scene == 2 && v < 10) {
                cost = 255;
              }
              if (scene == 3 && v < 12) {
                cost = 252 + v % 4;
              }
              if (scene == 4 && v < 140) {
                cost = 254;
              }
              map.getCharMap()[i] = cost;
            }
            mask.buildPlane(map, track);
            for (int i = 0; i < 2048; ++i) {
              double delta = (i % 3 - 1) * 1e-8;
              double u = (rng() % (width + 2)) - 1.0 + (i % 2) * .5 + delta;
              double v = (rng() % 185) - 1.0 + ((i / 2) % 2) * .5 - delta;
              double theta = (i % 128 - 64) * (M_PI / 64) + delta + (i / 128 - 8) * 2 * M_PI;
              if (i % 5 == 0) {
                u = std::uniform_real_distribution<double>(0, width)(rng);
                v = std::uniform_real_distribution<double>(0, 183)(rng);
                theta = std::uniform_real_distribution<double>(-M_PI, M_PI)(rng);
              }
              double x = map.getOriginX() + u * resolution, y = map.getOriginY() + v * resolution;
              auto cost = checker.footprintCostAtPose(x, y, theta, shape);
              bool hit = cost == 254 || (cost == 255 && !track);
              bool skipped = !mask.mayCollide(x, y, theta);
              ++total;
              clear += skipped;
              hits += hit;
              missed += skipped && hit;
            }
          }
        }
      }
    }
  }
  std::printf("poses=%zu skipped=%zu reference_hits=%zu missed=%zu\n", total, clear, hits, missed);
  return missed ? 1 : 0;
}

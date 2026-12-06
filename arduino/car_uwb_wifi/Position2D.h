#pragma once

#include <math.h>

// All coordinates, distances, and output RMS errors are centimeters. The car's z coordinate is known.
struct Anchor { double x, y, z; };
struct Position { double x, y, rms; };

inline double rangeCost(double x, double y, const double xy[3][2],
                        const double dz[3], const double ranges[3]) {
  double cost = 0;
  for (int i = 0; i < 3; ++i) {
    double dx = x - xy[i][0], dy = y - xy[i][1];
    double e = sqrt(dx*dx + dy*dy + dz[i]*dz[i]) - ranges[i];
    cost += e*e;
  }
  return cost;
}

inline bool estimatePosition(const Anchor anchors[3], const double distances[3],
                             double tagHeight, Position &out) {
  if (!isfinite(tagHeight)) return false;
  double ox = 0, oy = 0;
  for (int i = 0; i < 3; ++i) {
    if (!isfinite(anchors[i].x) || !isfinite(anchors[i].y) ||
        !isfinite(anchors[i].z) || !isfinite(distances[i]) ||
        distances[i] < fabs(anchors[i].z - tagHeight)) return false;
    ox += anchors[i].x / 3;
    oy += anchors[i].y / 3;
  }
  double scale = 0;
  for (int i = 0; i < 3; ++i) {
    double s = hypot(anchors[i].x - ox, anchors[i].y - oy);
    if (s > scale) scale = s;
  }
  if (!isfinite(scale) || scale <= 0) return false;
  double xy[3][2], dz[3], ranges[3], q[3], norm[3];
  for (int i = 0; i < 3; ++i) {
    xy[i][0] = (anchors[i].x - ox) / scale;
    xy[i][1] = (anchors[i].y - oy) / scale;
    dz[i] = (anchors[i].z - tagHeight) / scale;
    ranges[i] = distances[i] / scale;
    q[i] = ranges[i]*ranges[i] - dz[i]*dz[i];
    norm[i] = xy[i][0]*xy[i][0] + xy[i][1]*xy[i][1];
  }
  double a = 2*(xy[1][0] - xy[0][0]), b = 2*(xy[1][1] - xy[0][1]);
  double c = 2*(xy[2][0] - xy[0][0]), d = 2*(xy[2][1] - xy[0][1]);
  double det = a*d - b*c;
  if (fabs(det) <= 1e-6) return false;
  double v1 = norm[1] - norm[0] + q[0] - q[1];
  double v2 = norm[2] - norm[0] + q[0] - q[2];
  double starts[5][2] = {
    {(v1*d - b*v2)/det, (a*v2 - v1*c)/det}, {0, 0},
    {xy[0][0], xy[0][1]}, {xy[1][0], xy[1][1]}, {xy[2][0], xy[2][1]}
  };
  double bestCost = INFINITY, bestX = 0, bestY = 0;
  for (int seed = 0; seed < 5; ++seed) {
    double x = starts[seed][0], y = starts[seed][1], damping = 1e-3;
    double current = rangeCost(x, y, xy, dz, ranges);
    for (int step = 0; step < 80; ++step) {
      double h00 = 0, h01 = 0, h11 = 0, g0 = 0, g1 = 0;
      for (int i = 0; i < 3; ++i) {
        double dx = x - xy[i][0], dy = y - xy[i][1];
        double predicted = sqrt(dx*dx + dy*dy + dz[i]*dz[i]);
        if (predicted <= 1e-12) continue;
        double jx = dx/predicted, jy = dy/predicted, e = predicted - ranges[i];
        h00 += jx*jx; h01 += jx*jy; h11 += jy*jy;
        g0 += jx*e; g1 += jy*e;
      }
      double aa = h00 + damping, dd = h11 + damping;
      double determinant = aa*dd - h01*h01;
      if (determinant <= 0) break;
      double sx = (-g0*dd + h01*g1)/determinant;
      double sy = (-g1*aa + h01*g0)/determinant;
      double candidate = rangeCost(x + sx, y + sy, xy, dz, ranges);
      if (candidate < current) {
        x += sx; y += sy; current = candidate;
        damping = fmax(damping * 0.3, 1e-12);
        if (hypot(sx, sy) < 1e-10) break;
      } else {
        damping *= 10;
        if (damping > 1e12) break;
      }
    }
    if (current < bestCost) { bestCost = current; bestX = x; bestY = y; }
  }
  out = {ox + bestX*scale, oy + bestY*scale, sqrt(bestCost / 3)*scale};
  return isfinite(out.x) && isfinite(out.y) && isfinite(out.rms);
}

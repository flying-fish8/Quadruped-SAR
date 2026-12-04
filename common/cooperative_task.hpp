#pragma once
#include "navigation.hpp"

namespace sar {
struct TaskClaim {
  char kind = 'N';  // None, Frontier, Victim
  XY target{};
  double cost = 0;
};

inline bool peer_wins(double own_cost, double peer_cost, bool own_priority) {
  if (std::abs(own_cost-peer_cost) <= .25) return !own_priority;
  return peer_cost < own_cost;
}

inline bool near_claim(const TaskClaim& claim, char kind, XY point) {
  return claim.kind == kind && distance(point,claim.target) < (kind=='V' ? .65 : 1.15);
}

inline int occupancy_class(int odds) {
  return odds >= 2 ? 2 : odds < 0 ? 1 : odds == 0 ? 0 : 3;
}

inline int fuse_cell(int local, int remote) {
  if (local <= -3 || local >= 2) return local;
  if (remote == 2) return 3;
  if (remote == 1) return -2;
  return local;
}
}  // namespace sar

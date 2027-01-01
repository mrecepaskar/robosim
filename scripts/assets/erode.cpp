// What water, gravity and time make of a piece of land. erode.py compiles this and calls it.
// Rivers: implicit stream power law after Braun and Willett (2013), on routes that a priority flood leads out of every hollow (Barnes, 2014).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <vector>

namespace {
constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1}, kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};

struct Routes {
  std::vector<int32_t> order, to;  // each place comes after the one that it drains to
  std::vector<float> level;        // of the water, where a hollow was full
};

uint32_t Random(uint32_t &s) { return s ^= s << 13, s ^= s >> 17, s ^= s << 5; }

void Find(const float *h, const uint8_t *out, int n, uint32_t &seed, Routes &r) {
  const int all = n * n;
  r.order.clear(), r.order.reserve(all), r.to.assign(all, -1), r.level.assign(h, h + all);
  using Item = std::pair<float, int32_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  std::vector<uint8_t> seen(all, 0);
  for (int i = 0; i < all; ++i)
    if (out[i]) seen[i] = 1, r.to[i] = i, open.push({h[i], i});
  while (!open.empty()) {
    const int32_t i = open.top().second;
    open.pop();
    r.order.push_back(i);
    const int x = i % n, y = i / n;
    for (int k = 0; k < 8; ++k) {
      const int u = x + kDx[k], v = y + kDy[k], j = v * n + u;
      if (u < 0 || v < 0 || u >= n || v >= n || seen[j]) continue;
      seen[j] = 1, r.to[j] = i, r.level[j] = std::max(h[j], r.level[i]), open.push({r.level[j], j});
    }
  }
  // Downhill where there is a downhill: between the two neighbours beside the steepest way one is drawn by lot, or all gullies would run along eight directions.
  for (int y = 1; y < n - 1; ++y)
    for (int x = 1; x < n - 1; ++x) {
      const int i = y * n + x;
      if (out[i]) continue;
      float best = 0, part = 0;
      int a = -1, b = -1;
      for (int k = 0; k < 8; ++k) {
        const int straight = k & ~1, slanted = (k + 1) % 8 & 1 ? (k + 1) % 8 : k;   // the eight triangles around a place
        const int s = k % 2 ? (k + 1) % 8 : straight, d = k % 2 ? k : slanted;
        const float e0 = r.level[i], e1 = r.level[i + kDy[s] * n + kDx[s]], e2 = r.level[i + kDy[d] * n + kDx[d]];
        const float s1 = e0 - e1, s2 = e1 - e2;
        float angle = std::atan2(s2, s1), steep = std::hypot(s1, s2);
        if (angle < 0) angle = 0, steep = s1;
        if (angle > .785398f) angle = .785398f, steep = (e0 - e2) / 1.414214f;
        if (steep > best) best = steep, part = angle / .785398f, a = i + kDy[s] * n + kDx[s], b = i + kDy[d] * n + kDx[d];
      }
      if (a < 0) continue;
      int pick = Random(seed) / 4294967296.f < part ? b : a;
      if (r.level[pick] >= r.level[i]) pick = pick == a ? b : a;
      if (r.level[pick] < r.level[i]) r.to[i] = pick;
    }
}
}  // namespace

extern "C" {
// h: heights in metres, n x n, `cell` metres apart. out: 1 where water leaves the land; those places keep their height.
// soft: how easily each place wears; layers: the same by height above `dip`, from `low` on every `thick` metres. rise: metres a step. creep: m2 a step.
void erode(float *h, const uint8_t *out, int n, float cell, int steps, float power, const float *soft, const float *layers, int many, float low, float thick,
           const float *dip, const float *rise, const float *creep, float repose, uint32_t seed, float *area) {
  Routes r;
  const int all = n * n;
  std::vector<float> was(all);
  for (int step = 0; step < steps; ++step) {
    Find(h, out, n, seed, r);
    std::fill(area, area + all, cell * cell);
    for (size_t k = r.order.size(); k-- > 0;) {
      const int i = r.order[k];
      if (r.to[i] != i) area[r.to[i]] += area[i];
    }
    for (int i : r.order) {
      const int to = r.to[i];
      if (to == i) continue;
      h[i] += rise[i];
      if (h[i] <= h[to]) continue;
      const float at = (h[i] - dip[i] - low) / thick;
      const int layer = std::clamp(int(at), 0, many - 1);
      const float far = cell * (std::abs(i - to) == 1 || std::abs(i - to) == n ? 1.f : 1.414214f);
      const float f = soft[i] * layers[layer] * std::pow(area[i], power) / far;
      h[i] = (h[i] + f * h[to]) / (1 + f);
    }
    // Soil creeps, and what is steeper than loose stones can lie falls.
    for (int pass = 0; pass < 2; ++pass) {
      std::copy(h, h + all, was.begin());
      for (int y = 1; y < n - 1; ++y)
        for (int x = 1; x < n - 1; ++x) {
          const int i = y * n + x;
          if (out[i]) continue;
          const float at = (was[i] - dip[i] - low) / thick, hard = layers[std::clamp(int(at), 0, many - 1)];
          float move = std::min(creep[i] * .5f / (cell * cell), .2f) * (was[i - 1] + was[i + 1] + was[i - n] + was[i + n] - 4 * was[i]);
          const float most = repose * cell * (hard < .5f ? 2.6f : 1.f);      // hard rock stands as a wall
          for (int j : {i - 1, i + 1, i - n, i + n}) {
            const float d = was[j] - was[i];
            move += .12f * (d > most ? d - most : d < -most ? d + most : 0);
          }
          h[i] = was[i] + move;
        }
    }
  }
}

// Square metres whose water comes through each place, mean of `rounds` draws. of: which share of the rain of each place is counted.
void flow(const float *h, const uint8_t *out, const float *of, int n, float cell, int rounds, uint32_t seed, float *area) {
  Routes r;
  std::vector<double> sum(size_t(n) * n, 0), one(size_t(n) * n);
  for (int k = 0; k < rounds; ++k) {
    Find(h, out, n, seed, r);
    for (size_t i = 0; i < one.size(); ++i) one[i] = double(cell) * cell * of[i];
    for (size_t j = r.order.size(); j-- > 0;)
      if (r.to[r.order[j]] != r.order[j]) one[r.to[r.order[j]]] += one[r.order[j]];
    for (size_t i = 0; i < sum.size(); ++i) sum[i] += one[i] / rounds;
  }
  std::copy(sum.begin(), sum.end(), area);
}
}

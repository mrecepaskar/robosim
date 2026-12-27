// Stands in front of ODE's libode.so.8 in the package (scripts/package.sh) and makes a world with
// thousands of static shapes cheap. ODE compares every shape with its neighbours in every step, and
// DART then throws away the pairs of two static ones. Here only what moves is compared with the rest:
// a pair of two shapes that both rest is asked for once and then remembered. When one of them moves
// by a single bit, all its pairs are looked at again in the same step, so nothing is missed.
//
// Everything that is not in this file comes from the real library.

#include <ode/ode.h>

#include <dlfcn.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

#define OUT extern "C" __attribute__((visibility("default")))

namespace
{
constexpr int kRest = 8;           // steps without a move until a shape counts as resting
constexpr size_t kMovers = 300;    // more than these: ODE's own search is the better one
constexpr size_t kAgain = 250;     // a remembered "no" is asked again after this many steps

std::atomic<uint64_t> gone{0};     // counts destroyed shapes: an address may come back as another one
thread_local bool narrow = false;  // dCollide was called

template <class F> F *Real(const char *Name)
{
  void *p = dlsym(RTLD_NEXT, Name);
  if (!p)
    if (void *lib = dlopen("libode_real.so.8", RTLD_LAZY | RTLD_NOLOAD)) p = dlsym(lib, Name);
  if (!p) abort();
  return reinterpret_cast<F *>(p);
}
#undef REAL
#define REAL(f) static const auto real = Real<decltype(f)>(#f)

struct Pair { uint32_t a, b; };

struct Space
{
  std::vector<dGeomID> geoms;
  std::vector<dBodyID> bodies;
  std::vector<dReal> box[6];
  std::vector<uint8_t> rest;       // steps without a move, up to kRest
  std::vector<Pair> touch, never;  // of two resting shapes: to be asked in every step; refused by the caller
  std::vector<uint32_t> movers, near, fresh;  // fresh: at rest, but not yet compared with the others
  uint64_t seen = ~0ull;
  size_t turn = 0;

  bool Over(uint32_t i, uint32_t j) const
  {
    return box[0][i] <= box[1][j] && box[1][i] >= box[0][j] && box[2][i] <= box[3][j] && box[3][i] >= box[2][j] && box[4][i] <= box[5][j] && box[5][i] >= box[4][j];
  }

  /// True when the caller went on to the narrow phase.
  bool Ask(uint32_t i, uint32_t j, void *data, dNearCallback *call)
  {
    narrow = false;
    if (!(bodies[i] && bodies[i] == bodies[j]) && dGeomIsEnabled(geoms[i]) && dGeomIsEnabled(geoms[j])) call(data, geoms[i], geoms[j]);
    return narrow;
  }

  /// Looks which shapes have moved. False when they are so many that ODE's own search is the better one.
  bool Watch(dSpaceID space, int n)
  {
    const uint64_t now = gone.load(std::memory_order_relaxed);
    bool same = now == seen && geoms.size() == size_t(n);
    if (!same) geoms.assign(n, nullptr);
    for (int i = 0; i < n; ++i)
    {
      const dGeomID g = dSpaceGetGeom(space, i);
      if (geoms[i] != g) geoms[i] = g, same = false;
    }
    seen = now;
    if (!same)
    {
      for (auto &b : box) b.assign(n, 0);
      rest.assign(n, 0), bodies.assign(n, nullptr), touch.clear(), never.clear(), fresh.clear();
    }
    movers.clear();
    bool woke = false;
    for (int i = 0; i < n; ++i)
    {
      dReal b[6];
      dGeomGetAABB(geoms[i], b);
      bodies[i] = dGeomGetBody(geoms[i]);
      bool moved = false;
      for (int k = 0; k < 6; ++k)
        if (std::memcmp(&box[k][i], &b[k], sizeof(dReal))) box[k][i] = b[k], moved = true;
      if (moved) woke |= rest[i] == kRest, rest[i] = 0;
      else if (rest[i] < kRest && ++rest[i] == kRest) fresh.push_back(i);
      if (rest[i] < kRest) movers.push_back(i);
    }
    if (woke)
    {
      auto out = [&](std::vector<Pair> &list) {
        size_t k = 0;
        for (const Pair &p : list) if (rest[p.a] == kRest && rest[p.b] == kRest) list[k++] = p;
        list.resize(k);
      };
      out(touch), out(never);
      fresh.erase(std::remove_if(fresh.begin(), fresh.end(), [&](uint32_t i) { return rest[i] != kRest; }), fresh.end());
    }
    return movers.size() <= kMovers;
  }

  void Collide(void *data, dNearCallback *call)
  {
    const uint32_t n = geoms.size();

    // Two that rest.
    for (const Pair &p : touch) Ask(p.a, p.b, data, call);
    if (!never.empty())
    {
      const size_t many = never.size() / kAgain + 1;
      for (size_t k = 0; k < many && !never.empty(); ++k)
      {
        turn = turn >= never.size() ? 0 : turn;
        const Pair p = never[turn];
        if (Ask(p.a, p.b, data, call)) touch.push_back(p), never[turn] = never.back(), never.pop_back();
        else ++turn;
      }
    }
    // One that has just come to rest, with the others that do. Several at once: each pair once.
    for (size_t k = 0; k < fresh.size(); ++k)
    {
      const uint32_t i = fresh[k];
      rest[i] = kRest + 1;
      for (uint32_t j = 0; j < n; ++j)
        if (rest[j] == kRest && Over(i, j)) (Ask(i, j, data, call) ? touch : never).push_back({i, j});
    }
    for (uint32_t i : fresh) rest[i] = kRest;
    fresh.clear();

    // What moves, with everything near it.
    if (movers.empty()) return;
    dReal all[6] = {dInfinity, -dInfinity, dInfinity, -dInfinity, dInfinity, -dInfinity};
    for (uint32_t i : movers)
      for (int k = 0; k < 6; k += 2) all[k] = std::min(all[k], box[k][i]), all[k + 1] = std::max(all[k + 1], box[k + 1][i]);
    near.clear();
    for (uint32_t j = 0; j < n; ++j)
      if (rest[j] == kRest && all[0] <= box[1][j] && all[1] >= box[0][j] && all[2] <= box[3][j] && all[3] >= box[2][j] && all[4] <= box[5][j] && all[5] >= box[4][j]) near.push_back(j);
    for (size_t k = 0; k < movers.size(); ++k)
    {
      for (uint32_t j : near) if (Over(movers[k], j)) Ask(movers[k], j, data, call);
      for (size_t m = k + 1; m < movers.size(); ++m) if (Over(movers[k], movers[m])) Ask(movers[k], movers[m], data, call);
    }
  }
};

std::mutex guard;
std::unordered_map<dSpaceID, std::unique_ptr<Space>> spaces;
}  // namespace

OUT int dCollide(dGeomID a, dGeomID b, int flags, dContactGeom *contact, int skip)
{
  REAL(dCollide);
  narrow = true;
  return real(a, b, flags, contact, skip);
}

OUT void dGeomDestroy(dGeomID g)
{
  REAL(dGeomDestroy);
  ++gone;
  real(g);
}

OUT void dSpaceDestroy(dSpaceID space)
{
  REAL(dSpaceDestroy);
  ++gone;
  {
    std::lock_guard lock(guard);
    spaces.erase(space);
  }
  real(space);
}

OUT void dSpaceCollide(dSpaceID space, void *data, dNearCallback *call)
{
  REAL(dSpaceCollide);
  static const bool off = getenv("ROBOSIM_PLAIN_ODE") != nullptr;
  const int n = dSpaceGetNumGeoms(space);
  if (off || n < 16) return real(space, data, call);
  Space *s;
  {
    std::lock_guard lock(guard);
    auto &p = spaces[space];
    if (!p) p = std::make_unique<Space>();
    s = p.get();
  }
  s->Watch(space, n) ? s->Collide(data, call) : real(space, data, call);
}

// DART writes every place in every step. An equal one must not make ODE compute the shape's box again.
OUT void dBodySetPosition(dBodyID b, dReal x, dReal y, dReal z)
{
  REAL(dBodySetPosition);
  const dReal *p = dBodyGetPosition(b);
  if (p[0] == x && p[1] == y && p[2] == z) return;
  real(b, x, y, z);
}

OUT void dBodySetQuaternion(dBodyID b, const dQuaternion q)
{
  REAL(dBodySetQuaternion);
  const dReal *p = dBodyGetQuaternion(b);
  if (p[0] == q[0] && p[1] == q[1] && p[2] == q[2] && p[3] == q[3]) return;
  real(b, q);
}

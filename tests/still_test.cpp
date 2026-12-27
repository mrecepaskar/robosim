// src/still.cpp must report exactly the pairs that a comparison of all with all finds, whatever moves, rests, wakes, comes and goes.
#include <ode/ode.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <set>
#include <vector>

struct Thing { dGeomID geom; dBodyID body; bool fixed; int group; };
static std::map<dGeomID, Thing *> things;
static std::set<std::pair<dGeomID, dGeomID>> found;
static size_t asked = 0;

static bool Refused(const Thing &a, const Thing &b) { return (a.fixed && b.fixed) || (a.group && a.group == b.group); }

static void Near(void *, dGeomID a, dGeomID b)
{
  ++asked;
  if (Refused(*things.at(a), *things.at(b))) return;
  dContactGeom c[4];
  dCollide(a, b, 4, c, sizeof(dContactGeom));
  if (!found.insert(std::minmax(a, b)).second) { std::puts("a pair came twice"); std::exit(1); }
}

int main()
{
  dInitODE2(0);
  const dWorldID world = dWorldCreate();
  const dSpaceID space = dHashSpaceCreate(nullptr);
  std::mt19937 rng(7);
  auto in = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  std::vector<Thing *> all;
  auto add = [&](bool fixed, int group) {
    auto *t = new Thing{dCreateBox(space, in(.5, 6), in(.5, 6), in(.5, 3)), dBodyCreate(world), fixed, group};
    dGeomSetBody(t->geom, t->body), dBodySetPosition(t->body, in(-40, 40), in(-40, 40), in(0, 4));
    things[t->geom] = t, all.push_back(t);
  };
  for (int i = 0; i < 700; ++i) add(true, 0);
  for (int i = 0; i < 40; ++i) add(false, i % 10 / 5);
  size_t late = 0, plain = 0;
  for (int step = 0; step < 1500; ++step)
  {
    for (Thing *t : all)
    {
      const dReal *p = dBodyGetPosition(t->body);
      const double x = p[0], y = p[1], z = p[2];
      if (!t->fixed && (step / 50 + t->group) % 3 && rng() % 4) dBodySetPosition(t->body, x + in(-.3, .3), y + in(-.3, .3), z);
      else dBodySetPosition(t->body, x, y, z);  // what DART does
    }
    if (step % 97 == 50)  // one goes, one comes, perhaps at the same address
    {
      const size_t k = rng() % all.size();
      Thing *t = all[k];
      all.erase(all.begin() + k), things.erase(t->geom), dGeomDestroy(t->geom), dBodyDestroy(t->body), delete t;
      add(rng() % 2, 0);
    }
    if (step == 700) for (Thing *t : all) if (!t->fixed) t->group = 0;  // joints let go while some rest
    found.clear(), asked = 0;
    dSpaceCollide(space, nullptr, Near);
    if (step > 1000) late += asked;
    std::set<std::pair<dGeomID, dGeomID>> right;
    size_t every = 0;
    for (size_t i = 0; i < all.size(); ++i)
      for (size_t j = i + 1; j < all.size(); ++j)
      {
        dReal a[6], b[6];
        dGeomGetAABB(all[i]->geom, a), dGeomGetAABB(all[j]->geom, b);
        if (a[0] > b[1] || b[0] > a[1] || a[2] > b[3] || b[2] > a[3] || a[4] > b[5] || b[4] > a[5]) continue;
        ++every;
        if (!Refused(*all[i], *all[j])) right.insert(std::minmax(all[i]->geom, all[j]->geom));
      }
    if (step > 1000) plain += every;
    // A refusal that ends while both rest is noticed within 250 calls, or at once when one of them moves.
    const bool grace = step >= 700 && step < 960;
    for (auto &p : right)
      if (!found.count(p) && !(grace && things[p.first]->fixed == things[p.second]->fixed)) { std::printf("step %d: a pair is missing\n", step); return 1; }
    for (auto &p : found) if (!right.count(p)) { std::printf("step %d: a pair too much\n", step); return 1; }
  }
  std::printf("asked for %zu pairs, all with all has %zu\n", late, plain);
  return late < plain * 9 / 10 ? 0 : 1;
}

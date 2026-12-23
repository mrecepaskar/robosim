// The propeller against wind tunnel data, and the wing against theory.
// Data: J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, M.S. Selig, UIUC Propeller Data Site, vol. 1.
#include <cstdio>
#include <cstdlib>

#include "../src/flight/surface.hpp"

using namespace robosim::flight;
#define CHECK(ok) do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

struct Point { double j, ct, cp; };

static void Compare(const char *name, double diameter, double pitch, double rpm, const Point *points, int count, double allowed) {
  const Propeller p{diameter * 0.0254, pitch * 0.0254};
  const double n = rpm / 60, d = p.diameter;
  double worst_t = 0, worst_p = 0;
  for (int i = 0; i < count; ++i) {
    const auto load = p.Load(2 * kPi * n, points[i].j * n * d, 1.2);
    const double ct = load.thrust / (1.2 * n * n * std::pow(d, 4)), cp = 2 * kPi * load.torque / (1.2 * n * n * std::pow(d, 5));
    std::printf("%s J %.3f  CT %.4f measured %.4f   CP %.4f measured %.4f\n", name, points[i].j, ct, points[i].ct, cp, points[i].cp);
    worst_t = std::max(worst_t, std::fabs(ct - points[i].ct)), worst_p = std::max(worst_p, std::fabs(cp - points[i].cp));
  }
  std::printf("%s: off by at most CT %.4f, CP %.4f\n", name, worst_t, worst_p);
  CHECK(worst_t < allowed && worst_p < allowed * 0.6);
}

int main() {
  const Point ten_five[] = {{0, .0980, .0373}, {.146, .0910, .0392}, {.241, .0814, .0397}, {.335, .0633, .0360}, {.406, .0474, .0304}, {.484, .0338, .0249}};
  Compare("10x5", 10, 5, 6005, ten_five, 6, 0.012);
  const Point ten_seven[] = {{0, .1130, .0511}, {.145, .1070, .0527}, {.240, .1005, .0532}, {.338, .0920, .0534}, {.409, .0839, .0529}, {.479, .0711, .0496}};
  Compare("10x7", 10, 7, 6020, ten_seven, 6, 0.012);

  // Air from the front beyond the pitch speed brakes; a standing propeller does nothing.
  CHECK(Propeller{}.Load(500, 40, 1.2).thrust < 0 && Propeller{}.Load(0, 10, 1.2).thrust == 0);

  // A motor reaches the speed at which its torque is that of the propeller.
  Motor m;
  Propeller p{0.254, 0.127};
  for (int i = 0; i < 2000; ++i) m.Step(1, p.Load(m.speed, 0, 1.2).torque, 0.004);
  std::printf("motor: %.0f rpm, %.1f A, %.1f N\n", m.speed * 60 / (2 * kPi), m.current, p.Load(m.speed, 0, 1.2).thrust);
  CHECK(std::fabs(m.torque - p.Load(m.speed, 0, 1.2).torque) < 1e-3 && m.speed * 60 / (2 * kPi) < 900 * 14.8);

  Section s;
  CHECK(std::fabs(s.At(s.zero_lift).lift) < 0.01);
  CHECK(std::fabs((s.At(0.05).lift - s.At(0).lift) / 0.05 - s.Slope()) < 0.1);
  CHECK(s.At(0, 0.2, 0.25).lift > s.At(0).lift + 0.3 && s.At(0, 0.2, 0.25).moment < s.At(0).moment);
  double best = 0, where = 0;
  for (double a = 0; a < 1.5; a += 0.005) if (s.At(a).lift > best && a < 0.5) best = s.At(a).lift, where = a;
  std::printf("wing: slope %.2f, highest lift %.2f at %.1f degrees, lift/drag at 4 degrees %.1f\n", s.Slope(), best, where * 180 / kPi, s.At(0.07).lift / s.At(0.07).drag);
  CHECK(best > 1.0 && best < 1.7 && where > 0.15 && where < 0.32 && s.At(0.45).lift < best);
  CHECK(std::fabs(s.At(kPi / 2).drag - 1.8) < 0.1 && std::fabs(AirDensity(1000) - 1.112) < 0.002);
  std::puts("flight: PASS");
}

// The propeller against wind tunnel data, and the wing against theory.
// Data: J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, M.S. Selig, UIUC Propeller Data Site, vol. 1.
#include <cstdio>
#include <cstdlib>

#include "../src/flight/profile.hpp"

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

  // Air from the front beyond the pitch speed brakes, and so does a standing propeller, which that air wants to turn.
  CHECK(Propeller{}.Load(500, 40, 1.2).thrust < 0 && Propeller{}.Load(0, 10, 1.2).thrust < 0 && Propeller{}.Load(0, 10, 1.2).torque < 0 && Propeller{}.Load(0, 0, 1.2).thrust == 0);

  // A motor reaches the speed at which its torque is that of the propeller.
  Motor m;
  Propeller p{0.254, 0.127};
  for (int i = 0; i < 2000; ++i) m.Step(1, p.Load(m.speed, 0, 1.2).torque, 0.004);
  std::printf("motor: %.0f rpm, %.1f A, %.1f N\n", m.speed * 60 / (2 * kPi), m.current, p.Load(m.speed, 0, 1.2).thrust);
  CHECK(std::fabs(m.torque - p.Load(m.speed, 0, 1.2).torque) < 1e-3 && m.speed * 60 / (2 * kPi) < 900 * 14.8);

  // From half to full throttle at once: the speed controller takes its time and lets no more through than it bears.
  {
    Motor drive{880, 0.05, 2.4, 19, 2.3e-4};
    drive.ramp = 0.25, drive.most_current = 80;
    Propeller twelve{0.3048, 0.1524, 2, 0.95};
    const auto run = [&](double throttle, double seconds) {
      double most = 0;
      for (int i = 0; i < seconds / 0.004; ++i) drive.Step(throttle, twelve.Load(drive.speed, 15, 1.2).torque, 0.004), most = std::max(most, drive.current);
      return most;
    };
    run(0.5, 2);
    const double before = drive.speed, most = run(1, 0.1), soon = drive.speed;
    run(1, 2);
    std::printf("throttle from half to full: %.0f, after 0.1 s %.0f, in the end %.0f rpm, at most %.0f A\n", before * 30 / kPi, soon * 30 / kPi, drive.speed * 30 / kPi, most);
    CHECK(most <= 80 && soon > before * 1.1 && soon < drive.speed * 0.97 && drive.speed * 30 / kPi > 12500);
  }

  // The drive of the Talon: SunnySky X3525 KV880 with an APC 12x6E, thrust (gf) and current (A) after the table of the maker.
  // Only the resistance, which stands for all losses, was chosen so that full throttle is right.
  const double table[][2] = {{500, 4.4}, {750, 7.3}, {1000, 10.7}, {1250, 13.9}, {1500, 18.0}, {1750, 22.3}, {2000, 27.0}, {2300, 32.2}, {2600, 39.0}, {3100, 50.3}};
  Propeller twelve{0.3048, 0.1524, 2, 0.95};
  const auto run = [&](double throttle, double volts) {
    Motor drive{880, 0.05, 2.4, volts, 2.3e-4};
    for (int i = 0; i < 250; ++i) drive.Step(throttle, twelve.Load(drive.speed, 0, 1.2).torque, 0.02);
    return drive;
  };
  for (const auto &row : table) {
    double low = 0, high = 1.1;
    for (int i = 0; i < 14; ++i) (twelve.Load(run((low + high) / 2, 14.8).speed, 0, 1.2).thrust / 9.80665e-3 < row[0] ? low : high) = (low + high) / 2;
    const Motor drive = run(low, 14.8);
    std::printf("talon: %.0f gf at throttle %.2f, %.0f rpm, %.1f A measured %.1f\n", row[0], low, drive.speed * 30 / kPi, drive.current * low, row[1]);
    CHECK(std::fabs(drive.current * low - row[1]) < 0.10 * row[1] + 0.8);
  }
  for (const auto &[volts, gf, amps] : {std::array{14.8, 3100.0, 50.3}, std::array{16.8, 3830.0, 63.3}}) {
    const Motor drive = run(1, volts);
    const double full = twelve.Load(drive.speed, 0, 1.2).thrust / 9.80665e-3;
    std::printf("talon: full throttle at %.1f V %.0f gf measured %.0f, %.1f A measured %.1f\n", volts, full, gf, drive.current, amps);
    CHECK(std::fabs(full / gf - 1) < 0.05 && std::fabs(drive.current / amps - 1) < 0.07);
  }
  // The same propeller in moving air, against the maker's own calculation (APC, PER3_12x6E.dat, 2022): rpm, m/s, N, Nm. It is no measurement.
  const double moving[][4] = {{8000, 0, 17.59, .289}, {8000, 10.8, 12.48, .290}, {8000, 16.2, 8.51, .243}, {8000, 21.6, 3.90, .159}, {11000, 0, 33.84, .547}, {11000, 15.1, 23.91, .548}, {11000, 22.6, 16.11, .453}, {11000, 30.1, 7.06, .281},
                              {13000, 0, 48.02, .773}, {13000, 17.7, 34.16, .775}, {13000, 26.5, 23.20, .641}, {13000, 35.3, 10.43, .397}};
  for (const auto &row : moving) {
    const auto load = twelve.Load(row[0] * kPi / 30, row[1], 1.225);
    std::printf("12x6 at %.0f rpm and %.1f m/s: %.2f N maker %.2f, %.3f Nm maker %.3f\n", row[0], row[1], load.thrust, row[2], load.torque, row[3]);
    const double still = twelve.Load(row[0] * kPi / 30, 0, 1.225).thrust;
    CHECK(std::fabs(load.thrust - row[2]) < 0.04 * still && std::fabs(load.torque - row[3]) < 0.12 * twelve.Load(row[0] * kPi / 30, 0, 1.225).torque);
  }
  // Air from the left pushes the disk to the right; a nose held up pulls a clockwise propeller to the left (its falling blade, on the right, pulls more).
  const auto slanting = twelve.Load(1000, 14 * std::cos(0.2), 0, -14 * std::sin(0.2), 0, 0, 1, 1.225), slipping = twelve.Load(1000, 14, 2, 0, 0, 0, 1, 1.225);
  std::printf("nose up by 11 degrees: yaws with %.4f Nm, lifts with %.2f N; air from the left at 2 m/s: %.2f N aside\n", slanting.bend[1], slanting.side[1], slipping.side[0]);
  CHECK(slanting.bend[1] > 0.005 && slanting.side[1] > 0.1 && slipping.side[0] < -0.02);

  // A body moving to its left through the air is turned to the right, away from the air; nose up it is turned further up.
  struct Vector {
    double x, y, z;
    double X() const { return x; }
    double Y() const { return y; }
    double Z() const { return z; }
  };
  const Vector slip = BodyMoment(0.016, Vector{15, 1, 0}, 1.2), nose_up = BodyMoment(0.016, Vector{15, 0, -1}, 1.2);
  CHECK(slip.z < -0.2 && slip.y == 0 && nose_up.y < -0.2 && nose_up.z == 0 && BodyMoment(0.016, Vector{0, 5, 5}, 1.2).z == 0);

  // A slice against the Clark-Y in the wind tunnel at a Reynolds number of 200000 (UIUC Low-Speed Airfoil Tests, vol. 3; M. S. Selig and others): angle, lift, moment.
  Profile s;
  s.slope = 5.9, s.zero_lift = -.0593, s.highest = 1.33, s.lowest = -.8, s.stall = .293, s.again = .04, s.moment = -.085;
  const double tunnel[][3] = {{-3.48, -.015, -.088}, {.31, .369, -.083}, {3.89, .725, -.077}, {7.0, .999, -.068}, {9.85, 1.232, -.059}, {12.73, 1.312, -.034}, {14.82, 1.322, -.026}, {18.99, .975, -.140}};
  for (const auto &row : tunnel) {
    const double a = row[0] * kPi / 180;
    const auto c = s.At(a, a, s.Left(a, 0, 0), 0, 0, 2e5);
    std::printf("clark-y at %5.2f degrees: lift %.3f measured %.3f, moment %.3f measured %.3f, drag %.3f\n", row[0], c.lift, row[1], c.moment, row[2], c.drag);
    CHECK(std::fabs(c.lift - row[1]) < (row[0] > 18 ? 0.17 : 0.09) && std::fabs(c.moment - row[2]) < 0.025);
  }
  // Once the flow has left, it comes back only at a smaller angle.
  CHECK(s.Left(.28, 0, 0) < 0.3 && s.Left(.28, 0, 1) > 0.9 && s.Left(.22, 0, 1) < 0.1);
  // A quick pull brings more lift for a moment than any steady angle does; and a flap lifts, and turns the nose down, and pushes back.
  Memory quick;
  double best = 0;
  for (int i = 0; i < 100; ++i) {
    const double a = 0.1 + i * 0.004, follows = quick.Step(s, a, 0, 14, 0.3, 0.004);
    best = std::max(best, s.At(a, follows, quick.left, 0, 0, 2e5).lift);
  }
  double steady = 0;
  for (double a = 0; a < 0.5; a += 0.005) steady = std::max(steady, s.At(a, a, s.Left(a, 0, 0), 0, 0, 2e5).lift);
  std::printf("highest lift %.2f, pulled at one radian per second %.2f\n", steady, best);
  CHECK(best > steady + 0.01 && best < steady * 1.5);
  const auto plain = s.At(0, 0, 0, 0, 0.25, 2e5), down = s.At(0, 0, 0, 0.2, 0.25, 2e5);
  CHECK(down.lift > plain.lift + 0.3 && down.moment < plain.moment && down.hinge < -0.1 && plain.hinge > down.hinge);
  CHECK(std::fabs(s.At(kPi / 2, kPi / 2, 1, 0, 0, 2e5).drag - 1.2) < 0.05 && std::fabs(AirDensity(1000) - 1.112) < 0.002);
  std::puts("flight: PASS");
}

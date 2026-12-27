// What the air does to the aeroplane of a model in steady states, for scripts/aero. usage: airframe_table MODEL.sdf < states
// A state: speed alpha beta p q r (rad, rad/s; aerospace axes: roll right, nose up, nose right) aileron elevator rudder (rad; roll right, nose up, nose right) throttle
// Out: force and moment about the centre of mass in the same axes (x forwards, y right, z down) and the thrust; first a line with mass, centre, inertia, area, chord, span.
#include <cstdio>
#include <iostream>

#include <gz/math/Matrix3.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>

#include "../src/flight/airframe_sdf.hpp"

using namespace robosim::flight;

int main(int count, char **args) {
  if (count < 2) return 2;
  sdf::Root root;
  root.Load(args[1]);
  const auto *model = root.Model();
  if (!model) return 2;
  Airframe plane;
  for (sdf::ElementPtr e = model->Element()->FindElement("plugin"); e; e = e->GetNextElement("plugin"))
    if (e->Get<std::string>("name") == "robosim::Aircraft") plane = ReadAirframe(e->Clone());
  const auto base = model->LinkByName("base_link")->RawPose();
  double mass = 0;
  Vector3d centre;
  for (uint64_t i = 0; i < model->LinkCount(); ++i) {
    auto one = model->LinkByIndex(i)->Inertial();
    const Vector3d at = (base.Inverse() * model->LinkByIndex(i)->RawPose() * one.Pose()).Pos();
    mass += one.MassMatrix().Mass(), centre += at * one.MassMatrix().Mass();
  }
  centre /= mass;
  gz::math::Matrix3d inertia;
  for (uint64_t i = 0; i < model->LinkCount(); ++i) {
    auto one = model->LinkByIndex(i)->Inertial();
    one.SetPose(base.Inverse() * model->LinkByIndex(i)->RawPose() * one.Pose());
    const Vector3d d = one.Pose().Pos() - centre;
    const double m = one.MassMatrix().Mass();
    inertia = inertia + one.Moi() + gz::math::Matrix3d(d.Y() * d.Y() + d.Z() * d.Z(), -d.X() * d.Y(), -d.X() * d.Z(), -d.X() * d.Y(), d.X() * d.X() + d.Z() * d.Z(), -d.Y() * d.Z(),
                                                       -d.X() * d.Z(), -d.Y() * d.Z(), d.X() * d.X() + d.Y() * d.Y()) * m;
  }
  std::printf("%.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g\n", mass, centre.X(), centre.Z(), inertia(0, 0), inertia(1, 1), inertia(2, 2), plane.Area(), plane.Chord(), plane.Span());
  double v, a, b, p, q, r, roll, pitch, yaw, throttle;
  while (std::cin >> v >> a >> b >> p >> q >> r >> roll >> pitch >> yaw >> throttle) {
    Airframe one = plane;
    const double angle[4] = {-roll, roll, pitch + yaw, pitch - yaw};
    for (Surface &s : one.surfaces)
      for (Control &c : s.controls) c.angle = angle[c.joint.back() - '0'];
    Motion m;
    m.turning = {p, -q, -r};
    m.through = Vector3d(v * std::cos(a) * std::cos(b), -v * std::sin(b), -v * std::sin(a) * std::cos(b)) - m.turning.Cross(centre);
    Wrench w;
    const double dt = 0.004;
    if (throttle > 0) for (Engine &g : one.engines) g.throttle = throttle;
    else one.engines.clear();
    for (int i = 0; i < 400; ++i) w = one.Step(m, dt);
    const Vector3d t = w.torque - centre.Cross(w.force);
    std::printf("%.6g %.6g %.6g %.6g %.6g %.6g %.6g %.4f\n", w.force.X(), -w.force.Y(), -w.force.Z(), t.X(), -t.Y(), -t.Z(), one.report.thrust, one.report.stalled);
  }
}

#include "settings.hpp"

#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include <sdf/Element.hh>
#include <sdf/Model.hh>
#include <sdf/Param.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Root.hh>

namespace robosim {
namespace {

using sdf::ElementPtr;

struct Text {
  sdf::Root root;
  ElementPtr model;

  explicit Text(const std::string &text) {
    sdf::ParserConfig config;
    config.SetUnrecognizedElementsPolicy(sdf::EnforcementPolicy::LOG);  // PX4's models have some
    const auto errors = root.LoadSdfString(text, config);
    if (!root.Model()) throw std::runtime_error(errors.empty() ? "the text contains no model" : errors.front().Message());
    model = root.Model()->Element();
  }
};

std::string NameOf(const ElementPtr &e) { return e->HasAttribute("name") ? e->GetAttribute("name")->GetAsString() : ""; }

std::string Inside(const std::string &outer, const std::string &name) { return outer.empty() ? name : outer + "::" + name; }

// 2.9999999999999999e-07 is 3e-07: as few digits as bring back the same number.
std::string Short(const std::string &text) {
  std::istringstream in(text);
  std::string out;
  for (std::string word; in >> word;) {
    char *end = nullptr;
    const double value = std::strtod(word.c_str(), &end);
    if (end == word.c_str() || *end) return text;
    char number[40];
    for (int digits = 6; digits <= 17; ++digits) {
      std::snprintf(number, sizeof number, "%.*g", digits, value);
      if (std::strtod(number, nullptr) == value) break;
    }
    out += (out.empty() ? "" : " ") + std::string(word.size() <= std::string(number).size() ? word : number);
  }
  return out;
}

class Reader {
 public:
  std::vector<rs_setting> out;

  // `path` counts the children on the way down.
  void Model(const ElementPtr &model, const std::string &path, const std::string &outer) {
    Each(model, path, [&](const ElementPtr &e, const std::string &at) {
      const std::string kind = e->GetName(), name = Inside(outer, NameOf(e));
      if (kind == "model") Model(e, at, name);
      else if (kind == "link") Link(e, at, name);
      else if (kind == "joint") Leaves(e, at, "joint " + name, "", {"sensor", "pose", "parent", "child", "xyz"}), Sensors(e, at, name);
      else if (kind == "plugin") Leaves(e, at, Plugin(e), "", {});
    });
  }

 private:
  template <typename F>
  static void Each(const ElementPtr &of, const std::string &path, F &&visit) {
    int i = 0;
    for (auto e = of->GetFirstElement(); e; e = e->GetNextElement(), ++i) visit(e, path.empty() ? std::to_string(i) : path + "/" + std::to_string(i));
  }

  static std::string Plugin(const ElementPtr &e) {
    const std::string name = NameOf(e);
    const size_t cut = name.rfind(':');
    std::string out = "plugin " + (cut == std::string::npos ? name : name.substr(cut + 1));
    // A plane has one for every wing and flap.
    for (const char *part : {"joint_name", "jointName", "control_joint_name", "link_name", "linkName"})
      if (e->HasElement(part)) return out + " " + e->Get<std::string>(part);
    return out;
  }

  void Link(const ElementPtr &link, const std::string &path, const std::string &name) {
    Each(link, path, [&](const ElementPtr &e, const std::string &at) {
      const std::string kind = e->GetName(), own = Inside(name, NameOf(e));
      if (kind == "inertial") Leaves(e, at, "link " + name, "", {});
      else if (kind == "gravity" || kind == "kinematic" || kind == "enable_wind") Leaf(e, at, "link " + name, kind);
      else if (kind == "velocity_decay") Leaves(e, at, "link " + name, kind, {});
      else if (kind == "collision") Each(e, at, [&](const ElementPtr &s, const std::string &where) { if (s->GetName() == "surface") Leaves(s, where, "surface " + own, "", {}); });
      else if (kind == "light") Leaves(e, at, "light " + own, "", {});
      else if (kind == "plugin") Leaves(e, at, Plugin(e), "", {});
    });
    Sensors(link, path, name);
  }

  void Sensors(const ElementPtr &of, const std::string &path, const std::string &name) {
    Each(of, path, [&](const ElementPtr &e, const std::string &at) {
      if (e->GetName() == "sensor") Leaves(e, at, "sensor " + Inside(name, NameOf(e)), "", {});
    });
  }

  void Leaves(const ElementPtr &of, const std::string &path, const std::string &group, const std::string &before, const std::set<std::string> &without) {
    // An element that comes more than once is counted.
    std::map<std::string, int> all, seen;
    Each(of, path, [&](const ElementPtr &e, const std::string &) { ++all[e->GetName()]; });
    Each(of, path, [&](const ElementPtr &e, const std::string &at) {
      const std::string kind = e->GetName();
      const int index = seen[kind]++;
      if (without.count(kind)) return;
      std::string name = before.empty() ? kind : before + "." + kind;
      if (all[kind] > 1) name += "[" + std::to_string(index) + "]";
      if (e->GetFirstElement()) Leaves(e, at, group, name, without);
      else Leaf(e, at, group, name);
    });
  }

  void Leaf(const ElementPtr &e, const std::string &path, const std::string &group, const std::string &name) {
    const auto value = e->GetValue();
    if (!value) return;
    rs_setting s{};
    const std::string text = Short(value->GetAsString());
    // One that is cut off could not be written back.
    if (path.size() >= sizeof s.path || text.size() >= sizeof s.value) return;
    std::snprintf(s.path, sizeof s.path, "%s", path.c_str());
    std::snprintf(s.group, sizeof s.group, "%s", group.c_str());
    std::snprintf(s.name, sizeof s.name, "%s", name.c_str());
    std::snprintf(s.value, sizeof s.value, "%s", text.c_str());
    std::string about = e->GetDescription();
    std::snprintf(s.about, sizeof s.about, "%s", about.c_str());
    out.push_back(s);
  }
};

}  // namespace

std::vector<rs_setting> Settings(const std::string &sdf) {
  const Text text(sdf);
  Reader reader;
  reader.Model(text.model, "", "");
  return reader.out;
}

std::string SetSetting(const std::string &sdf, const std::string &path, const std::string &value) {
  Text text(sdf);
  ElementPtr e = text.model, up;
  std::istringstream steps(path);
  for (std::string step; e && std::getline(steps, step, '/');) {
    up = e;
    e = e->GetFirstElement();
    for (int i = std::atoi(step.c_str()); e && i > 0; --i) e = e->GetNextElement();
  }
  if (!e || e == text.model || !e->GetValue()) throw std::runtime_error("the model has no such setting any more");
  const bool mass = e->GetName() == "mass" && up->GetName() == "inertial";
  const double before = mass ? e->Get<double>() : 0;
  if (!e->GetValue()->SetFromString(value)) throw std::runtime_error("\"" + value + "\" does not fit " + e->GetName());
  if (mass) {
    const double now = e->Get<double>();
    if (!(now > 0) || !std::isfinite(now)) throw std::runtime_error("a mass has to be more than 0");
    // The same body, only heavier.
    if (const auto inertia = up->FindElement("inertia"); inertia && before > 0)
      for (auto i = inertia->GetFirstElement(); i; i = i->GetNextElement()) i->Set(i->Get<double>() * now / before);
  }
  return "<sdf version='" SDF_PROTOCOL_VERSION "'>" + text.model->ToString("") + "</sdf>";
}

}  // namespace robosim

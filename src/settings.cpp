#include "settings.hpp"

#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <stdexcept>

#include "sdf_text.hpp"

namespace robosim {
namespace {

using sdf::ElementPtr;

std::string Inside(const std::string &outer, const std::string &name) { return outer.empty() ? name : outer + "::" + name; }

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
    const std::string text = FewDigits(value->GetAsString());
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
  const SdfText text(sdf);
  Reader reader;
  reader.Model(text.model, "", "");
  return reader.out;
}

namespace {

// What names a link or a joint inside of joints and plugins goes along when it gets another name.
void Rename(const ElementPtr &in, const std::string &from, const std::string &to, bool inside) {
  for (auto e = in->GetFirstElement(); e; e = e->GetNextElement()) {
    const bool deeper = inside || e->GetName() == "joint" || e->GetName() == "plugin";
    if (inside && !e->GetFirstElement() && e->GetValue() && e->GetValue()->GetAsString() == from) e->GetValue()->SetFromString(to);
    Rename(e, from, to, deeper);
  }
}

void SetAttribute(const SdfText &text, const std::string &path, const std::string &name, const std::string &value) {
  sdf::ElementPtr up;
  const auto e = text.At(path, false, &up);
  if (!e || !e->HasAttribute(name)) throw std::runtime_error("the model has no such setting any more");
  const std::string before = e->GetAttribute(name)->GetAsString();
  if (name == "name" && e != text.model) {
    if (value.empty() || value.find("::") != std::string::npos) throw std::runtime_error("\"" + value + "\" cannot be a name");
    for (auto other = up->GetFirstElement(); other; other = other->GetNextElement())
      if (other != e && other->GetName() == e->GetName() && NameOf(other) == value) throw std::runtime_error("there is a " + e->GetName() + " called " + value + " already");
    if (e->GetName() == "link" || e->GetName() == "joint") Rename(up, before, value, false);
  }
  if (!e->GetAttribute(name)->SetFromString(value)) throw std::runtime_error("\"" + value + "\" does not fit " + name);
}

void SetShape(const SdfText &text, const std::string &path, const std::string &shape) {
  const auto e = text.At(path);
  if (!e || e->GetName() != "geometry") throw std::runtime_error("the model has no such setting any more");
  if (e->HasElement(shape)) return;
  if (!e->GetElementDescription(shape)) throw std::runtime_error("there is no shape called " + shape);
  e->ClearElements();
  e->AddElement(shape);
}

}  // namespace

std::string SetSetting(const std::string &sdf, const std::string &path, const std::string &value) {
  const SdfText text(sdf);
  if (const size_t cut = path.find_first_of("@#"); cut != std::string::npos) {
    if (path[cut] == '@') SetAttribute(text, path.substr(0, cut), path.substr(cut + 1), value);
    else SetShape(text, path.substr(0, cut), value);
    return text.Written();
  }
  ElementPtr up;
  const ElementPtr e = text.At(path, true, &up);
  if (!e || e == text.model || !e->GetValue()) throw std::runtime_error("the model has no such setting any more");
  const bool mass = e->GetName() == "mass" && up->GetName() == "inertial";
  const double before = mass ? e->Get<double>() : 0;
  if (!e->GetValue()->SetFromString(value)) throw std::runtime_error("\"" + value + "\" does not fit " + e->GetName());
  if (mass) {
    const double now = e->Get<double>();
    if (!(now > 0) || !std::isfinite(now)) throw std::runtime_error("a mass has to be more than 0");
    // The same body, only heavier.
    if (const auto inertia = up->FindElement("inertia"); inertia && before > 0)
      for (auto i = inertia->GetFirstElement(); i; i = i->GetNextElement()) {
        char few[32];  // somebody will read it: not seventeen digits
        std::snprintf(few, sizeof few, "%.7g", i->Get<double>() * now / before);
        i->Set(std::strtod(few, nullptr));
      }
  }
  return text.Written();
}

}  // namespace robosim

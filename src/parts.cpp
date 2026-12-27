#include "parts.hpp"

#include <tinyxml2.h>

#include <functional>
#include <set>

#include "model_check.hpp"
#include "sdf_text.hpp"

namespace robosim {
namespace {

using sdf::ElementPtr;

const std::set<std::string> kParts = {"model", "link", "joint", "visual", "collision", "sensor", "light", "plugin"};

std::string Under(const std::string &path, const std::string &step) { return path.empty() ? step : path + "/" + step; }

// What tells one part of a kind from another: the shape, or the type.
std::string Detail(const ElementPtr &e) {
  if (e->HasAttribute("type")) return e->GetAttribute("type")->GetAsString();
  if (e->GetName() == "plugin" && e->HasAttribute("filename")) return e->GetAttribute("filename")->GetAsString();
  if (const auto geometry = e->FindElement("geometry"))
    if (const auto shape = geometry->GetFirstElement()) return shape->GetName();
  return "";
}

void Find(const ElementPtr &of, const std::string &path, int parent, std::vector<rs_part> &out) {
  int i = 0;
  for (auto e = of->GetFirstElement(); e; e = e->GetNextElement(), ++i) {
    if (!kParts.count(e->GetName())) continue;
    rs_part p{};
    const std::string at = Under(path, std::to_string(i));
    if (at.size() >= sizeof p.path) continue;
    std::snprintf(p.path, sizeof p.path, "%s", at.c_str());
    std::snprintf(p.kind, sizeof p.kind, "%s", e->GetName().c_str());
    std::snprintf(p.name, sizeof p.name, "%s", NameOf(e).c_str());
    std::snprintf(p.detail, sizeof p.detail, "%s", Detail(e).c_str());
    p.parent = parent;
    out.push_back(p);
    if (e->GetName() != "plugin") Find(e, at, static_cast<int>(out.size()) - 1, out);
  }
}

// All that can be set in one part, also what its text leaves out.
class Form {
 public:
  std::vector<rs_setting> out;

  Form(const ElementPtr &part, const std::string &path) : kind_(part->GetName()), type_(Detail(part)) {
    for (const char *name : {"name", "type", "filename"})
      if (part->HasAttribute(name)) Put(path + "@" + name, name, part->GetAttribute(name)->GetAsString(), part->GetAttribute(name)->GetDescription());
    There(part, path, "");
  }

 private:
  void Put(const std::string &path, const std::string &name, const std::string &value, std::string about) {
    rs_setting s{};
    const std::string text = FewDigits(value);
    if (path.size() >= sizeof s.path || text.size() >= sizeof s.value) return;
    std::snprintf(s.path, sizeof s.path, "%s", path.c_str());
    std::snprintf(s.group, sizeof s.group, "%s", kind_.c_str());
    std::snprintf(s.name, sizeof s.name, "%s", name.c_str());
    std::snprintf(s.value, sizeof s.value, "%s", text.c_str());
    std::snprintf(s.about, sizeof s.about, "%s", about.c_str());
    out.push_back(s);
  }

  // What would only fill the form, or belongs to another kind of the part.
  bool Useful(const std::string &name, const std::string &of) const {
    static const std::set<std::string> never = {"frame", "script", "shader", "bullet", "torsional", "soft_contact", "specular", "physics", "gripper", "audio_sink", "audio_source",
                                                "battery", "projector", "particle_emitter", "state", "sonar", "ray", "contact_response", "placement_frame", "include", "model", "auto_inertia_params",
                                                "render_order", "double_sided", "collide_without_contact", "collide_without_contact_bitmask", "category_bitmask", "poissons_ratio", "elastic_modulus",
                                                "transparency_cast", "visibility_mask", "origin", "must_be_loop_joint", "lens"};
    if (kParts.count(name) || never.count(name)) return false;
    if (kind_ == "sensor" && of.empty()) {
      static const std::set<std::string> kinds = {"camera", "lidar", "imu", "contact", "navsat", "gps", "force_torque", "magnetometer", "altimeter", "air_pressure", "air_speed", "logical_camera", "transceiver", "rfid", "rfidtag"};
      if (kinds.count(name)) {
        if (type_.find("camera") != std::string::npos && type_ != "logical_camera") return name == "camera";
        if (type_.find("lidar") != std::string::npos || type_ == "ray" || type_ == "gpu_ray") return name == "lidar";
        return name == type_;
      }
    }
    if (kind_ == "joint") {
      if (name == "axis2") return type_ == "universal" || type_ == "revolute2";
      if (name == "axis") return type_ != "fixed" && type_ != "ball";
      if (name == "thread_pitch" || name == "screw_thread_pitch") return type_ == "screw";
      if (name.rfind("gearbox", 0) == 0) return type_ == "gearbox";
    }
    return of != "geometry";  // it has one shape and not all of them
  }

  void There(const ElementPtr &of, const std::string &path, const std::string &before) {
    std::map<std::string, int> all, seen;
    for (auto e = of->GetFirstElement(); e; e = e->GetNextElement()) ++all[e->GetName()];
    int i = 0;
    for (auto e = of->GetFirstElement(); e; e = e->GetNextElement(), ++i) {
      const std::string kind = e->GetName(), at = Under(path, std::to_string(i));
      const int index = seen[kind]++;
      if (kParts.count(kind)) continue;
      std::string name = before.empty() ? kind : before + "." + kind;
      if (all[kind] > 1) name += "[" + std::to_string(index) + "]";
      if (kind == "geometry")
        if (const auto shape = e->GetFirstElement()) Put(at + "#shape", name, shape->GetName(), "Which shape it has");
      if (e->GetValue() && !e->GetFirstElement()) Put(at, name, e->GetValue()->GetAsString(), e->GetDescription());
      else There(e, at, name);
    }
    if (kind_ == "plugin") return;  // nobody knows what else a plugin reads
    for (size_t k = 0; k < of->GetElementDescriptionCount(); ++k)
      if (const auto d = of->GetElementDescription(static_cast<unsigned>(k)); d && !all.count(d->GetName()) && Useful(d->GetName(), before)) Missing(d, path, before, 0);
  }

  void Missing(const ElementPtr &d, const std::string &path, const std::string &before, int depth) {
    const std::string at = Under(path, "+" + d->GetName()), name = before.empty() ? d->GetName() : before + "." + d->GetName();
    if (d->GetElementDescriptionCount() == 0) {
      if (!d->GetValue()) return;
      const std::string usual = FewDigits(d->GetValue()->GetDefaultAsString());
      Put(at, name, "", d->GetDescription() + (usual.empty() || usual == "__default__" ? "" : "\nNot set; usually " + usual));
      return;
    }
    if (depth >= 3) return;
    for (size_t k = 0; k < d->GetElementDescriptionCount(); ++k)
      if (const auto c = d->GetElementDescription(static_cast<unsigned>(k)); c && Useful(c->GetName(), name)) Missing(c, at, name, depth + 1);
  }

  std::string kind_, type_;
};

// The text as sdformat writes it, so that the children are where the paths say.
struct Written {
  tinyxml2::XMLDocument file;
  tinyxml2::XMLElement *model = nullptr;

  explicit Written(const std::string &sdf) {
    if (file.Parse(SdfText(sdf).Written().c_str()) != tinyxml2::XML_SUCCESS) throw std::runtime_error("the model's text is not XML");
    model = file.RootElement()->FirstChildElement("model");
  }
  tinyxml2::XMLElement *At(const std::string &path) const {
    auto *e = model;
    std::istringstream steps(path);
    for (std::string step; e && std::getline(steps, step, '/');) {
      e = e->FirstChildElement();
      for (int i = std::atoi(step.c_str()); e && i > 0; --i) e = e->NextSiblingElement();
    }
    if (!e) throw std::runtime_error("the model has no such part any more");
    return e;
  }
  std::string Checked() const {
    tinyxml2::XMLPrinter out;
    file.Print(&out);
    return SdfText(out.CStr()).Written();
  }
};

const char *Name(const tinyxml2::XMLElement *e) { return e->Attribute("name") ? e->Attribute("name") : ""; }

}  // namespace

std::vector<rs_part> Parts(const std::string &sdf) {
  const SdfText text(sdf);
  std::vector<rs_part> out;
  Find(text.model, "", -1, out);
  return out;
}

std::vector<rs_setting> PartSettings(const std::string &sdf, const std::string &path) {
  const SdfText text(sdf);
  const auto part = text.At(path);
  if (!part) throw std::runtime_error("the model has no such part any more");
  return Form(part, path).out;
}

std::string PartText(const std::string &sdf, const std::string &path) {
  const Written text(sdf);
  tinyxml2::XMLPrinter out;
  text.At(path)->Accept(&out);
  return out.CStr();
}

std::string AddPart(const std::string &sdf, const std::string &path, const std::string &part) {
  Written text(sdf);
  auto *to = text.At(path);
  tinyxml2::XMLDocument piece;
  if (piece.Parse(part.c_str()) != tinyxml2::XML_SUCCESS || !piece.RootElement()) throw std::runtime_error(std::string("the new part is not XML: ") + piece.ErrorStr());
  for (auto *e = piece.RootElement(); e; e = e->NextSiblingElement()) {
    const std::string kind = e->Name(), into = to->Name();
    if (!kParts.count(kind)) throw std::runtime_error("<" + kind + "> is no part of a model");
    const bool fits = into == "model" ? kind == "link" || kind == "joint" || kind == "plugin" || kind == "model"
                      : into == "link" ? kind == "visual" || kind == "collision" || kind == "sensor" || kind == "light"
                      : into == "joint" ? kind == "sensor" : into == "sensor" && kind == "plugin";
    if (!fits) throw std::runtime_error("a " + into + " cannot hold a " + kind);
    auto *added = e->DeepClone(&text.file)->ToElement();
    // Two of a kind cannot have the same name; a plugin may.
    const std::string wanted = Name(e);
    if (kind != "plugin") {
      std::set<std::string> taken;
      for (auto *o = to->FirstChildElement(); o; o = o->NextSiblingElement()) taken.insert(Name(o));
      std::string name = wanted.empty() ? kind : wanted;
      for (int n = 2; taken.count(name); ++n) name = (wanted.empty() ? kind : wanted) + "_" + std::to_string(n);
      added->SetAttribute("name", name.c_str());
    }
    to->InsertEndChild(added);
  }
  const std::string out = text.Checked();
  const auto before = Parts(sdf).size(), after = Parts(out).size();
  if (after <= before) throw std::runtime_error("the new part does not fit there");
  return out;
}

std::string RemovePart(const std::string &sdf, const std::string &path) {
  Written text(sdf);
  auto *e = text.At(path);
  if (e == text.model) throw std::runtime_error("that is the whole model");
  auto *of = e->Parent()->ToElement();
  if (std::string(e->Name()) == "link") {
    int links = 0;
    for (auto *o = of->FirstChildElement("link"); o; o = o->NextSiblingElement("link")) ++links;
    if (links < 2 && !of->FirstChildElement("model")) throw std::runtime_error("a model needs a link");
    // A joint without one of its links is none.
    const std::string name = Name(e);
    for (auto *joint = of->FirstChildElement("joint"); joint;) {
      auto *next = joint->NextSiblingElement("joint");
      for (const char *side : {"parent", "child"})
        if (const auto *s = joint->FirstChildElement(side); s && s->GetText() && name == s->GetText()) {
          of->DeleteChild(joint);
          break;
        }
      joint = next;
    }
  }
  of->DeleteChild(e);
  return text.Checked();
}

}  // namespace robosim

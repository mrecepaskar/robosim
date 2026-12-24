#include "change.hpp"

#include <tinyxml2.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace robosim {
namespace {
using Element = tinyxml2::XMLElement;

bool Is(const Element &e, const char *name) { return !std::strcmp(e.Name(), name); }
bool Inside(const Element &e, const char *name) {
  const auto *parent = e.Parent() ? e.Parent()->ToElement() : nullptr;
  return parent && Is(*parent, name);
}

void Walk(Element &from, const std::function<void(Element &)> &visit) {
  for (auto *e = from.FirstChildElement(); e; e = e->NextSiblingElement()) {
    if (Is(*e, "plugin")) continue;  // its settings are its own
    visit(*e);
    Walk(*e, visit);
  }
}

// Multiplies the first `count` numbers of the text; "inf" stays what it is.
void Multiply(Element &e, double factor, size_t count = 3) {
  std::istringstream in(e.GetText() ? e.GetText() : "");
  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  std::string word;
  for (size_t i = 0; in >> word; ++i) {
    if (i) out << ' ';
    if (i < count) out << std::stod(word) * factor;
    else out << word;
  }
  e.SetText(out.str().c_str());
}

Element &Child(Element &of, const char *name) {
  if (auto *found = of.FirstChildElement(name)) return *found;
  return *of.InsertNewChildElement(name);
}

void SetColor(Element &e, const float color[3]) {
  // The fourth number, how opaque it is, stays.
  std::istringstream in(e.GetText() ? e.GetText() : "");
  double c[4] = {1, 1, 1, 1};
  for (double &v : c)
    if (!(in >> v)) { c[3] = 1; break; }
  std::ostringstream out;
  out << color[0] << ' ' << color[1] << ' ' << color[2] << ' ' << c[3];
  e.SetText(out.str().c_str());
}

void Scale(Element &model, double s) {
  if (model.FirstChildElement("plugin"))
    throw std::runtime_error("this model has plugins, whose settings would no longer fit another size");
  Walk(model, [&](Element &e) {
    if (Is(e, "pose")) {
      if (e.Parent() != &model) Multiply(e, s);  // where the model stands is not its size
    } else if (Is(e, "mass") && Inside(e, "inertial")) {
      Multiply(e, s * s * s);
    } else if (Inside(e, "inertia")) {
      Multiply(e, s * s * s * s * s);
    } else if (Inside(e, "box") || Inside(e, "sphere") || Inside(e, "cylinder") || Inside(e, "capsule") || Inside(e, "cone") ||
               Inside(e, "ellipsoid")) {
      Multiply(e, s);
    } else if (Is(e, "size") && (Inside(e, "plane") || Inside(e, "heightmap"))) {
      Multiply(e, s);
    } else if (Is(e, "pos") && Inside(e, "heightmap")) {
      Multiply(e, s);
    } else if (Inside(e, "polyline")) {
      Multiply(e, s);
    } else if (Is(e, "mesh")) {
      auto *scale = e.FirstChildElement("scale");
      if (!scale) (scale = e.InsertNewChildElement("scale"))->SetText("1 1 1");
      Multiply(*scale, s);
    } else if (Is(e, "range") && Inside(e, "attenuation")) {
      Multiply(e, s);
    } else if (Is(e, "joint") && e.Attribute("type", "prismatic")) {
      for (auto *axis = e.FirstChildElement("axis"); axis; axis = axis->NextSiblingElement("axis"))
        if (auto *limit = axis->FirstChildElement("limit"))
          for (const char *end : {"lower", "upper"})
            if (auto *at = limit->FirstChildElement(end)) Multiply(*at, s);
    }
  });
}
}  // namespace

std::string ChangeSdf(const std::string &sdf, const rs_change &change) {
  tinyxml2::XMLDocument file;
  if (file.Parse(sdf.c_str()) != tinyxml2::XML_SUCCESS) throw std::runtime_error("the model's text is not XML");
  auto *root = file.RootElement();
  auto *model = root ? root->FirstChildElement("model") : nullptr;
  if (!model) throw std::runtime_error("the text contains no model");
  if (!(change.scale > 0) || !std::isfinite(change.scale) || !(change.brightness >= 0) || !std::isfinite(change.brightness))
    throw std::runtime_error("size and brightness have to be positive numbers");
  if (change.scale != 1) Scale(*model, change.scale);
  std::vector<Element *> visuals, lights;
  Walk(*model, [&](Element &e) {
    if (Is(e, "visual")) visuals.push_back(&e);
    if (Is(e, "light")) lights.push_back(&e);
  });
  // The colour of a lamp is that of its light, not of its post.
  if (change.set_color && lights.empty())
    for (auto *v : visuals) {
      auto &material = Child(*v, "material");
      if (auto *script = material.FirstChildElement("script")) material.DeleteChild(script);  // would win over the numbers
      SetColor(Child(material, "ambient"), change.color);
      SetColor(Child(material, "diffuse"), change.color);
    }
  for (auto *l : lights) {
    if (change.set_color) SetColor(Child(*l, "diffuse"), change.color);
    if (change.brightness != 1) {
      auto &intensity = Child(*l, "intensity");
      if (!intensity.GetText()) intensity.SetText("1");
      Multiply(intensity, change.brightness);
    }
  }
  tinyxml2::XMLPrinter out;
  file.Print(&out);
  return out.CStr();
}

}  // namespace robosim

// The text of one model as sdformat understands it. A place in it is written as the numbers of the children on the way down:
// "2/0" is the first child of the third. "+name" stands for a child that is not there yet, "@name" at the end for an attribute
// and "#shape" at the end of a geometry for which shape it has.
#pragma once

#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <stdexcept>
#include <string>

#include <sdf/Element.hh>
#include <sdf/Model.hh>
#include <sdf/Param.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Root.hh>

namespace robosim {

struct SdfText {
  sdf::Root root;
  sdf::ElementPtr model;

  explicit SdfText(const std::string &text) {
    sdf::ParserConfig config;
    config.SetUnrecognizedElementsPolicy(sdf::EnforcementPolicy::LOG);  // PX4's models have some
    const auto errors = root.LoadSdfString(text, config);
    if (!root.Model()) throw std::runtime_error(errors.empty() ? "the text contains no model" : errors.front().Message());
    model = root.Model()->Element();
  }
  std::string Written() const { return "<sdf version='" SDF_PROTOCOL_VERSION "'>" + model->ToString("") + "</sdf>"; }

  // Null when the text has no such place. Children that a "+" names are made when `make` is set.
  sdf::ElementPtr At(const std::string &path, bool make = false, sdf::ElementPtr *parent = nullptr) const {
    sdf::ElementPtr e = model, up;
    std::istringstream steps(path);
    for (std::string step; e && std::getline(steps, step, '/');) {
      up = e;
      if (step[0] == '+') {
        const std::string name = step.substr(1);
        e = e->HasElement(name) ? e->GetElement(name) : make ? e->AddElement(name) : nullptr;
        continue;
      }
      e = e->GetFirstElement();
      for (int i = std::atoi(step.c_str()); e && i > 0; --i) e = e->GetNextElement();
    }
    if (parent) *parent = up;
    return e;
  }
};

inline std::string NameOf(const sdf::ElementPtr &e) { return e->HasAttribute("name") ? e->GetAttribute("name")->GetAsString() : ""; }

// 2.9999999999999999e-07 is 3e-07: as few digits as bring back the same number.
inline std::string FewDigits(const std::string &text) {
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

}  // namespace robosim

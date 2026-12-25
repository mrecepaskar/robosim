// "speed=6 record="two words"": how other programs, agents and the window tell the core something, and what it answers.
#pragma once

#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robosim {

struct Word {
  std::string key, text;
  double Number() const {
    char *end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (text.empty() || *end || !std::isfinite(value)) throw std::runtime_error(key + "=" + text + " is not a number");
    return value;
  }
  double Number(double least, double most) const {
    const double value = Number();
    if (value < least || value > most) {
      std::ostringstream out;
      out << key << " goes from " << least << " to " << most;
      throw std::runtime_error(out.str());
    }
    return value;
  }
  bool Yes() const {
    if (text.empty() || text == "1" || text == "yes" || text == "true" || text == "on") return true;
    if (text == "0" || text == "no" || text == "false" || text == "off") return false;
    throw std::runtime_error(key + " is yes or no");
  }
};

/// Throws std::runtime_error when a quote is missing. A word without "=" has no text.
inline std::vector<Word> Words(const std::string &said) {
  std::vector<Word> out;
  for (size_t at = 0; at < said.size();) {
    if (std::isspace(static_cast<unsigned char>(said[at]))) { ++at; continue; }
    Word word;
    while (at < said.size() && said[at] != '=' && !std::isspace(static_cast<unsigned char>(said[at]))) word.key += said[at++];
    if (at < said.size() && said[at] == '=') {
      if (++at < said.size() && said[at] == '"') {
        const size_t end = said.find('"', at + 1);
        if (end == std::string::npos) throw std::runtime_error("a quote is missing");
        word.text = said.substr(at + 1, end - at - 1), at = end + 1;
      } else {
        while (at < said.size() && !std::isspace(static_cast<unsigned char>(said[at]))) word.text += said[at++];
      }
    }
    out.push_back(std::move(word));
  }
  return out;
}

inline std::string Quoted(const std::string &text) { return text.find(' ') == std::string::npos && !text.empty() ? text : '"' + text + '"'; }

/// Which of these "MODEL/SENSOR" is meant: the whole name, the model or the sensor alone, or any part, as long as only one fits. -1: none, or several.
inline int Meant(const std::vector<std::string> &names, const std::string &name) {
  if (name.empty()) return -1;
  int best = -1, rank = 0, fit = 0;
  for (size_t i = 0; i < names.size(); ++i) {
    const std::string &own = names[i];
    const bool side = own.rfind(name + "/", 0) == 0 || (own.size() > name.size() && own.compare(own.size() - name.size() - 1, std::string::npos, "/" + name) == 0);
    const int how = own == name ? 3 : side ? 2 : own.find(name) != std::string::npos ? 1 : 0;
    if (how > rank) best = static_cast<int>(i), rank = how, fit = 1;
    else if (how && how == rank) ++fit;
  }
  return fit == 1 ? best : -1;
}

}  // namespace robosim

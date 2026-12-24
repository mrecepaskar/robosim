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

}  // namespace robosim

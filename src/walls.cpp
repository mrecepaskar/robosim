#include "walls.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "words.hpp"

namespace robosim {
namespace {

std::vector<double> Numbers(const std::string &text, char apart) {
  std::vector<double> out;
  std::istringstream in(text);
  for (std::string one; std::getline(in, one, apart);) out.push_back(Word{"\"" + text + "\"", one}.Number());
  return out;
}

struct Opening { double at, width, sill, top; };
struct Point { double x, y; };

class Writer {
 public:
  explicit Writer(const std::string &color) {
    out_ << std::setprecision(6);
    wall_ = "<material><ambient>" + color + " 1</ambient><diffuse>" + color + " 1</diffuse><specular>0.02 0.02 0.02 1</specular><pbr><metal><roughness>0.92</roughness><metalness>0</metalness></metal></pbr></material>";
  }
  void Wall(double from, double to, double low, double high) { Box("wall", from, to, low, high, thick, wall_, true); }
  void Frame(double from, double to, double low, double high) {
    Box("frame", from, to, low, high, thick + 0.03, "<material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>", false);
  }
  void Glass(double from, double to, double low, double high) {
    Box("glass", from, to, low, high, 0.012,
        "<transparency>0.8</transparency><cast_shadows>false</cast_shadows><material><ambient>0.75 0.85 0.88 1</ambient><diffuse>0.75 0.85 0.88 1</diffuse><specular>0.9 0.9 0.9 1</specular></material>", true);
  }
  std::string Text() const { return out_.str(); }

  double thick = 0.15, turn = 0;
  Point start{};

 private:
  // `from` and `to` along the wall, metres from its start.
  void Box(const char *what, double from, double to, double low, double high, double wide, const std::string &look, bool solid) {
    if (to - from < 1e-4 || high - low < 1e-4) return;
    const double middle = (from + to) / 2;
    std::ostringstream shape;
    shape << std::setprecision(6) << "<pose>" << start.x + middle * std::cos(turn) << ' ' << start.y + middle * std::sin(turn) << ' ' << (low + high) / 2 << " 0 0 " << turn
          << "</pose><geometry><box><size>" << to - from << ' ' << wide << ' ' << high - low << "</size></box></geometry>";
    out_ << "<visual name=\"" << what << count_ << "\">" << shape.str() << look << "</visual>";
    if (solid) out_ << "<collision name=\"" << what << count_ << "\">" << shape.str() << "</collision>";
    out_ << '\n';
    ++count_;
  }
  std::ostringstream out_;
  std::string wall_;
  int count_ = 0;
};

std::string Escaped(const std::string &text) {
  std::string out;
  for (const char c : text) {
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '"') out += "&quot;";
    else out += c;
  }
  return out;
}

}  // namespace

std::string WallsSdf(const std::string &said) {
  std::vector<Point> points;
  std::map<size_t, std::vector<Opening>> openings;
  bool closed = false;
  double height = 2.6, thick = 0.15, z = 0;
  std::string name = "room", color = "0.86 0.84 0.8";
  for (const Word &w : Words(said)) {
    if (w.key == "points") {
      std::istringstream in(w.text);
      for (std::string one; in >> one;) {
        const auto p = Numbers(one, ',');
        if (p.size() != 2) throw std::runtime_error("points are X,Y X,Y ... in metres");
        points.push_back({p[0], p[1]});
      }
    } else if (w.key == "openings") {
      std::istringstream in(w.text);
      for (std::string one; in >> one;) {
        const auto o = Numbers(one, ':');
        if (o.size() != 5 || o[0] < 0 || o[0] != std::floor(o[0])) throw std::runtime_error("openings are WALL:AT:WIDTH:SILL:TOP ..., the walls counted from 0");
        openings[static_cast<size_t>(o[0])].push_back({o[1], o[2], o[3], o[4]});
      }
    } else if (w.key == "closed") closed = w.Yes();
    else if (w.key == "height") height = w.Number(0.05, 100);
    else if (w.key == "thickness") thick = w.Number(0.01, 5);
    else if (w.key == "z") z = w.Number();
    else if (w.key == "name") name = w.text;
    else if (w.key == "color") {
      const auto c = Numbers(w.text, ',');
      if (c.size() != 3) throw std::runtime_error("color is R,G,B, each from 0 to 1");
      std::ostringstream out;
      for (const double v : c) out << std::clamp(v, 0.0, 1.0) << ' ';
      color = out.str();
      color.pop_back();
    } else throw std::runtime_error("walls have no " + w.key + "; there are: name, points, closed, height, thickness, color, z, openings");
  }
  if (name.empty()) throw std::runtime_error("the walls need a name");
  if (closed && points.size() > 1 && std::hypot(points.front().x - points.back().x, points.front().y - points.back().y) < 1e-6) points.pop_back();
  if (points.size() < (closed ? 3 : 2)) throw std::runtime_error(closed ? "a room needs three corners" : "a wall needs two ends");
  if (points.size() > 1000) throw std::runtime_error("more than 1000 corners");
  const size_t corners = points.size(), walls = closed ? corners : corners - 1;
  for (const auto &[wall, all] : openings)
    if (wall >= walls) throw std::runtime_error("there is no wall " + std::to_string(wall) + "; they go from 0 to " + std::to_string(walls - 1));

  const Point origin = points[0];
  const auto along = [&](size_t i) {
    const Point &a = points[i % corners], &b = points[(i + 1) % corners];
    return std::atan2(b.y - a.y, b.x - a.x);
  };
  // At a corner both walls go on until their outer edges meet.
  const auto beyond = [&](size_t before) {
    const double bend = std::abs(std::remainder(along(before + 1) - along(before), 2 * M_PI));
    return std::min(thick / 2 * std::tan(std::min(bend, 3.0) / 2), thick);
  };
  Writer out(color);
  out.thick = thick;
  for (size_t i = 0; i < walls; ++i) {
    const Point &a = points[i], &b = points[(i + 1) % corners];
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < 0.01) throw std::runtime_error("wall " + std::to_string(i) + " is shorter than a centimetre");
    out.start = {a.x - origin.x, a.y - origin.y}, out.turn = along(i);
    double from = i || closed ? -beyond(i ? i - 1 : corners - 1) : 0;
    const double end = length + (closed || i + 1 < walls ? beyond(i) : 0);
    auto holes = openings[i];
    std::sort(holes.begin(), holes.end(), [](const Opening &x, const Opening &y) { return x.at < y.at; });
    double free = 0;
    for (const Opening &o : holes) {
      const double left = o.at - o.width / 2, right = o.at + o.width / 2;
      if (o.width < 0.05 || o.sill < 0 || o.top <= o.sill || o.top > height + 1e-9)
        throw std::runtime_error("an opening in wall " + std::to_string(i) + " needs a width, and a top between its sill and the height of the wall");
      if (left < free - 1e-9 || right > length + 1e-9) throw std::runtime_error("an opening does not fit into wall " + std::to_string(i));
      free = right;
      out.Wall(from, left, 0, height);
      out.Wall(left, right, 0, o.sill);
      out.Wall(left, right, o.top, height);
      const double edge = std::min(0.05, o.width / 4), upper = std::max(o.top - 0.05, (o.top + o.sill) / 2);
      out.Frame(left, left + edge, o.sill, o.top), out.Frame(right - edge, right, o.sill, o.top), out.Frame(left + edge, right - edge, upper, o.top);
      if (o.sill > 0) {
        const double lower = std::min(o.sill + 0.05, upper);
        out.Frame(left + edge, right - edge, o.sill, lower);
        out.Glass(left + edge, right - edge, lower, upper);
      }
      from = right;
    }
    out.Wall(from, end, 0, height);
  }
  std::ostringstream sdf;
  sdf << std::setprecision(9) << "<?xml version=\"1.0\"?>\n<sdf version=\"1.9\" xmlns:robosim=\"https://robosim.dev\">\n<model name=\"" << Escaped(name) << "\">\n<static>true</static>\n<pose>"
      << origin.x << ' ' << origin.y << ' ' << z << " 0 0 0</pose>\n<robosim:walls>" << Escaped(said) << "</robosim:walls>\n<link name=\"walls\">\n" << out.Text() << "</link>\n</model>\n</sdf>\n";
  return sdf.str();
}

std::string WallsWords(const std::string &sdf) {
  tinyxml2::XMLDocument file;
  if (file.Parse(sdf.c_str()) != tinyxml2::XML_SUCCESS || !file.RootElement()) return "";
  const auto *root = file.RootElement();
  const auto *model = std::string(root->Name()) == "model" ? root : root->FirstChildElement("model");
  const auto *walls = model ? model->FirstChildElement("robosim:walls") : nullptr;
  return walls && walls->GetText() ? walls->GetText() : "";
}

}  // namespace robosim

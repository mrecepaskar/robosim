// The plan of a room, against its measures.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "robosim/core.h"

static int failures = 0;
#define CHECK(ok) do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); ++failures; } } while (0)

struct Plan {
  int columns = 0, rows = 0;
  std::vector<unsigned char> cells;
  // From -8 to 8 m in both directions.
  int At(double x, double y) const { return cells[(rows - 1 - static_cast<int>((y + 8) / 0.05)) * columns + static_cast<int>((x + 8) / 0.05)]; }
};
static Plan Read(const std::string &file) {
  Plan p;
  std::ifstream in(file, std::ios::binary);
  std::string line;
  std::getline(in, line), std::getline(in, line);
  in >> p.columns >> p.rows, std::getline(in, line), std::getline(in, line);
  p.cells.resize(static_cast<size_t>(p.columns) * p.rows);
  in.read(reinterpret_cast<char *>(p.cells.data()), p.cells.size());
  return p;
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  const std::string out = argv[3];
  std::filesystem::remove_all(out);
  char error[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, error, sizeof error);
  if (!w) return std::fprintf(stderr, "%s\n", error), 1;
  rs_step(w, 10);
  const auto tell = [&](const std::string &words) {
    char answer[2048] = "";
    rs_tell(w, "map", words.c_str(), answer, sizeof answer);
    std::printf("%s\n", answer);
    return std::string(answer);
  };
  const std::string said = tell("to=" + out + "/room.yaml size=16x16 from=1,1");
  CHECK(said.find("cells=320x320 resolution=0.05 origin=-8,-8") != std::string::npos);
  const Plan p = Read(out + "/room.pgm");
  CHECK(p.columns == 320 && p.rows == 320);
  constexpr int kFull = 0, kFree = 254, kUnknown = 205;
  CHECK(p.At(1, 1) == kFree && p.At(7, 7) == kFree);                       // through the door to the outside
  CHECK(p.At(0, 4.02) == kFull && p.At(0, 3.97) == kFree);                 // the wall begins at 4 m
  CHECK(p.At(-5.02, 0) == kFull && p.At(5.02, 2) == kFull && p.At(5.1, 0) == kFree);
  CHECK(p.At(-3, 2) == kUnknown && p.At(-2.03, 2) == kFull && p.At(-1.97, 2) == kFree);  // inside of the cupboard
  CHECK(p.At(2, -2) == kFree && p.At(1.77, -2) == kFree);                  // what moves is not in it
  CHECK(p.At(0, 0) == kFree);                                              // the beam is above the robot
  tell("to=" + out + "/all size=16x16 from=1,1 all=yes high=2");
  const Plan q = Read(out + "/all.pgm");
  CHECK(q.At(1.77, -2) == kFull && q.At(0, 0.13) == kFull);
  CHECK(tell("to=" + out + "/own from=1,1").find("cells=248x208") != std::string::npos);  // 10.4 x 8.4 m and a metre around
  CHECK(tell("to=" + out + "/room").find("exists already") != std::string::npos);
  CHECK(tell("to=" + out + "/x from=-5.02,0").find("something stands at") != std::string::npos);
  CHECK(tell("to=" + out + "/x size=5").find("two numbers") != std::string::npos);
  std::ifstream about(out + "/room.yaml");
  const std::string text((std::istreambuf_iterator<char>(about)), {});
  CHECK(text.find("image: room.pgm\nmode: trinary\nresolution: 0.05\norigin: [-8, -8, 0]") != std::string::npos);
  rs_close(w);
  std::puts(failures ? "map: FAIL" : "map: PASS");
  return failures != 0;
}

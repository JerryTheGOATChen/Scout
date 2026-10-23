#include "scout_mission/png.hpp"

#include <zlib.h>

#include <fstream>
#include <stdexcept>

namespace scout_mission
{

namespace
{

void put32(std::string & out, uint32_t v)
{
  for (int shift = 24; shift >= 0; shift -= 8) {out += static_cast<char>((v >> shift) & 0xFF);}
}

void chunk(std::ofstream & f, const char * tag, const std::string & data)
{
  std::string c;
  put32(c, static_cast<uint32_t>(data.size()));
  const std::string body = std::string(tag, 4) + data;
  c += body;
  put32(c, static_cast<uint32_t>(
      crc32(0, reinterpret_cast<const Bytef *>(body.data()), static_cast<uInt>(body.size()))));
  f.write(c.data(), static_cast<std::streamsize>(c.size()));
}

}  // namespace

void writePng(const std::string & path, int width, int height, const std::vector<uint8_t> & rgb)
{
  if (width <= 0 || height <= 0 || rgb.size() != static_cast<size_t>(width) * height * 3) {
    throw std::runtime_error("writePng: image size doesn't match the data");
  }
  // every row starts with filter type 0 (none)
  std::string raw;
  raw.reserve(rgb.size() + height);
  for (int y = 0; y < height; ++y) {
    raw += '\0';
    raw.append(reinterpret_cast<const char *>(rgb.data()) + static_cast<size_t>(y) * width * 3,
      static_cast<size_t>(width) * 3);
  }
  uLongf zlen = compressBound(raw.size());
  std::string z(zlen, '\0');
  if (compress2(reinterpret_cast<Bytef *>(z.data()), &zlen,
    reinterpret_cast<const Bytef *>(raw.data()), raw.size(), 6) != Z_OK)
  {
    throw std::runtime_error("writePng: zlib failed");
  }
  z.resize(zlen);

  std::ofstream f(path, std::ios::binary);
  if (!f) {throw std::runtime_error("cannot write " + path);}
  f.write("\x89PNG\r\n\x1a\n", 8);
  std::string ihdr;
  put32(ihdr, static_cast<uint32_t>(width));
  put32(ihdr, static_cast<uint32_t>(height));
  ihdr += std::string("\x08\x02\x00\x00\x00", 5);  // 8 bit, RGB, deflate, no filter, no interlace
  chunk(f, "IHDR", ihdr);
  chunk(f, "IDAT", z);
  chunk(f, "IEND", "");
  if (!f) {throw std::runtime_error("cannot write " + path);}
}

}  // namespace scout_mission

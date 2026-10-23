#include <gtest/gtest.h>
#include <zlib.h>

#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "scout_mission/png.hpp"

namespace
{

uint32_t be32(const std::string & d, size_t at)
{
  return (static_cast<uint8_t>(d[at]) << 24) | (static_cast<uint8_t>(d[at + 1]) << 16) |
         (static_cast<uint8_t>(d[at + 2]) << 8) | static_cast<uint8_t>(d[at + 3]);
}

}  // namespace

TEST(Png, IsValid)
{
  std::vector<uint8_t> rgb;
  for (int i = 0; i < 4; ++i) {rgb.insert(rgb.end(), {255, 0, 0});}
  for (int i = 0; i < 4; ++i) {rgb.insert(rgb.end(), {0, 0, 255});}
  const std::string path = testing::TempDir() + "scout_test.png";
  scout_mission::writePng(path, 4, 2, rgb);
  std::ifstream f(path, std::ios::binary);
  const std::string data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  std::remove(path.c_str());
  ASSERT_GT(data.size(), 33u);
  EXPECT_EQ(data.substr(0, 8), std::string("\x89PNG\r\n\x1a\n", 8));
  EXPECT_EQ(be32(data, 16), 4u);
  EXPECT_EQ(be32(data, 20), 2u);
  const size_t idat = data.find("IDAT");
  ASSERT_NE(idat, std::string::npos);
  const uint32_t n = be32(data, idat - 4);
  std::vector<uint8_t> raw(2 * (1 + 12));
  uLongf raw_len = raw.size();
  ASSERT_EQ(uncompress(raw.data(), &raw_len,
    reinterpret_cast<const Bytef *>(data.data() + idat + 4), n), Z_OK);
  std::vector<uint8_t> expected;
  expected.push_back(0);
  expected.insert(expected.end(), rgb.begin(), rgb.begin() + 12);
  expected.push_back(0);
  expected.insert(expected.end(), rgb.begin() + 12, rgb.end());
  EXPECT_EQ(raw, expected);
}

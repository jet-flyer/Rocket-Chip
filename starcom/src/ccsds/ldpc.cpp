// Encodes (2048, 1024) LDPC blocks and applies the Proximity-1 randomizer.
// No state.
// Book: CCSDS 131.0-B-6 section 8.4. CCSDS 211.2-B-3 sections 3.4.4 and 3.4.5.

#include "starcom/ccsds/ldpc.h"

#include "starcom/ccsds/types.h"

#include <algorithm>
#include <bit>
#include <cstdint>

namespace starcom::ccsds
{
namespace
{

// 131.0-B-6 B3.2 notes US Patent 7,343,539; encode is still required.

// 131.0-B-6 Tables 8-3 / 8-4 (7-tuples M = {128,256,512,1024,2048,4096,8192}).
// theta_k for k=1..8: 3,0,1,2,2,3,0,1
// phiK(j, M=512) is column index 2 of:
// k=1: (0: 1,59,16,160,108,226,1148) (1: 0,0,0,0,0,0,0)
//      (2: 0,0,0,0,0,0,0) (3: 0,0,0,0,0,0,0)
// k=2: (0: 22,18,103,241,126,618,2032) (1: 27,32,53,182,375,767,1822)
//      (2: 12,46,8,35,219,254,318) (3: 13,44,35,162,312,285,1189)
// k=3: (0: 0,52,105,185,238,404,249) (1: 30,21,74,249,436,227,203)
//      (2: 30,45,119,167,16,790,494) (3: 19,51,97,7,503,554,458)
// k=4: (0: 26,23,0,251,481,32,1807) (1: 28,36,45,65,350,247,882)
//      (2: 18,27,89,214,263,642,1467) (3: 14,12,112,31,388,809,460)
// k=5: (0: 0,11,50,209,96,912,485) (1: 7,30,47,70,260,284,1989)
//      (2: 10,48,31,84,415,248,757) (3: 15,15,64,164,48,185,1039)
// k=6: (0: 10,7,29,103,28,950,1044) (1: 1,29,0,141,84,370,957)
//      (2: 16,37,122,206,403,899,1085) (3: 20,12,93,11,7,49,1000)
// k=7: (0: 5,22,115,90,59,534,717) (1: 8,44,59,237,318,482,1705)
//      (2: 13,41,1,122,184,328,1630) (3: 17,4,99,237,185,101,1265)
// k=8: (0: 18,25,30,184,225,63,873) (1: 20,29,102,77,382,273,1083)
//      (2: 9,13,69,67,279,518,64) (3: 4,7,94,125,328,82,1223)
//
// piK(i) = (M/4)*((theta_k + j) mod 4) + ((phiK(j,M) + i) mod (M/4)),
// j = floor(4*i/M). Typesetting is (phi+i) mod M/4.
// G = [I_MK | W], W = (P^{-1} Q)^T, last M columns punctured. W is a matrix
// of circulants (131.0-B-6 8.4.3.4); AR4JA pi sections make period M/4 = 128
// (not 512). First-rows below were generated from that H and checked H*[u|uW]==0.

// W first-rows: 8x8 right-circulants of size 128 (M/4).
static constexpr std::uint8_t kWFirstRow[8][8][16] = {
  {
    {0xCF, 0xA7, 0x94, 0xF4, 0x9F, 0xA5, 0xA0, 0xD8, 0x8B, 0xB3, 0x1D, 0x8F, 0xCA, 0x7E, 0xA8, 0xBB},
    {0xA7, 0xAE, 0x7E, 0xE8, 0xA6, 0x85, 0x80, 0xE3, 0xE9, 0x22, 0xF9, 0xE1, 0x33, 0x59, 0xB2, 0x84},
    {0x91, 0xF7, 0x2A, 0xE8, 0xF2, 0xD6, 0xBF, 0x78, 0x30, 0xA1, 0xF8, 0x3B, 0x3C, 0xDB, 0xD4, 0x63},
    {0xCE, 0x95, 0xC0, 0xEC, 0x1F, 0x60, 0x93, 0x70, 0xD7, 0xE7, 0x91, 0xC8, 0x70, 0x22, 0x9C, 0x1E},
    {0x71, 0xEF, 0x3F, 0xDF, 0x60, 0xE2, 0x87, 0x84, 0x78, 0x93, 0x4D, 0xB2, 0x85, 0xDE, 0xC9, 0xDC},
    {0x0E, 0x95, 0xC1, 0x03, 0x00, 0x8B, 0x6B, 0xCD, 0xD2, 0xDA, 0xF8, 0x5C, 0xAE, 0x73, 0x22, 0x10},
    {0x83, 0x26, 0xEE, 0x83, 0xC1, 0xFB, 0xA5, 0x6F, 0xDD, 0x15, 0xB2, 0xDD, 0xB3, 0x1F, 0xE7, 0xF2},
    {0x3B, 0xA0, 0xBB, 0x43, 0xF8, 0x3C, 0x67, 0xBD, 0xA1, 0xF6, 0xAE, 0xE4, 0x6A, 0xEF, 0x4E, 0x62},
  },
  {
    {0x56, 0x50, 0x83, 0x78, 0x0C, 0xA8, 0x9A, 0xCA, 0xA7, 0x0C, 0xCF, 0xB4, 0xA8, 0x88, 0xAE, 0x35},
    {0x12, 0x10, 0xFA, 0xD0, 0xEC, 0x96, 0x02, 0xCC, 0x8C, 0x96, 0xB0, 0xA8, 0x6D, 0x39, 0x96, 0xA3},
    {0xC0, 0xB0, 0x7F, 0xDD, 0xA7, 0x34, 0x54, 0xC2, 0x52, 0x95, 0xF7, 0x2B, 0xD5, 0x00, 0x4E, 0x80},
    {0xAC, 0xCF, 0x97, 0x3F, 0xC3, 0x02, 0x61, 0xC9, 0x90, 0x52, 0x5A, 0xA0, 0xCB, 0xA0, 0x06, 0xBD},
    {0x9F, 0x07, 0x9F, 0x09, 0xA4, 0x05, 0xF7, 0xF8, 0x7A, 0xD9, 0x84, 0x29, 0x09, 0x6F, 0x2A, 0x7E},
    {0xEB, 0x8C, 0x9B, 0x13, 0xB8, 0x4C, 0x06, 0xE4, 0x28, 0x43, 0xA4, 0x76, 0x89, 0xA9, 0xC5, 0x28},
    {0xDA, 0xAA, 0x1A, 0x17, 0x5F, 0x59, 0x8D, 0xCF, 0xDB, 0xAD, 0x42, 0x6C, 0xA4, 0x3A, 0xD4, 0x79},
    {0x1B, 0xA7, 0x83, 0x26, 0xE7, 0x5F, 0x38, 0xEB, 0x6E, 0xD0, 0x9A, 0x45, 0x30, 0x3A, 0x64, 0x25},
  },
  {
    {0x48, 0xF4, 0x20, 0x33, 0xB7, 0xB9, 0xA0, 0x51, 0x49, 0xDC, 0x83, 0x9C, 0x90, 0x29, 0x1E, 0x98},
    {0x9B, 0x2C, 0xEB, 0xE5, 0x0A, 0x7C, 0x2C, 0x26, 0x4F, 0xC6, 0xE7, 0xD6, 0x74, 0x06, 0x35, 0x89},
    {0xF5, 0xB6, 0xDE, 0xAE, 0xBF, 0x72, 0x10, 0x6B, 0xA9, 0xE6, 0x67, 0x65, 0x64, 0xC1, 0x71, 0x34},
    {0x6D, 0x59, 0x54, 0x55, 0x8D, 0x23, 0x51, 0x91, 0x50, 0xAA, 0xF8, 0x8D, 0x70, 0x08, 0xE6, 0x34},
    {0x1F, 0xA9, 0x62, 0xFB, 0xAB, 0x86, 0x4A, 0x5F, 0x86, 0x7C, 0x9D, 0x6C, 0xF4, 0xE0, 0x87, 0xAA},
    {0x5D, 0x7A, 0xA6, 0x74, 0xBA, 0x4B, 0x1D, 0x8C, 0xD7, 0xAE, 0x91, 0x86, 0xF1, 0xD3, 0xB2, 0x3B},
    {0x04, 0x7F, 0x11, 0x27, 0x91, 0xEE, 0x97, 0xB6, 0x3F, 0xB7, 0xB5, 0x8F, 0xF3, 0xB9, 0x4E, 0x95},
    {0x93, 0xBE, 0x39, 0xA6, 0x36, 0x5C, 0x66, 0xB8, 0x77, 0xAD, 0x31, 0x69, 0x65, 0xA7, 0x2F, 0x5B},
  },
  {
    {0x1B, 0x58, 0xF8, 0x8E, 0x49, 0xC0, 0x0D, 0xC6, 0xB3, 0x58, 0x55, 0xBF, 0xF2, 0x28, 0xA0, 0x88},
    {0x5C, 0x8E, 0xD4, 0x7B, 0x61, 0xEE, 0xC6, 0x6B, 0x50, 0x04, 0xFB, 0x6E, 0x65, 0xCB, 0xEC, 0xF3},
    {0x77, 0x78, 0x99, 0x98, 0xFE, 0x80, 0x92, 0x5E, 0x02, 0x37, 0xF5, 0x70, 0xE0, 0x4C, 0x5F, 0x5B},
    {0xED, 0x67, 0x76, 0x61, 0xEB, 0x7F, 0xC3, 0x82, 0x5A, 0xB5, 0xD5, 0xD9, 0x68, 0xC0, 0x80, 0x8C},
    {0x2B, 0xDB, 0x82, 0x8B, 0x19, 0x59, 0x3F, 0x41, 0x67, 0x1B, 0x8D, 0x0D, 0x41, 0xDF, 0x13, 0x6C},
    {0xCB, 0x47, 0x55, 0x3C, 0x9B, 0x3F, 0x0E, 0xA0, 0x16, 0xCC, 0x15, 0x54, 0xC3, 0x5E, 0x6A, 0x7D},
    {0x97, 0x58, 0x7F, 0xEA, 0x91, 0xD2, 0x09, 0x8E, 0x12, 0x6E, 0xA7, 0x3C, 0xC7, 0x86, 0x58, 0xA6},
    {0xAD, 0xE1, 0x97, 0x11, 0x20, 0x81, 0x86, 0xCA, 0x95, 0xC7, 0x41, 0x7A, 0x15, 0x69, 0x0C, 0x45},
  },
  {
    {0xBE, 0x9C, 0x16, 0x9D, 0x88, 0x93, 0x39, 0xD9, 0x65, 0x4C, 0x97, 0x6A, 0x85, 0xCF, 0xD9, 0xF7},
    {0x47, 0xC4, 0x14, 0x8E, 0x3B, 0x47, 0x12, 0xDA, 0xA3, 0xBA, 0xD1, 0xAD, 0x71, 0x87, 0x3D, 0x3A},
    {0x1C, 0xD6, 0x30, 0xC3, 0x42, 0xC5, 0xEB, 0xB9, 0x18, 0x3A, 0xDE, 0x9B, 0xEF, 0x29, 0x4E, 0x8E},
    {0x70, 0x14, 0xC0, 0x77, 0xA5, 0xF9, 0x6F, 0x75, 0xBE, 0x56, 0x6C, 0x86, 0x69, 0x64, 0xD0, 0x1C},
    {0xE7, 0x2A, 0xC4, 0x3A, 0x35, 0xAD, 0x21, 0x66, 0x72, 0xEB, 0xB3, 0x25, 0x9B, 0x77, 0xF9, 0xBB},
    {0x18, 0xDA, 0x8B, 0x09, 0x19, 0x4F, 0xA1, 0xF0, 0xE8, 0x76, 0xA0, 0x80, 0xC9, 0xD6, 0xA3, 0x9F},
    {0x80, 0x9B, 0x16, 0x8A, 0x3D, 0x88, 0xE8, 0xE9, 0x3D, 0x99, 0x5C, 0xE5, 0x23, 0x2C, 0x2D, 0xC2},
    {0xC7, 0xCF, 0xA4, 0x4A, 0x36, 0x3F, 0x62, 0x8A, 0x66, 0x8D, 0x46, 0xC3, 0x98, 0xCA, 0xF9, 0x6F},
  },
  {
    {0xD5, 0x7D, 0xBB, 0x24, 0xAE, 0x27, 0xAC, 0xA1, 0x71, 0x6F, 0x8E, 0xA1, 0xB8, 0xAA, 0x10, 0x86},
    {0x7B, 0x77, 0x96, 0xF4, 0xA8, 0x6F, 0x1F, 0xD5, 0x4C, 0x75, 0x76, 0xAD, 0x01, 0xC6, 0x89, 0x53},
    {0xE7, 0x5B, 0xE7, 0x99, 0x02, 0x44, 0x82, 0x36, 0x8F, 0x06, 0x96, 0x58, 0xF7, 0xAA, 0xAF, 0xB0},
    {0x97, 0x5F, 0x3A, 0xF7, 0x95, 0xE7, 0x8D, 0x25, 0x58, 0x71, 0xC7, 0x1B, 0x4F, 0x4B, 0x77, 0xF6},
    {0x65, 0xCD, 0x9C, 0x35, 0x9B, 0xB2, 0xA8, 0x2D, 0x53, 0x53, 0xE0, 0x07, 0x16, 0x6B, 0xDD, 0x41},
    {0x2C, 0x54, 0x47, 0x31, 0x4D, 0xB0, 0x27, 0xB1, 0x0B, 0x13, 0x00, 0x71, 0xAD, 0x03, 0x98, 0xD1},
    {0xDE, 0x19, 0xBC, 0x7A, 0x6B, 0xBC, 0xF6, 0xA0, 0xFF, 0x02, 0x1A, 0xAB, 0xF1, 0x29, 0x20, 0xA5},
    {0x58, 0xBA, 0xED, 0x48, 0x4A, 0xF8, 0x9E, 0x29, 0xD4, 0xDB, 0xC1, 0x70, 0xCE, 0xF1, 0xD3, 0x69},
  },
  {
    {0x4C, 0x33, 0x0B, 0x2D, 0x11, 0xE1, 0x5B, 0x5C, 0xB3, 0x81, 0x5E, 0x09, 0x60, 0x53, 0x38, 0xA6},
    {0x75, 0xE3, 0xD1, 0xA3, 0x54, 0x1E, 0x0E, 0x28, 0x4F, 0x65, 0x56, 0xD6, 0x8D, 0x3C, 0x8A, 0x9E},
    {0xE5, 0xBB, 0x3B, 0x29, 0x7D, 0xB6, 0x2C, 0xD2, 0x90, 0x7F, 0x09, 0x99, 0x69, 0x67, 0xA0, 0xF4},
    {0xFF, 0x33, 0xAE, 0xEE, 0x2C, 0x8A, 0x4A, 0x52, 0xFC, 0xCF, 0x5C, 0x39, 0xD3, 0x55, 0xC3, 0x9C},
    {0x5F, 0xE5, 0xF0, 0x9A, 0xBA, 0x6B, 0xCC, 0xE0, 0x2A, 0x73, 0x40, 0x1E, 0x5F, 0x87, 0xEA, 0xC2},
    {0xD7, 0x57, 0x02, 0xF4, 0xF5, 0x76, 0x70, 0xDF, 0xA7, 0x0B, 0x1C, 0x00, 0x2F, 0x52, 0x3E, 0xEA},
    {0x6C, 0xE1, 0xCE, 0x2E, 0x05, 0xD4, 0x20, 0xCB, 0x86, 0x7E, 0xC0, 0x16, 0x6B, 0x8E, 0x53, 0xA9},
    {0x9D, 0xF9, 0x80, 0x1A, 0x1C, 0x33, 0x05, 0x8D, 0xD1, 0x16, 0xA0, 0xAE, 0x72, 0x78, 0xBB, 0xB9},
  },
  {
    {0x4C, 0xF0, 0xB0, 0xC7, 0x92, 0xDD, 0x8F, 0xDB, 0x3E, 0xCE, 0xAE, 0x6F, 0x2B, 0x7F, 0x66, 0x3D},
    {0x10, 0x6A, 0x1C, 0x29, 0x6E, 0x47, 0xC1, 0x4C, 0x14, 0x98, 0xB0, 0x45, 0xD5, 0x7D, 0xEF, 0xB5},
    {0x96, 0x8F, 0x6D, 0x8C, 0x79, 0x02, 0x63, 0xC3, 0x53, 0xCF, 0x30, 0x7E, 0xF9, 0x0C, 0x1F, 0x21},
    {0x66, 0xE6, 0xB6, 0x32, 0xF6, 0x61, 0x4E, 0x58, 0x26, 0x7E, 0xF0, 0x96, 0xC3, 0x77, 0x18, 0xA3},
    {0x3D, 0x46, 0xE5, 0xD1, 0x0E, 0x99, 0x3E, 0xB6, 0xDF, 0x81, 0x51, 0x8F, 0x88, 0x5E, 0xDA, 0x1B},
    {0x6F, 0xF5, 0x18, 0xFD, 0x48, 0xBB, 0x8E, 0x9D, 0xDB, 0xED, 0x4A, 0xC0, 0xF4, 0xF5, 0xEB, 0x89},
    {0xBC, 0xC6, 0x4D, 0x21, 0xA6, 0x5D, 0xB3, 0x79, 0xAB, 0xE2, 0xE4, 0xDC, 0x21, 0xF1, 0x09, 0xFF},
    {0x2E, 0xC0, 0xCE, 0x7B, 0x5D, 0x40, 0x97, 0x3D, 0x13, 0xEC, 0xF7, 0x13, 0xB0, 0x1C, 0x6F, 0x10},
  },
};

constexpr std::size_t kCirc = 128;
constexpr std::size_t kCircOctets = 16;
constexpr std::size_t kBlocks = 8;

std::uint64_t loadBe64(std::uint8_t const* p) noexcept
{
  std::uint64_t v = 0ULL;
  for (std::size_t i = 0U; i < 8U; ++i)
  {
    v = (v << 8U) | static_cast<std::uint64_t>(p[i]);
  }
  return v;
}

void storeBe64(std::uint8_t* p, std::uint64_t v) noexcept
{
  for (std::size_t i = 0U; i < 8U; ++i)
  {
    p[i] = static_cast<std::uint8_t>(v >> ((7U - i) * 8U));
  }
}

// Right-circulant C[row,col] = r[(col-row) mod 128].
void xorCirc(std::uint8_t* p, std::uint8_t const* u, std::uint8_t const* r) noexcept
{
  std::uint64_t p_hi = loadBe64(p);
  std::uint64_t p_lo = loadBe64(p + 8U);
  std::uint64_t r_hi = loadBe64(r);
  std::uint64_t r_lo = loadBe64(r + 8U);
  for (std::size_t i = 0U; i < kCirc; ++i)
  {
    if (((static_cast<std::uint32_t>(u[i >> 3U]) >> (kOctetMsb - (i & 7U))) & 1U) != 0U)
    {
      p_hi ^= r_hi;
      p_lo ^= r_lo;
    }
    const std::uint64_t next_hi = (r_hi >> 1U) | (r_lo << 63U);
    const std::uint64_t next_lo = (r_lo >> 1U) | (r_hi << 63U);
    r_hi = next_hi;
    r_lo = next_lo;
  }
  storeBe64(p, p_hi);
  storeBe64(p + 8U, p_lo);
}

// 211.2 section 3.4.5: h(x)=x^8+x^6+x^4+x^3+x^2+x+1, init all-ones, period 255.
// Fibonacci LFSR: output r[0], taps 0,1,2,3,4,6 (mask 0x5F).
// 211.2 3.4.5.2.8: h(x) has degree 8, so the PN register has 8 stages. The
// feedback bit goes into the top stage, bit 7.
constexpr std::uint32_t kPnRegMsb = 7U;

void pnXor(std::span<std::byte> octets) noexcept
{
  std::uint8_t r = 0xFF;
  for (std::byte& o : octets)
  {
    const std::uint32_t v = std::to_integer<std::uint32_t>(o);
    std::uint32_t acc = 0;
    for (std::int32_t b = static_cast<std::int32_t>(kOctetMsb); b >= 0; --b)
    {
      const std::uint32_t out = r & 1U;
      const std::uint32_t fb = static_cast<std::uint32_t>(std::popcount(r & 0x5FU)) & 1U;
      r = static_cast<std::uint8_t>((static_cast<std::uint32_t>(r) >> 1U) | (fb << kPnRegMsb));
      acc |= out << static_cast<std::uint32_t>(b);
    }
    o = std::byte{static_cast<std::uint8_t>(v ^ acc)};
  }
}

// 131.0-B-6 Tables 8-3 / 8-4 constants for M=512 (rate 1/2 AR4JA).
constexpr std::array<std::uint8_t, 8> kTheta{3U, 0U, 1U, 2U, 2U, 3U, 0U, 1U};
constexpr std::array<std::array<std::uint16_t, 4>, 8> kPhi{{
    { 16U,   0U,   0U,   0U},
    {103U,  53U,   8U,  35U},
    {105U,  74U, 119U,  97U},
    {  0U,  45U,  89U, 112U},
    { 50U,  47U,  31U,  64U},
    { 29U,   0U, 122U,  93U},
    {115U,  59U,   1U,  99U},
    { 30U, 102U,  69U,  94U},
}};

constexpr std::int8_t kChLlr = 8;
constexpr std::int32_t kLlrMax = 63;
constexpr std::int32_t kMsgMax = 15;
constexpr std::uint64_t kCsmU64 = 0x034776C7272895B0ULL;

std::size_t ar4jaPi(std::size_t k, std::size_t r) noexcept
{
  const std::size_t j = r >> 7U;
  const std::size_t sec = (static_cast<std::size_t>(kTheta[k]) + j) & 3U;
  const std::size_t off = (static_cast<std::size_t>(kPhi[k][j]) + r) & 127U;
  return (128U * sec) + off;
}

std::int8_t clampLlr(std::int32_t v, std::int32_t lim) noexcept
{
  return static_cast<std::int8_t>(std::clamp(v, -lim, lim));
}

void buildRowCols(std::size_t block_row, std::size_t r,
                  std::array<std::uint16_t, 6>& cols,
                  std::size_t& deg, std::size_t& edge_base) noexcept
{
  if (block_row == 0U)
  {
    deg = 3U;
    edge_base = r * 3U;
    cols[0] = static_cast<std::uint16_t>(1024U + r);
    cols[1] = static_cast<std::uint16_t>(2048U + r);
    cols[2] = static_cast<std::uint16_t>(2048U + ar4jaPi(0U, r));
  }
  else if (block_row == 1U)
  {
    deg = 6U;
    edge_base = 1536U + (r * 6U);
    cols[0] = static_cast<std::uint16_t>(r);
    cols[1] = static_cast<std::uint16_t>(512U + r);
    cols[2] = static_cast<std::uint16_t>(1536U + r);
    cols[3] = static_cast<std::uint16_t>(2048U + ar4jaPi(1U, r));
    cols[4] = static_cast<std::uint16_t>(2048U + ar4jaPi(2U, r));
    cols[5] = static_cast<std::uint16_t>(2048U + ar4jaPi(3U, r));
  }
  else
  {
    deg = 6U;
    edge_base = 4608U + (r * 6U);
    cols[0] = static_cast<std::uint16_t>(r);
    cols[1] = static_cast<std::uint16_t>(512U + ar4jaPi(4U, r));
    cols[2] = static_cast<std::uint16_t>(512U + ar4jaPi(5U, r));
    cols[3] = static_cast<std::uint16_t>(1536U + ar4jaPi(6U, r));
    cols[4] = static_cast<std::uint16_t>(1536U + ar4jaPi(7U, r));
    cols[5] = static_cast<std::uint16_t>(2048U + r);
  }
}

void updateCheckRow(LdpcDecodeWork& work,
                    std::span<const std::uint16_t> cols,
                    std::size_t edge_base) noexcept
{
  std::array<std::int32_t, 6> q{};
  std::int32_t min1 = 127;
  std::int32_t min2 = 127;
  std::size_t min1_idx = 0U;
  std::uint32_t sign_par = 0U;
  for (std::size_t i = 0U; i < cols.size(); ++i)
  {
    const std::int32_t diff =
        static_cast<std::int32_t>(work.v_llr[cols[i]]) -
        static_cast<std::int32_t>(work.c2v[edge_base + i]);
    q[i] = std::clamp(diff, -kLlrMax, kLlrMax);
    const std::int32_t a = (q[i] < 0) ? -q[i] : q[i];
    if (q[i] < 0)
    {
      sign_par ^= 1U;
    }
    if (a < min1)
    {
      min2 = min1;
      min1 = a;
      min1_idx = i;
    }
    else if (a < min2)
    {
      min2 = a;
    }
  }
  const std::int32_t s1 = std::min((min1 * 3 + 1) >> 2, kMsgMax);
  const std::int32_t s2 = std::min((min2 * 3 + 1) >> 2, kMsgMax);
  for (std::size_t i = 0U; i < cols.size(); ++i)
  {
    const std::uint32_t s = sign_par ^ ((q[i] < 0) ? 1U : 0U);
    const std::int32_t mag = (i == min1_idx) ? s2 : s1;
    const std::int8_t msg = static_cast<std::int8_t>((s != 0U) ? -mag : mag);
    work.v_llr[cols[i]] = clampLlr(q[i] + static_cast<std::int32_t>(msg), kLlrMax);
    work.c2v[edge_base + i] = msg;
  }
}

bool checkAllSyndromesZero(LdpcDecodeWork const& work) noexcept
{
  std::array<std::uint16_t, 6> cols{};
  std::size_t deg = 0U;
  std::size_t edge_base = 0U;
  for (std::size_t block_row = 0U; block_row < 3U; ++block_row)
  {
    for (std::size_t r = 0U; r < kLdpcSubmatrixM; ++r)
    {
      buildRowCols(block_row, r, cols, deg, edge_base);
      std::uint32_t par = 0U;
      for (std::size_t i = 0U; i < deg; ++i)
      {
        par ^= (work.v_llr[cols[i]] < 0) ? 1U : 0U;
      }
      if (par != 0U)
      {
        return false;
      }
    }
  }
  return true;
}

void initDecoderWork(LdpcDecodeWork& work,
                     std::span<const std::byte> randomized_cw) noexcept
{
  std::uint8_t pn = 0xFFU;
  for (std::size_t byte_i = 0U; byte_i < kLdpcCodewordOctets; ++byte_i)
  {
    const std::uint32_t raw = std::to_integer<std::uint32_t>(randomized_cw[byte_i]);
    for (std::int32_t b = static_cast<std::int32_t>(kOctetMsb); b >= 0; --b)
    {
      const std::uint32_t pn_bit = pn & 1U;
      const std::uint32_t fb = static_cast<std::uint32_t>(std::popcount(pn & 0x5FU)) & 1U;
      pn = static_cast<std::uint8_t>((static_cast<std::uint32_t>(pn) >> 1U) |
                                     (fb << kPnRegMsb));
      const std::uint32_t cw_bit = ((raw >> static_cast<std::uint32_t>(b)) & 1U) ^ pn_bit;
      const std::size_t v_idx = (byte_i * 8U) + static_cast<std::size_t>(kOctetMsb - static_cast<std::uint32_t>(b));
      work.v_llr[v_idx] = (cw_bit != 0U) ? static_cast<std::int8_t>(-kChLlr) : kChLlr;
    }
  }
  std::fill(work.v_llr.begin() + 2048U, work.v_llr.end(), std::int8_t{0});
  work.c2v.fill(std::int8_t{0});
}

void runDecodeIteration(LdpcDecodeWork& work) noexcept
{
  constexpr std::array<std::size_t, 3> kOrder{2U, 0U, 1U};
  std::array<std::uint16_t, 6> cols{};
  std::size_t deg = 0U;
  std::size_t edge_base = 0U;
  for (std::size_t block_row : kOrder)
  {
    for (std::size_t r = 0U; r < kLdpcSubmatrixM; ++r)
    {
      buildRowCols(block_row, r, cols, deg, edge_base);
      updateCheckRow(work, std::span<const std::uint16_t>(cols.data(), deg), edge_base);
    }
  }
}

void packDecodedMessage(LdpcDecodeWork const& work, std::span<std::byte> out) noexcept
{
  for (std::size_t byte_i = 0U; byte_i < kLdpcMessageOctets; ++byte_i)
  {
    std::uint8_t acc = 0U;
    for (std::size_t bit_i = 0U; bit_i < 8U; ++bit_i)
    {
      const std::size_t v_idx = (byte_i * 8U) + bit_i;
      const std::uint8_t bit = (work.v_llr[v_idx] < 0) ? 1U : 0U;
      acc = static_cast<std::uint8_t>((acc << 1U) | bit);
    }
    out[byte_i] = std::byte{acc};
  }
}

bool stepCsmBit(LdpcCsmSync& s, std::uint32_t bit,
                std::span<std::byte> msg_out, LdpcDecodeWork& work,
                std::uint8_t max_iters, LdpcCsmStepResult& res) noexcept
{
  if (!s.collecting)
  {
    s.shift_reg = (s.shift_reg << 1U) | (static_cast<std::uint64_t>(bit) & 1ULL);
    if (s.shift_bits < 64U)
    {
      ++s.shift_bits;
    }
    if ((s.shift_bits >= 64U) &&
        (static_cast<std::uint8_t>(std::popcount(s.shift_reg ^ kCsmU64)) <= s.max_csm_errors))
    {
      s.collecting = true;
      s.cw_bits = 0U;
      s.cw_buf.fill(std::byte{0});
      ++s.csm_locks;
    }
    return false;
  }
  const std::size_t byte_i = static_cast<std::size_t>(s.cw_bits) >> 3U;
  const std::uint32_t bit_shift = kOctetMsb - (static_cast<std::uint32_t>(s.cw_bits) & 7U);
  if ((bit & 1U) != 0U)
  {
    s.cw_buf[byte_i] = std::byte{static_cast<std::uint8_t>(
        std::to_integer<std::uint8_t>(s.cw_buf[byte_i]) |
        static_cast<std::uint8_t>(1U << bit_shift))};
  }
  ++s.cw_bits;
  if (s.cw_bits < (kLdpcCodewordOctets * 8U))
  {
    return false;
  }
  LdpcDecodeStats st{};
  (void)ldpcDecodeBlock(msg_out, s.cw_buf, work, max_iters, &st);
  s.collecting = false;
  s.shift_bits = 0U;
  s.shift_reg = 0ULL;
  s.cw_bits = 0U;
  s.total_iterations += st.iterations;
  if (st.converged)
  {
    ++s.blocks_decoded;
  }
  else
  {
    ++s.blocks_failed;
  }
  res.has_block = true;
  res.converged = st.converged;
  res.iterations = st.iterations;
  return true;
}

}  // namespace

[[nodiscard]] Result<std::size_t> ldpcRandomize(std::span<std::byte> codeword) noexcept
{
  if (codeword.size() != kLdpcCodewordOctets)
  {
    return tl::unexpected(Error::truncated);
  }
  pnXor(codeword);
  return kLdpcCodewordOctets;
}

[[nodiscard]] Result<std::size_t> ldpcEncodeBlock(std::span<std::byte> out,
                                      std::span<const std::byte> message) noexcept
{
  if (message.size() != kLdpcMessageOctets)
  {
    return tl::unexpected(Error::truncated);
  }
  if (out.size() < kLdpcCodewordOctets)
  {
    return tl::unexpected(Error::buffer_too_small);
  }

  std::uint8_t u[kLdpcMessageOctets];
  std::uint8_t p[kLdpcMessageOctets] = {};
  for (std::size_t i = 0; i < kLdpcMessageOctets; ++i)
  {
    u[i] = std::to_integer<std::uint8_t>(message[i]);
  }
  for (std::size_t br = 0; br < kBlocks; ++br)
  {
    for (std::size_t bc = 0; bc < kBlocks; ++bc)
    {
      xorCirc(p + bc * kCircOctets, u + br * kCircOctets, kWFirstRow[br][bc]);
    }
  }
  for (std::size_t i = 0; i < kLdpcMessageOctets; ++i)
  {
    out[i] = std::byte{u[i]};
    out[kLdpcMessageOctets + i] = std::byte{p[i]};
  }
  pnXor(out.first(kLdpcCodewordOctets));
  return kLdpcCodewordOctets;
}

[[nodiscard]] Result<std::size_t> ldpcEncodeStream(std::span<std::byte> out,
                                       std::span<const std::byte> bitstream) noexcept
{
  if (bitstream.size() % kLdpcMessageOctets != 0)
  {
    return tl::unexpected(Error::truncated);
  }
  const std::size_t blocks = bitstream.size() / kLdpcMessageOctets;
  const std::size_t need = blocks * kLdpcCodedOctets;
  if (out.size() < need)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  std::size_t w = 0;
  for (std::size_t b = 0; b < blocks; ++b)
  {
    for (std::size_t i = 0; i < kLdpcCsmOctets; ++i)
    {
      out[w++] = kLdpcCsm[i];
    }
    const auto msg = bitstream.subspan(b * kLdpcMessageOctets, kLdpcMessageOctets);
    const auto cw = out.subspan(w, kLdpcCodewordOctets);
    const auto n = ldpcEncodeBlock(cw, msg);
    if (!n.has_value())
    {
      return n;
    }
    w += kLdpcCodewordOctets;
  }
  return need;
}

[[nodiscard]] Result<std::size_t> ldpcDecodeBlock(
    std::span<std::byte> message_out,
    std::span<const std::byte> randomized_codeword,
    LdpcDecodeWork& work,
    std::uint8_t max_iters,
    LdpcDecodeStats* stats_out) noexcept
{
  if (randomized_codeword.size() != kLdpcCodewordOctets)
  {
    return tl::unexpected(Error::truncated);
  }
  if (message_out.size() < kLdpcMessageOctets)
  {
    return tl::unexpected(Error::buffer_too_small);
  }
  initDecoderWork(work, randomized_codeword);
  bool converged = checkAllSyndromesZero(work);
  std::uint8_t iters = 0U;
  while (!converged && (iters < max_iters))
  {
    ++iters;
    runDecodeIteration(work);
    converged = checkAllSyndromesZero(work);
  }
  packDecodedMessage(work, message_out);
  if (stats_out != nullptr)
  {
    stats_out->iterations = iters;
    stats_out->converged = converged;
  }
  return kLdpcMessageOctets;
}

void ldpcCsmSyncInit(LdpcCsmSync& s, std::uint8_t max_csm_errors) noexcept
{
  s = LdpcCsmSync{};
  s.max_csm_errors = max_csm_errors;
}

void ldpcCsmSyncReset(LdpcCsmSync& s) noexcept
{
  const std::uint8_t keep_max = s.max_csm_errors;
  ldpcCsmSyncInit(s, keep_max);
}

LdpcCsmStepResult ldpcCsmSyncStep(
    LdpcCsmSync& s,
    std::span<const std::byte> in_bytes,
    std::span<std::byte> msg_out,
    LdpcDecodeWork& work,
    std::uint8_t max_iters) noexcept
{
  LdpcCsmStepResult res{};
  while (s.pending_bits > 0U)
  {
    const std::uint32_t bit =
        (static_cast<std::uint32_t>(s.pending_byte) >> kOctetMsb) & 1U;
    s.pending_byte = static_cast<std::uint8_t>(s.pending_byte << 1U);
    --s.pending_bits;
    if (stepCsmBit(s, bit, msg_out, work, max_iters, res))
    {
      return res;
    }
  }
  while (res.bytes_consumed < in_bytes.size())
  {
    s.pending_byte = std::to_integer<std::uint8_t>(in_bytes[res.bytes_consumed]);
    s.pending_bits = 8U;
    ++res.bytes_consumed;
    while (s.pending_bits > 0U)
    {
      const std::uint32_t bit =
          (static_cast<std::uint32_t>(s.pending_byte) >> kOctetMsb) & 1U;
      s.pending_byte = static_cast<std::uint8_t>(s.pending_byte << 1U);
      --s.pending_bits;
      if (stepCsmBit(s, bit, msg_out, work, max_iters, res))
      {
        return res;
      }
    }
  }
  return res;
}

}  // namespace starcom::ccsds

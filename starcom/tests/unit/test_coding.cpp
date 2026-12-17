// Host checks for the convolutional encoder and the LDPC encoder.
// This file owns the check-fail count.
// No protocol state.
// Book: none.

// IVP increment 19 - Prox-1 convolutional and LDPC encode.
// 211.2 section 3.4.3/3.4.4/3.4.5 -> 131.0-B-6 section 4.3 / section 8.4. Encode only.

#include "heap_trap.h"
#include "starcom/adapters/phy.h"
#include "starcom/ccsds/conv.h"
#include "starcom/ccsds/ldpc.h"
#include "starcom/ccsds/pltu.h"

#include <algorithm>
#include <bit>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

using starcom::adapters::phyUncodedEncode;
using starcom::adapters::PhyDecl;
using starcom::adapters::PhyTier;
using starcom::ccsds::convDecode;
using starcom::ccsds::convDecodeInit;
using starcom::ccsds::convDecodeSymbol;
using starcom::ccsds::convEncode;
using starcom::ccsds::convEncodeBit;
using starcom::ccsds::convEncodeStep;
using starcom::ccsds::ConvDec;
using starcom::ccsds::ConvEnc;
using starcom::ccsds::kConvStates;
using starcom::ccsds::encodePltu;
using starcom::ccsds::Error;
using starcom::ccsds::kLdpcCodedOctets;
using starcom::ccsds::kLdpcCodewordOctets;
using starcom::ccsds::kLdpcCsm;
using starcom::ccsds::kLdpcCsmOctets;
using starcom::ccsds::kLdpcMessageOctets;
using starcom::ccsds::kPltuAsmSize;
using starcom::ccsds::kPltuCrcSize;
using starcom::ccsds::ldpcEncodeBlock;
using starcom::ccsds::ldpcEncodeStream;
using starcom::ccsds::ldpcRandomize;

namespace
{

int g_fails = 0;

#define CHECK(cond)                                                            \
  do                                                                           \
  {                                                                            \
    if (!(cond))                                                               \
    {                                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      ++g_fails;                                                               \
    }                                                                          \
  }                                                                            \
  while (0)

constexpr std::array<std::byte, 5> kV3HeaderOnly{
    std::byte{0x80}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04},
    std::byte{0x00}};

// Independent rate-1/2 K=7 encoder. G1=171, G2=133, G2 inverted, C1 then C2.
void indepEncode(std::span<std::byte> out, std::span<const std::byte> in,
                  bool d[6])
{
  std::size_t o = 0;
  unsigned acc = 0;
  unsigned nbits = 0;
  for (std::byte octet : in)
  {
    const unsigned value = std::to_integer<unsigned>(octet);
    for (int b = 7; b >= 0; --b)
    {
      const bool in_bit = ((value >> b) & 1u) != 0u;
      const bool v6 = in_bit;
      const bool v5 = d[0];
      const bool v4 = d[1];
      const bool v3 = d[2];
      const bool v1 = d[4];
      const bool v0 = d[5];
      const bool c1 = v6 ^ v5 ^ v4 ^ v3 ^ v0;          // 171 = 1111001
      const bool c2 = !(v6 ^ v4 ^ v3 ^ v1 ^ v0);       // 133 = 1011011, invert
      acc = (acc << 2) | (static_cast<unsigned>(c1) << 1) |
            static_cast<unsigned>(c2);
      nbits += 2;
      if (nbits == 8)
      {
        out[o++] = std::byte{static_cast<std::uint8_t>(acc)};
        acc = 0;
        nbits = 0;
      }
      d[5] = d[4];
      d[4] = d[3];
      d[3] = d[2];
      d[2] = d[1];
      d[1] = d[0];
      d[0] = in_bit;
    }
  }
}

void pnFill(std::span<std::byte> octets)
{
  std::uint8_t r = 0xFF;
  for (std::byte& o : octets)
  {
    unsigned acc = 0;
    for (int b = 7; b >= 0; --b)
    {
      const unsigned outb = r & 1u;
      const unsigned fb =
          std::popcount(static_cast<unsigned>(r & 0x5Fu)) & 1u;
      r = static_cast<std::uint8_t>((r >> 1) | (fb << 7));
      acc |= outb << b;
    }
    o = std::byte{static_cast<std::uint8_t>(acc)};
  }
}

void test_conv_zero()
{
  const std::array<std::byte, 4> in{};
  std::array<std::byte, 8> out{};
  const auto n = convEncode(out, in);
  CHECK(n.has_value());
  CHECK(*n == 8u);
  for (std::byte b : out)
  {
    CHECK(b == std::byte{0x55});
  }
}

void test_conv_single_one()
{
  // First input bit = 1. Hand bits: C1=1, C2=0.
  const std::array<std::byte, 1> in{std::byte{0x80}};
  std::array<std::byte, 2> out{};
  const auto n = convEncode(out, in);
  CHECK(n.has_value());
  CHECK(*n == 2u);
  CHECK((std::to_integer<unsigned>(out[0]) & 0xC0u) == 0x80u);
}

void test_conv_independent()
{
  for (std::size_t len : {std::size_t{1}, std::size_t{3}, std::size_t{12}})
  {
    std::vector<std::byte> in(len);
    for (std::size_t i = 0; i < len; ++i)
    {
      in[i] = std::byte{static_cast<std::uint8_t>(0xA5u ^ i)};
    }
    std::vector<std::byte> a(len * 2);
    std::vector<std::byte> b(len * 2);
    const auto n = convEncode(a, in);
    CHECK(n.has_value());
    CHECK(*n == len * 2);
    bool d[6]{};
    indepEncode(b, in, d);
    CHECK(std::equal(a.begin(), a.end(), b.begin()));
  }
}

void test_conv_state_concat()
{
  const std::array<std::byte, 3> a{
      std::byte{0xFA}, std::byte{0xF3}, std::byte{0x20}};
  const std::array<std::byte, 5> b{
      std::byte{0x80}, std::byte{0x00}, std::byte{0x00}, std::byte{0x04},
      std::byte{0x00}};
  std::array<std::byte, 8> cat{};
  std::copy(a.begin(), a.end(), cat.begin());
  std::copy(b.begin(), b.end(), cat.begin() + 3);

  std::array<std::byte, 16> one_shot{};
  CHECK(convEncode(one_shot, cat).value() == 16u);

  ConvEnc enc{};
  std::array<std::byte, 16> stepped{};
  CHECK(convEncode(std::span<std::byte>(stepped.data(), 6), a, enc).value() ==
        6u);
  CHECK(convEncode(std::span<std::byte>(stepped.data() + 6, 10), b, enc)
            .value() == 10u);
  CHECK(std::equal(one_shot.begin(), one_shot.end(), stepped.begin()));

  ConvEnc enc2{};
  std::array<std::byte, 2> step_out{};
  CHECK(convEncodeStep(step_out, a[0], enc2).value() == 2u);
}

void test_conv_pltu_and_uncoded_phy()
{
  std::array<std::byte, 32> pltu{};
  const auto n = encodePltu(pltu, kV3HeaderOnly);
  CHECK(n.has_value());
  CHECK(*n == kPltuAsmSize + kV3HeaderOnly.size() + kPltuCrcSize);

  std::array<std::byte, 64> coded{};
  const auto c = convEncode(coded, std::span<const std::byte>(pltu.data(), *n));
  CHECK(c.has_value());
  CHECK(*c == *n * 2);
  CHECK(!std::equal(pltu.begin(), pltu.begin() + static_cast<std::ptrdiff_t>(*n),
                    coded.begin()));

  std::array<std::byte, 32> uncoded{};
  const auto u = phyUncodedEncode(PhyDecl{PhyTier::none}, uncoded, kV3HeaderOnly);
  CHECK(u.has_value());
  CHECK(*u == *n);
  CHECK(std::equal(pltu.begin(), pltu.begin() + static_cast<std::ptrdiff_t>(*n),
                   uncoded.begin()));
  const auto u2 =
      phyUncodedEncode(PhyDecl{PhyTier::best_effort}, uncoded, kV3HeaderOnly);
  CHECK(u2.has_value());
  CHECK(*u2 == *n);
}

void test_ldpc_errors()
{
  std::array<std::byte, kLdpcCodewordOctets> out{};
  std::array<std::byte, 64> short_msg{};
  CHECK(ldpcEncodeBlock(out, short_msg).error() == Error::truncated);
  std::array<std::byte, kLdpcMessageOctets> msg{};
  std::array<std::byte, 16> tiny{};
  CHECK(ldpcEncodeBlock(tiny, msg).error() == Error::buffer_too_small);

  std::array<std::byte, 200> stream_in{};
  std::array<std::byte, 1024> stream_out{};
  CHECK(ldpcEncodeStream(stream_out, stream_in).error() == Error::truncated);

  std::array<std::byte, kLdpcMessageOctets> one_block{};
  std::array<std::byte, 16> tiny_stream{};
  CHECK(ldpcEncodeStream(tiny_stream, one_block).error() ==
        Error::buffer_too_small);
}

void test_ldpc_zero_is_pn()
{
  std::array<std::byte, kLdpcMessageOctets> msg{};
  std::array<std::byte, kLdpcCodewordOctets> cw{};
  CHECK(ldpcEncodeBlock(cw, msg).value() == kLdpcCodewordOctets);

  std::array<std::byte, kLdpcCodewordOctets> pn{};
  pnFill(pn);
  CHECK(std::equal(cw.begin(), cw.end(), pn.begin()));

  // 211.2 note: first 40 bits of the PN.
  const unsigned first = std::to_integer<unsigned>(cw[0]);
  const unsigned second = std::to_integer<unsigned>(cw[1]);
  const unsigned third = std::to_integer<unsigned>(cw[2]);
  const unsigned fourth = std::to_integer<unsigned>(cw[3]);
  const unsigned fifth = std::to_integer<unsigned>(cw[4]);
  CHECK(first == 0xFFu);
  CHECK(second == 0x39u);
  CHECK(third == 0x9Eu);
  CHECK(fourth == 0x5Au);
  CHECK(fifth == 0x68u);

  CHECK(ldpcRandomize(cw).value() == kLdpcCodewordOctets);
  for (std::byte b : cw)
  {
    CHECK(b == std::byte{0});
  }
}

void test_ldpc_csm_and_stream()
{
  std::array<std::byte, kLdpcMessageOctets> msg{};
  msg[0] = std::byte{0xA5};
  std::array<std::byte, kLdpcCodewordOctets> block{};
  CHECK(ldpcEncodeBlock(block, msg).value() == kLdpcCodewordOctets);
  CHECK(!std::equal(block.begin(), block.begin() + static_cast<std::ptrdiff_t>(kLdpcCsmOctets),
                    kLdpcCsm.begin()));

  std::array<std::byte, kLdpcMessageOctets * 2> two{};
  std::copy(msg.begin(), msg.end(), two.begin());
  std::copy(msg.begin(), msg.end(), two.begin() + kLdpcMessageOctets);
  std::array<std::byte, kLdpcCodedOctets * 2> stream{};
  const auto n = ldpcEncodeStream(stream, two);
  CHECK(n.has_value());
  CHECK(*n == kLdpcCodedOctets * 2);

  CHECK(std::equal(stream.begin(), stream.begin() + kLdpcCsmOctets,
                   kLdpcCsm.begin()));
  CHECK(std::equal(stream.begin() + kLdpcCodedOctets,
                   stream.begin() + kLdpcCodedOctets + kLdpcCsmOctets,
                   kLdpcCsm.begin()));
  CHECK(std::equal(block.begin(), block.end(),
                   stream.begin() + kLdpcCsmOctets));
  CHECK(std::equal(block.begin(), block.end(),
                   stream.begin() + kLdpcCodedOctets + kLdpcCsmOctets));
}

void test_ldpc_systematic_noiseless()
{
  std::array<std::byte, kLdpcMessageOctets> msg{};
  for (std::size_t i = 0; i < msg.size(); ++i)
  {
    msg[i] = std::byte{static_cast<std::uint8_t>(i * 3u + 1u)};
  }
  std::array<std::byte, kLdpcCodewordOctets> cw{};
  CHECK(ldpcEncodeBlock(cw, msg).value() == kLdpcCodewordOctets);
  CHECK(ldpcRandomize(cw).value() == kLdpcCodewordOctets);
  CHECK(std::equal(msg.begin(), msg.end(), cw.begin()));
}

void test_ldpc_linearity()
{
  std::array<std::byte, kLdpcMessageOctets> u{};
  std::array<std::byte, kLdpcMessageOctets> v{};
  std::array<std::byte, kLdpcMessageOctets> uv{};
  for (std::size_t i = 0; i < u.size(); ++i)
  {
    u[i] = std::byte{static_cast<std::uint8_t>(0x11u * i)};
    v[i] = std::byte{static_cast<std::uint8_t>(0xC3u + i)};
    uv[i] = u[i] ^ v[i];
  }
  std::array<std::byte, kLdpcCodewordOctets> eu{};
  std::array<std::byte, kLdpcCodewordOctets> ev{};
  std::array<std::byte, kLdpcCodewordOctets> euv{};
  std::array<std::byte, kLdpcCodewordOctets> e0{};
  std::array<std::byte, kLdpcMessageOctets> z{};
  CHECK(ldpcEncodeBlock(eu, u).has_value());
  CHECK(ldpcEncodeBlock(ev, v).has_value());
  CHECK(ldpcEncodeBlock(euv, uv).has_value());
  CHECK(ldpcEncodeBlock(e0, z).has_value());
  for (std::size_t i = 0; i < eu.size(); ++i)
  {
    CHECK((eu[i] ^ ev[i] ^ e0[i]) == euv[i]);
  }
}

void test_codecs_allocate_nothing()
{
  std::array<std::byte, 32> cin{std::byte{0xFA}, std::byte{0xF3}, std::byte{0x20}};
  std::array<std::byte, 64> cout{};
  std::array<std::byte, kLdpcMessageOctets> msg{};
  std::array<std::byte, kLdpcCodewordOctets> cw{};
  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  const auto n1 = convEncode(cout, std::span<const std::byte>(cin.data(), 3));
  const auto n2 = ldpcEncodeBlock(cw, msg);
  starcom::test::heapTrapDisarm();
  CHECK(n1.has_value());
  CHECK(n2.has_value());
  CHECK(starcom::test::heapTrapCount() == 0);
}

void test_conv_g2_inversion_max_run_14()
{
  // Build 64-state trellis adjacency from convEncodeBit for pure-0 and pure-1 symbol runs.
  std::array<std::uint8_t, kConvStates> max0{};
  std::array<std::uint8_t, kConvStates> max1{};
  std::array<bool, kConvStates> has0{};
  std::array<bool, kConvStates> has1{};
  struct Edge { std::size_t dst; std::uint8_t sym0; std::uint8_t sym1; };
  std::array<std::array<Edge, 2U>, kConvStates> adj{};
  for (std::size_t s = 0U; s < kConvStates; ++s)
  {
    for (std::uint8_t b = 0U; b < 2U; ++b)
    {
      ConvEnc enc{static_cast<std::uint8_t>(s)};
      const std::uint8_t pair = convEncodeBit(enc, b);
      const std::uint8_t c1 = static_cast<std::uint8_t>((pair >> 1U) & 1U);
      const std::uint8_t c2 = static_cast<std::uint8_t>(pair & 1U);
      adj[s][b] = Edge{enc.mem, c1, c2};
    }
  }
  // Bellman-Ford over kConvStates steps: if longest pure-symbol path keeps growing at
  // step kConvStates, there is a cycle (infinite identical-symbol run).
  std::array<std::uint8_t, kConvStates> cur0{};
  std::array<std::uint8_t, kConvStates> cur1{};
  std::uint8_t overall_max0 = 0U;
  std::uint8_t overall_max1 = 0U;
  for (std::size_t step = 0U; step < kConvStates + 2U; ++step)
  {
    std::array<std::uint8_t, kConvStates> nxt0{};
    std::array<std::uint8_t, kConvStates> nxt1{};
    for (std::size_t s = 0U; s < kConvStates; ++s)
    {
      for (std::uint8_t b = 0U; b < 2U; ++b)
      {
        const Edge e = adj[s][b];
        if (e.sym0 == 0U && e.sym1 == 0U)
        {
          const std::uint8_t cand = static_cast<std::uint8_t>(cur0[s] + 2U);
          if (cand > nxt0[e.dst]) { nxt0[e.dst] = cand; }
          if (cand > overall_max0) { overall_max0 = cand; }
        }
        else if (e.sym0 == 0U)
        {
          const std::uint8_t cand = static_cast<std::uint8_t>(cur0[s] + 1U);
          if (cand > overall_max0) { overall_max0 = cand; }
        }
        else if (e.sym1 == 0U && 1U > nxt0[e.dst])
        {
          nxt0[e.dst] = 1U;
          if (overall_max0 < 1U) { overall_max0 = 1U; }
        }

        if (e.sym0 == 1U && e.sym1 == 1U)
        {
          const std::uint8_t cand = static_cast<std::uint8_t>(cur1[s] + 2U);
          if (cand > nxt1[e.dst]) { nxt1[e.dst] = cand; }
          if (cand > overall_max1) { overall_max1 = cand; }
        }
        else if (e.sym0 == 1U)
        {
          const std::uint8_t cand = static_cast<std::uint8_t>(cur1[s] + 1U);
          if (cand > overall_max1) { overall_max1 = cand; }
        }
        else if (e.sym1 == 1U && 1U > nxt1[e.dst])
        {
          nxt1[e.dst] = 1U;
          if (overall_max1 < 1U) { overall_max1 = 1U; }
        }
      }
    }
    const bool changed0 = (nxt0 != cur0);
    const bool changed1 = (nxt1 != cur1);
    cur0 = nxt0;
    cur1 = nxt1;
    if (step >= kConvStates)
    {
      CHECK(!changed0);
      CHECK(!changed1);
    }
  }
  (void)max0;
  (void)max1;
  (void)has0;
  (void)has1;
  CHECK(overall_max0 == 14U);
  CHECK(overall_max1 == 14U);
}

void test_conv_decode_roundtrip_and_errors()
{
  std::array<std::byte, 48U> msg{};
  for (std::size_t i = 0U; i < msg.size(); ++i)
  {
    msg[i] = std::byte{static_cast<std::uint8_t>((i * 29U + 0x5AU) & 0xFFU)};
  }
  std::array<std::byte, 96U> chan{};
  CHECK(convEncode(chan, msg).value() == 96U);

  // Inject isolated single-bit channel errors every 6 bytes.
  for (std::size_t i = 2U; i < 88U; i += 6U)
  {
    chan[i] ^= std::byte{0x04U};
  }

  std::array<std::byte, 48U> dec_out{};
  static ConvDec dec{};
  convDecodeInit(dec, true);
  const auto n = convDecode(dec_out, chan, dec);
  CHECK(n.has_value());
  CHECK(*n >= 40U);
  for (std::size_t i = 0U; i < *n; ++i)
  {
    CHECK(dec_out[i] == msg[i]);
  }
}

void test_conv_decode_node_sync_phase1()
{
  std::array<std::byte, 40U> msg{};
  for (std::size_t i = 0U; i < msg.size(); ++i)
  {
    msg[i] = (i % 4U == 0U) ? std::byte{0x35U}
           : (i % 4U == 1U) ? std::byte{0x2EU}
           : (i % 4U == 2U) ? std::byte{0xF8U}
                            : std::byte{0x53U};
  }
  std::array<std::byte, 80U> chan{};
  CHECK(convEncode(chan, msg).value() == 80U);

  static ConvDec dec{};
  convDecodeInit(dec, true);
  std::uint8_t bit = 0U;
  // Prepend 1 stray channel symbol to force wrong symbol-pair phase initially.
  (void)convDecodeSymbol(dec, 0U, bit);

  std::array<std::byte, 40U> decoded{};
  std::size_t out_bits = 0U;
  for (std::byte octet : chan)
  {
    const std::uint32_t v = std::to_integer<std::uint32_t>(octet);
    for (std::int32_t b = 7; b >= 0; --b)
    {
      if (convDecodeSymbol(dec, static_cast<std::uint8_t>((v >> b) & 1U), bit))
      {
        const std::size_t byte_i = out_bits >> 3U;
        const std::size_t bit_i = 7U - (out_bits & 7U);
        if (byte_i < decoded.size() && bit != 0U)
        {
          decoded[byte_i] |= std::byte{static_cast<std::uint8_t>(1U << bit_i)};
        }
        ++out_bits;
      }
    }
  }
  CHECK(dec.phase_flips >= 1U);
  // After node-sync flips phase, late octets align to a clean decoded stream containing PN bytes.
  const std::size_t full_bytes = out_bits >> 3U;
  CHECK(full_bytes >= 12U);
  std::size_t pn_matches = 0U;
  for (std::size_t off = 0U; off < 8U; ++off)
  {
    std::size_t matches = 0U;
    for (std::size_t i = 0U; i + 1U < full_bytes; ++i)
    {
      const std::uint8_t cur = std::to_integer<std::uint8_t>(decoded[i]);
      const std::uint8_t nxt = std::to_integer<std::uint8_t>(decoded[i + 1U]);
      const std::uint8_t b = static_cast<std::uint8_t>((cur << off) | (nxt >> (8U - off)));
      if (b == std::uint8_t{0x35U} || b == std::uint8_t{0x2EU} ||
          b == std::uint8_t{0xF8U} || b == std::uint8_t{0x53U})
      {
        ++matches;
      }
    }
    if (matches > pn_matches) { pn_matches = matches; }
  }
  CHECK(pn_matches >= 8U);

  starcom::test::heapTrapReset();
  starcom::test::heapTrapArm();
  convDecodeInit(dec, true);
  (void)convDecodeSymbol(dec, 1U, bit);
  starcom::test::heapTrapDisarm();
  CHECK(starcom::test::heapTrapCount() == 0);
}

}  // namespace

int run_coding_tests()
{
  test_conv_zero();
  test_conv_single_one();
  test_conv_independent();
  test_conv_state_concat();
  test_conv_pltu_and_uncoded_phy();
  test_conv_g2_inversion_max_run_14();
  test_conv_decode_roundtrip_and_errors();
  test_conv_decode_node_sync_phase1();
  test_ldpc_errors();
  test_ldpc_zero_is_pn();
  test_ldpc_csm_and_stream();
  test_ldpc_systematic_noiseless();
  test_ldpc_linearity();
  test_codecs_allocate_nothing();
  return g_fails;
}

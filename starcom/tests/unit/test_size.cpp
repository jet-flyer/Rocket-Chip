// Checks and prints the size of the large COP and frame types.
// This file owns the check-fail count.
// No protocol state.
// Book: none.

// IVP increment 24 - size report (D-3/D-5 library-craft). Host sizeof
// of the types that blew Pico Core 0 (4 KiB, PICO_STACK_SIZE=0x1000).
// Numbers are printed so the increment record is measured, not invented.

#include "starcom/ccsds/conv.h"
#include "starcom/ccsds/cop1.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/ldpc.h"
#include "starcom/ccsds/types.h"

#include <array>
#include <cstddef>
#include <cstdio>

using starcom::ccsds::ConvDec;
using starcom::ccsds::Cop1Endpoint;
using starcom::ccsds::CoppEndpoint;
using starcom::ccsds::CsRxSync;
using starcom::ccsds::CsTxStream;
using starcom::ccsds::FarmP;
using starcom::ccsds::FopP;
using starcom::ccsds::kLdpcCodewordOctets;
using starcom::ccsds::kLdpcMessageOctets;
using starcom::ccsds::kTransferFrameMax;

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

void test_not_stack_safe_on_pico_core0()
{
  // These must live in BSS/static. Value-init on a 4 KiB stack reset-loops.
  CHECK(sizeof(CoppEndpoint) > 4096u);
  // Step 4.1c decoupling: TX sent storage scales with kCoppTxWindowCap x kCoppTxSduCap,
  // not 127 x kCoppTxSduCap (previous 127 x 64 CoppEndpoint was 10,136 B on host).
  CHECK(sizeof(CoppEndpoint) < 6144u);
  CHECK(sizeof(Cop1Endpoint) > 4096u);
  // Stage 3 SIMD survivor bits shrank ConvDec from >1024 B to 728 B.
  CHECK(sizeof(ConvDec) > 512u && sizeof(ConvDec) < 1024u);
  CHECK(sizeof(CsRxSync) > 4096u);
  CHECK(sizeof(CsTxStream) < 512u);
  CHECK(sizeof(std::array<std::byte, kTransferFrameMax>) ==
        kTransferFrameMax);
  // ldpcEncodeBlock keeps u[128]+p[128] automatic; must stay under the
  // GNU -Wstack-usage=1024 gate (CompilerWarnings.cmake).
  CHECK(kLdpcMessageOctets + kLdpcMessageOctets < 1024u);
  CHECK(kLdpcCodewordOctets == 256u);
}

void test_print_ivp24_sizes()
{
  std::printf(
      "IVP24 sizeof CoppEndpoint=%zu Cop1Endpoint=%zu FopP=%zu FarmP=%zu "
      "ConvDec=%zu CsRxSync=%zu CsTxStream=%zu "
      "kTransferFrameMax=%zu kLdpcMessageOctets=%zu\n",
      sizeof(CoppEndpoint), sizeof(Cop1Endpoint), sizeof(FopP), sizeof(FarmP),
      sizeof(ConvDec), sizeof(CsRxSync), sizeof(CsTxStream),
      kTransferFrameMax, kLdpcMessageOctets);
}

}  // namespace

int run_size_tests()
{
  test_not_stack_safe_on_pico_core0();
  test_print_ivp24_sizes();
  return g_fails;
}

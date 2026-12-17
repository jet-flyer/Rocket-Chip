// Compile-time checks that named constants keep their values.
// No state.
// Book: none.

#include "starcom/ccsds/clcw.h"
#include "starcom/ccsds/conv.h"
#include "starcom/ccsds/cop1.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/crc.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/farm1.h"
#include "starcom/ccsds/fop1.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/plcw.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/space_packet.h"
#include "starcom/ccsds/space_packet_service.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/uslp.h"
#include "starcom/ccsds/v3.h"

namespace starcom::ccsds
{

static_assert(kOctetMsb == 7U);
static_assert(kSeqHalfRange == 127U);
static_assert(kCrc16Init == 0xFFFFU);
static_assert(kClcwStatusMask == 0x07U);
static_assert(kClcwVcidMask == 0x3FU);
static_assert(kPlcwExpeditedMask == 0x07U);
static_assert(kFarm1WindowMax == 254U);
static_assert(kBe32HiShift == 24U);
static_assert(kSpVersionShift == 5U);
static_assert(kSpApidHighMask == 0x07U);
static_assert(kSpApidMask == 0x7FFU);
static_assert(kSpSeqFlagsShift == 6U);
static_assert(kSpSeqCountHighMask == 0x3FU);
static_assert(kV3TfvnShift == 6U);
static_assert(kV3PcidShift == 7U);
static_assert(kV3PortMask == 0x07U);
static_assert(kV3LengthHighMask == 0x07U);
static_assert(kUslpScidNibbleMask == 0x0FU);
static_assert(kUslpScidHiShift == 12U);
static_assert(kUslpVcidPartMask == 0x07U);
static_assert(kUslpVcidLoShift == 5U);
static_assert(kUslpMapMask == 0x0FU);
static_assert(kUslpUpidMask == 0x1FU);
static_assert(kUslpRuleShift == 5U);
static_assert(kUslpRuleMask == 0x07U);
static_assert(kUslpVcfLenMask == 0x07U);
static_assert(kUslpVcfLenMax == 7U);
static_assert(kUslpLengthHeaderOctets == 6U);
static_assert(kDirectiveBits == 16U);
static_assert(kMacSs0 == 0U);
static_assert(kMacSs1 == 1U);
static_assert(kMacSs2 == 2U);
static_assert(kMacSs3 == 3U);
static_assert(kMacSs4 == 4U);
static_assert(kMacSs5 == 5U);
static_assert(kMacSs6 == 6U);
static_assert(kMacSs7 == 7U);
static_assert(kMacXNoMoreData == 5U);
static_assert(kMacYActOnRccd == 5U);
static_assert(kSpduTypeMask == 0x07U);
static_assert(kSetVrSpareMask == 0xF8U);
static_assert(kDirTypeMsb == 13U);
static_assert(kPhyModeMask == 0x07U);
static_assert(kPhyRateMask == 0x0FU);
static_assert(kPhyModBit == 7U);
static_assert(kPhyFreqMask == 0x07U);
static_assert(kPhyFreqShift == 10U);
static_assert(kCtrlTimeMask == 0x3FU);
static_assert(kCtrlDuplexMask == 0x07U);
static_assert(kCtrlDuplexShift == 6U);
static_assert(kCtrlRnmdBit == 11U);
static_assert(kCtrlPassBit == 12U);
static_assert(kPlExtDataShift == 5U);
static_assert(kPlExtModeShift == 7U);
static_assert(kPlExtScramShift == 9U);
static_assert(kPlExtDiffBit == 11U);
static_assert(kPlExtRsBit == 12U);
static_assert(kFopPSentCap == 127U);
static_assert(kSpacePacketSeqMask == 0x3FFFU);
static_assert(kSpacePacketSeqHalf == 0x2000U);
static_assert(kConvStates == 64U);
static_assert(kConvTraceback == 35U);
static_assert(kCsIdlePn == 0x352EF853U);
static_assert(kCsAsm24 == 0xFAF320U);
static_assert(kCsMaxPltuBytes == 2055U);
static_assert(kPhyEncodingConv == 0x01U);
static_assert(kPhyEncodingBypass == 0x02U);
static_assert(kPhyRateInvalid == 0xFFU);

}  // namespace starcom::ccsds

int run_constant_tests()
{
  return 0;
}

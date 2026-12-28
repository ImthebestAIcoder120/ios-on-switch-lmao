// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "SwitchAudioAhub.h"

namespace switch_audio_ahub {
namespace {

constexpr uint32_t kOpeBase = kOpe1Base;
constexpr uint32_t kPeqBase = kPeq1Base;
constexpr uint32_t kMbdrcBase = kMbdrc1Base;
constexpr uint32_t kTimeoutUs = 10000u;

}  // namespace

bool opeConfigure(volatile uint8_t *ahub, uint32_t, bool, uint32_t channels)
{
    if (!ahub || channels < 1u || channels > 8u) {
        return false;
    }
    switch_mmio_write32(ahub, kOpeBase + kOpeEnable, 0u);
    if (!waitReg(ahub, kOpeBase + kOpeStatus, 1u, 0u, kTimeoutUs)) {
        return false;
    }
    // Reset OPE1 as a whole before programming (TRM Ch. 23.2.12 forbids standalone PEQ_SOFT_RESET).
    switch_mmio_write32(ahub, kOpeBase + kOpeSoftReset, 1u);
    if (!waitReg(ahub, kOpeBase + kOpeSoftReset, 1u, 0u, kTimeoutUs)) {
        return false;
    }
    const uint32_t cif = switch_audio_ahub_cif(channels);
    switch_mmio_write32(ahub, kOpeBase + kOpeRxCif, cif);
    switch_mmio_write32(ahub, kOpeBase + kOpeTxCif, cif);
    switch_mmio_write32(ahub, kOpeBase + kOpeDir, kOpeDirPeqToMbdrc);
    // The speaker tuning runs in the RT5639's own EQ/DRC; OPE1 passes audio through.
    switch_mmio_write32(ahub, kMbdrcBase + kMbdrcCfg, 0u);
    switch_mmio_write32(ahub, kPeqBase + kPeqCfg, kPeqCfgUnbias);
    return true;
}

void opeEnable(volatile uint8_t *ahub)
{
    switch_mmio_write32(ahub, kOpeBase + kOpeEnable, 1u);
}

bool opeStop(volatile uint8_t *ahub)
{
    if (!ahub) {
        return false;
    }
    switch_mmio_write32(ahub, kOpeBase + kOpeEnable, 0u);
    return waitReg(ahub, kOpeBase + kOpeStatus, 1u, 0u, kTimeoutUs);
}

}  // namespace switch_audio_ahub

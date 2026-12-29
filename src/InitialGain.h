#ifndef DEVOURER_INITIAL_GAIN_H
#define DEVOURER_INITIAL_GAIN_H

#include <cstdint>

/* Receive start gain (IGI, initial gain index): the gain the front end waits
 * at before a packet arrives. A higher index is a lower gain: weak signals and
 * noise no longer start the receiver, and weak wanted packets are missed too.
 * One index step is nominally 1 dB (phydm: dBm = index - 110). */
namespace devourer {

/* Bounds of the vendor's dynamic gain loop for the RTL8812A/8814A/8821A
 * (phydm_dig.c: dm_dig_min, DIG_MAX_PERFORMANCE_MODE). Below the floor the
 * vendor never goes; above the ceiling reception is not characterised. */
constexpr int kJaguar1IgiMin = 0x1C;
constexpr int kJaguar1IgiMax = 0x5A;
/* Written at bring-up when no value is configured. */
constexpr int kJaguar1IgiDefault = 0x1C;

/* Takes an int so that a caller can check a raw setting before narrowing it to
 * the register's byte. */
constexpr bool jaguar1_igi_valid(int igi) {
  return igi >= kJaguar1IgiMin && igi <= kJaguar1IgiMax;
}

/* The index read back from the chip, per receive path. */
struct InitialGain {
  bool valid = false;
  uint8_t path_a = 0;
  uint8_t path_b = 0;
};

} // namespace devourer

#endif /* DEVOURER_INITIAL_GAIN_H */

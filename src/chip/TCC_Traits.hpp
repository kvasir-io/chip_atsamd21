#pragma once
// The SAM D21's TCCs (chip_atsam_common TccTone.hpp): what each instance has and which pin carries which waveform
// output.
#include "Variant.hpp"

#include <array>

namespace Kvasir::Tcc::Traits {

struct InstanceFacts {
    unsigned ccChannels;    // compare/capture channels (CC_NUM)
    unsigned outputs;       // waveform outputs (WO_NUM)
    unsigned counterBits;   // counter size
};

// SAM D21 datasheet DS40001882L, Table 7-7 "TCC Configuration Summary"
template<unsigned Instance>
struct Facts;

template<>
struct Facts<0> {
    static constexpr InstanceFacts value{4, 8, 24};
};

template<>
struct Facts<1> {
    static constexpr InstanceFacts value{2, 4, 24};
};

template<>
struct Facts<2> {
    static constexpr InstanceFacts value{2, 2, 16};
};

#ifndef KVASIR_CHIP_ATSAMD21G18A
// of the supported parts only the L variant has TCC3 (Table 7-2 note 8)
template<>
struct Facts<3> {
    static constexpr InstanceFacts value{4, 8, 24};
};
#endif

struct PinInfo {
    int instance;
    int port;
    int pin;
    int function;   // PORT peripheral function: E = 4, F = 5
    int output;     // WO[x]
};

// DS40001882L Tables 7-1 and 7-2 "PORT Function Multiplexing", the pins of the 48-pin (G) packages. Whether this part
// bonds a pin is Io's check (PA00/PA01 are not on the L variants). On one early silicon revision TCC0/WO[6] on PA16
// and WO[7] on PA17 do not work (errata DS80000760 1.16.18).
inline constexpr std::array pinMuxInfos{
  // TCC0
  PinInfo{0, 0,  4, 4, 0},
  PinInfo{0, 0,  5, 4, 1},
  PinInfo{0, 0,  8, 4, 0},
  PinInfo{0, 0,  9, 4, 1},
  PinInfo{0, 0, 10, 5, 2},
  PinInfo{0, 0, 11, 5, 3},
  PinInfo{0, 1, 10, 5, 4},
  PinInfo{0, 1, 11, 5, 5},
  PinInfo{0, 0, 12, 5, 6},
  PinInfo{0, 0, 13, 5, 7},
  PinInfo{0, 0, 14, 5, 4},
  PinInfo{0, 0, 15, 5, 5},
  PinInfo{0, 0, 16, 5, 6},
  PinInfo{0, 0, 17, 5, 7},
  PinInfo{0, 0, 18, 5, 2},
  PinInfo{0, 0, 19, 5, 3},
  PinInfo{0, 0, 20, 5, 6},
  PinInfo{0, 0, 21, 5, 7},
  PinInfo{0, 0, 22, 5, 4},
  PinInfo{0, 0, 23, 5, 5},
  // TCC1
  PinInfo{1, 0,  6, 4, 0},
  PinInfo{1, 0,  7, 4, 1},
  PinInfo{1, 0,  8, 5, 2},
  PinInfo{1, 0,  9, 5, 3},
  PinInfo{1, 0, 10, 4, 0},
  PinInfo{1, 0, 11, 4, 1},
  PinInfo{1, 0, 24, 5, 2},
  PinInfo{1, 0, 25, 5, 3},
  PinInfo{1, 0, 30, 4, 0},
  PinInfo{1, 0, 31, 4, 1},
  // TCC2
  PinInfo{2, 0,  0, 4, 0},
  PinInfo{2, 0,  1, 4, 1},
  PinInfo{2, 0, 12, 4, 0},
  PinInfo{2, 0, 13, 4, 1},
  PinInfo{2, 0, 16, 4, 0},
  PinInfo{2, 0, 17, 4, 1},
#ifndef KVASIR_CHIP_ATSAMD21G18A
  // TCC3 (L variants)
  PinInfo{3, 0,  2, 5, 0},
  PinInfo{3, 0,  3, 5, 1},
  PinInfo{3, 0,  4, 5, 2},
  PinInfo{3, 0,  5, 5, 3},
  PinInfo{3, 0,  6, 5, 4},
  PinInfo{3, 0,  7, 5, 5},
  PinInfo{3, 1,  2, 5, 2},
  PinInfo{3, 1,  3, 5, 3},
  PinInfo{3, 1,  8, 5, 6},
  PinInfo{3, 1,  9, 5, 7},
  PinInfo{3, 0, 27, 5, 6},
  PinInfo{3, 0, 28, 5, 7},
  PinInfo{3, 0, 30, 5, 4},
  PinInfo{3, 0, 31, 5, 5},
#endif
};

}   // namespace Kvasir::Tcc::Traits

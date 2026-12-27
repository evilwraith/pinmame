// license:BSD-3-Clause

#pragma once

/* core_rgb.h's pixel conversions for C++ code outside PinMAME's core (the SPIKE 2 and Chicago Gaming subsystems),
   which has neither PinMAME's integer types nor its INLINE. The build may define INLINE for the C core with a compiler's
   own attributes (libpinmame's CMakeLists: GCC's always_inline, which MSVC refuses), so these functions get a plain
   static inline of their own and INLINE is left as it was */

#include <cstdint>

typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef uint32_t UINT32;

#pragma push_macro("INLINE")
#undef INLINE
#define INLINE static inline
#include "core_rgb.h"
#pragma pop_macro("INLINE")

#pragma once
#include <stdint.h>

namespace vc {

// Parses the body of an AT+CCLK? reply, "yy/MM/dd,hh:mm:ss+zz": the modem's LOCAL
// time followed by its offset from UTC in quarter hours (+04 = UTC+1).
// Writes UTC seconds since the Unix epoch. Accepts only 2025-2060: an unset modem
// clock reads "70/01/01" or "80/01/06", which a two-digit year would turn into 2070/2080.
bool cclkToUtcSeconds(const char* text, int64_t& utcSeconds);

}  // namespace vc

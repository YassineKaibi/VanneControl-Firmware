#include "vc_clock.h"

#include <stdio.h>

namespace vc {
namespace {

// Days since 1970-01-01 for a Gregorian date (Howard Hinnant's days_from_civil).
// Avoids mktime/timegm, whose result depends on the process time zone.
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

}  // namespace

bool cclkToUtcSeconds(const char* text, int64_t& utcSeconds) {
    int yy, mo, dd, hh, mi, ss, quarters;
    char sign;
    if (sscanf(text, "%2d/%2d/%2d,%2d:%2d:%2d%c%d",
               &yy, &mo, &dd, &hh, &mi, &ss, &sign, &quarters) != 8) {
        return false;
    }
    if (yy < 25 || yy > 60 || mo < 1 || mo > 12 || dd < 1 || dd > 31 ||
        hh < 0 || hh > 23 || mi < 0 || mi > 59 || ss < 0 || ss > 59 ||
        (sign != '+' && sign != '-')) {
        return false;
    }

    const int64_t localSeconds = daysFromCivil(2000 + yy, (unsigned)mo, (unsigned)dd) * 86400LL +
                                 hh * 3600LL + mi * 60LL + ss;
    const int64_t zoneSeconds = (sign == '-' ? -1LL : 1LL) * quarters * 15LL * 60LL;
    utcSeconds = localSeconds - zoneSeconds;
    return true;
}

}  // namespace vc

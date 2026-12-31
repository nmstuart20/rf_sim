#!/usr/bin/env python3
"""Writes ionosphere.ionex: an invented, smooth ionosphere for case 2 of
`cargo xtask validate gnss`. It is not a measurement. A daytime bulge follows the Sun, as
in the broadcast model, but its shape, its level and a wave across it differ from
anything Klobuchar coefficients can describe. Run: python3 make_ionosphere.py > ionosphere.ionex
"""
import math


def tec(lat, lon, hour):
    """Vertical electron content in TECU at a latitude, longitude (degrees) and UT hour."""
    local = (hour + lon / 15.0 + 12.0) % 24.0 - 12.0
    from_peak = (local - 13.5 + 12.0) % 24.0 - 12.0
    bulge = 38.0 * math.cos(math.radians(lat)) ** 1.5 * math.exp(-((from_peak / 4.0) ** 2))
    wave = 3.0 * math.sin(math.radians(4.0 * lon + 3.0 * lat) + hour)
    return 9.0 + bulge + wave


def line(body, label):
    print(f"{body:<60}{label:<20}".rstrip())


def main():
    hours = [12, 13, 14]
    line("     1.0            IONOSPHERE MAPS     GPS", "IONEX VERSION / TYPE")
    line("make_ionosphere.py  iqsim               20261230 000000 UTC", "PGM / RUN BY / DATE")
    line("Invented for a receiver test. Not a measurement.", "COMMENT")
    line(f"  2024     6    28{hours[0]:6}     0     0", "EPOCH OF FIRST MAP")
    line(f"  2024     6    28{hours[-1]:6}     0     0", "EPOCH OF LAST MAP")
    line("  3600", "INTERVAL")
    line(f"{len(hours):6}", "# OF MAPS IN FILE")
    line("  COSZ", "MAPPING FUNCTION")
    line("     0.0", "ELEVATION CUTOFF")
    line("  6371.0", "BASE RADIUS")
    line("     2", "MAP DIMENSION")
    line("   450.0 450.0   0.0", "HGT1 / HGT2 / DHGT")
    line("    87.5 -87.5  -2.5", "LAT1 / LAT2 / DLAT")
    line("  -180.0 180.0   5.0", "LON1 / LON2 / DLON")
    line("    -2", "EXPONENT")
    line("", "END OF HEADER")
    for n, hour in enumerate(hours, 1):
        line(f"{n:6}", "START OF TEC MAP")
        line(f"  2024     6    28{hour:6}     0     0", "EPOCH OF CURRENT MAP")
        for i in range(71):
            lat = 87.5 - 2.5 * i
            line(f"  {lat:6.1f}-180.0 180.0   5.0 450.0", "LAT/LON1/LON2/DLON/H")
            row = [round(100.0 * tec(lat, -180.0 + 5.0 * k, hour)) for k in range(73)]
            for k in range(0, 73, 16):
                print("".join(f"{v:5}" for v in row[k : k + 16]))
        line(f"{n:6}", "END OF TEC MAP")
    line("", "END OF FILE")


main()

"""NMEA/PQTM protocol parser for the Quectel LG580P GNSS receiver.

Provides line-level reading from a serial stream, XOR checksum verification,
and typed parse functions for the standard GGA/GST sentences and the
Quectel-proprietary PQTMPVT/PQTMTAR sentences.

Field names and semantics follow "LG290P&LGx80P Series GNSS Protocol
Specification" v1.1 (Quectel, 2025-07-25):
- Chapter 2.2.2 GGA  (position fix + RTK quality indicator)
- Chapter 2.2.9 GST  (pseudorange/position error statistics)
- Chapter 2.3.24 PQTMPVT (GNSS-only position/velocity/time)
- Chapter 2.3.42 PQTMTAR (dual-antenna time and attitude / heading)

Unlike u-blox UBX, NMEA/PQTM sentences are ASCII, comma-delimited, and
terminated by a two-character XOR checksum after '*' -- no binary struct
unpacking is required.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import serial

# RTK / heading solution quality codes shared by GGA<Quality> and
# PQTMTAR<Quality> (spec chapters 2.2.2 and 2.3.42).
_QUALITY_RTK_FIXED = 4   # GGA: "RTK fixed integers" / PQTMTAR: "Fix Heading"
_QUALITY_RTK_FLOAT = 5   # GGA: "Float RTK" / PQTMTAR: "Float Heading"


def compute_nmea_checksum(payload: str) -> int:
    """Compute the NMEA 8-bit XOR checksum over the sentence payload.

    `payload` is everything between (but not including) '$' and '*'.
    """
    result = 0
    for ch in payload:
        result ^= ord(ch)
    return result


def read_nmea_line(ser: serial.Serial) -> Optional[str]:
    """Read one NMEA/PQTM sentence after the leading '$' has been consumed.

    Reads up to the next newline, verifies the trailing '*XX' checksum, and
    returns the full sentence (including the leading '$' and the checksum)
    unchanged -- suitable for re-publishing verbatim (e.g. GGA to /gngga for
    NTRIP position feedback). Returns None if the line is malformed, too
    short, or the checksum does not match.
    """
    raw = ser.readline()
    if not raw:
        return None
    try:
        line = raw.decode('ascii', errors='ignore').strip()
    except Exception:
        return None

    if '*' not in line:
        return None
    payload, _, checksum_str = line.rpartition('*')
    checksum_str = checksum_str[:2]
    if len(checksum_str) < 2 or not payload:
        return None
    try:
        expected = int(checksum_str, 16)
    except ValueError:
        return None
    if compute_nmea_checksum(payload) != expected:
        return None

    return '$' + payload + '*' + checksum_str


def sentence_fields(sentence: str) -> tuple[str, list[str]]:
    """Split a validated sentence into (formatter, fields).

    `sentence` is as returned by read_nmea_line. `formatter` is the address
    field (e.g. 'GNGGA', 'PQTMPVT'). `fields` are
    the remaining comma-separated data fields, with empty strings preserved
    (NMEA/PQTM use empty fields to mean "null/invalid").
    """
    body = sentence[1:].split('*', 1)[0]
    parts = body.split(',')
    return parts[0], parts[1:]


def _f(value: str) -> Optional[float]:
    """Parse a numeric field, returning None for empty ("null") fields."""
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        return None


def _i(value: str) -> Optional[int]:
    """Parse an integer field, returning None for empty ("null") fields."""
    if not value:
        return None
    try:
        return int(value)
    except ValueError:
        return None


def _nmea_latlon_to_deg(value: str, hemisphere: str) -> Optional[float]:
    """Convert NMEA ddmm.mmmm...  / dddmm.mmmm... + hemisphere to decimal degrees."""
    if not value or not hemisphere:
        return None
    try:
        raw = float(value)
    except ValueError:
        return None
    degrees = int(raw // 100)
    minutes = raw - degrees * 100
    deg = degrees + minutes / 60.0
    if hemisphere in ('S', 'W'):
        deg = -deg
    return deg


def _rtk_status_from_quality(quality: Optional[int]) -> int:
    """Map GGA/PQTMTAR <Quality> to the repo-wide RTK status convention.

    0 = No RTK, 1 = Float, 2 = Fixed (same convention as PVT.fix_status /
    RELPOSNED.fix_status in bme_common_msgs).
    """
    if quality == _QUALITY_RTK_FIXED:
        return 2
    if quality == _QUALITY_RTK_FLOAT:
        return 1
    return 0


@dataclass
class GgaSentence:
    """Parsed GGA (Global Positioning System Fix Data) fields.

    Synopsis (spec 2.2.2):
    $<TalkerID>GGA,<UTC>,<Lat>,<N/S>,<Lon>,<E/W>,<Quality>,<NumSatUsed>,
    <HDOP>,<Alt>,M,<Sep>,M,<DiffAge>,<DiffStation>*<Checksum>
    """

    utc: str
    latitude_deg: Optional[float]
    longitude_deg: Optional[float]
    quality: Optional[int]
    num_sat_used: Optional[int]
    hdop: Optional[float]
    altitude_m: Optional[float]        # above MSL (geoid)
    geoid_sep_m: Optional[float]       # ellipsoid - MSL
    diff_age_s: Optional[float]
    diff_station: Optional[int]
    # Derived
    fix_status: int                    # 0=No RTK, 1=Float, 2=Fixed


def parse_gga(fields: list[str]) -> Optional[GgaSentence]:
    """Parse GGA data fields (formatter already stripped) into a GgaSentence."""
    if len(fields) < 14:
        return None

    (utc, lat, ns, lon, ew, quality, num_sat_used, hdop,
     alt, _unit_alt, sep, _unit_sep, diff_age, diff_station) = fields[:14]

    quality_i = _i(quality)

    return GgaSentence(
        utc=utc,
        latitude_deg=_nmea_latlon_to_deg(lat, ns),
        longitude_deg=_nmea_latlon_to_deg(lon, ew),
        quality=quality_i,
        num_sat_used=_i(num_sat_used),
        hdop=_f(hdop),
        altitude_m=_f(alt),
        geoid_sep_m=_f(sep),
        diff_age_s=_f(diff_age),
        diff_station=_i(diff_station),
        fix_status=_rtk_status_from_quality(quality_i),
    )


@dataclass
class GstSentence:
    """Parsed GST (GNSS Pseudorange Error Statistics) fields.

    Synopsis (spec 2.2.9):
    $<TalkerID>GST,<UTC>,<RMS_D>,<MajorD>,<MinorD>,<Orient>,<LatD>,<LonD>,
    <AltD>*<Checksum>
    """

    utc: str
    rms_d_m: Optional[float]
    major_d_m: Optional[float]
    minor_d_m: Optional[float]
    orient_deg: Optional[float]
    lat_d_m: Optional[float]           # 1-sigma latitude error [m]
    lon_d_m: Optional[float]           # 1-sigma longitude error [m]
    alt_d_m: Optional[float]           # 1-sigma altitude error [m]


def parse_gst(fields: list[str]) -> Optional[GstSentence]:
    """Parse GST data fields (formatter already stripped) into a GstSentence."""
    if len(fields) < 8:
        return None

    utc, rms_d, major_d, minor_d, orient, lat_d, lon_d, alt_d = fields[:8]

    return GstSentence(
        utc=utc,
        rms_d_m=_f(rms_d),
        major_d_m=_f(major_d),
        minor_d_m=_f(minor_d),
        orient_deg=_f(orient),
        lat_d_m=_f(lat_d),
        lon_d_m=_f(lon_d),
        alt_d_m=_f(alt_d),
    )


@dataclass
class PqtmPvt:
    """Parsed PQTMPVT (GNSS-only PVT result) fields.

    Synopsis (spec 2.3.24):
    $PQTMPVT,<MsgVer>,<TOW>,<Date>,<Time>,<Res>,<FixType>,<NumSV>,<LeapS>,
    <Lat>,<Lon>,<Alt>,<Sep>,<VelN>,<VelE>,<VelD>,<Spd>,<Heading>,<COG>,
    <HDOP>,<PDOP>*<Checksum>

    Note: <FixType> only distinguishes No fix/2D/3D -- it carries no RTK
    float/fixed information. RTK status must come from GGA<Quality> instead.
    <Lat>/<Lon>/<Alt> are already plain decimal degrees/meters (no UBX-style
    1e-7 scaling needed).
    """

    msg_ver: int
    tow_ms: Optional[int]
    date: str
    time: str
    fix_type: Optional[int]            # 0=No fix, 2=2D, 3=3D
    num_sv: Optional[int]
    leap_s: Optional[float]
    latitude_deg: Optional[float]
    longitude_deg: Optional[float]
    altitude_m: Optional[float]        # above MSL (geoid)
    geoid_sep_m: Optional[float]       # ellipsoid - MSL
    vel_n: Optional[float]             # [m/s]
    vel_e: Optional[float]             # [m/s]
    vel_d: Optional[float]             # [m/s]
    speed: Optional[float]             # ground speed [m/s]
    heading_of_motion_deg: Optional[float]
    cog_deg: Optional[float]
    hdop: Optional[float]
    pdop: Optional[float]


def parse_pqtmpvt(fields: list[str]) -> Optional[PqtmPvt]:
    """Parse PQTMPVT data fields (formatter already stripped) into a PqtmPvt."""
    if len(fields) < 19:
        return None

    (msg_ver, tow, date, time, _res, fix_type, num_sv, leap_s,
     lat, lon, alt, sep, vel_n, vel_e, vel_d, spd,
     heading, cog, hdop) = fields[:19]
    pdop = fields[19] if len(fields) > 19 else ''

    msg_ver_i = _i(msg_ver)
    if msg_ver_i is None:
        return None

    return PqtmPvt(
        msg_ver=msg_ver_i,
        tow_ms=_i(tow),
        date=date,
        time=time,
        fix_type=_i(fix_type),
        num_sv=_i(num_sv),
        leap_s=_f(leap_s),
        latitude_deg=_f(lat),
        longitude_deg=_f(lon),
        altitude_m=_f(alt),
        geoid_sep_m=_f(sep),
        vel_n=_f(vel_n),
        vel_e=_f(vel_e),
        vel_d=_f(vel_d),
        speed=_f(spd),
        heading_of_motion_deg=_f(heading),
        cog_deg=_f(cog),
        hdop=_f(hdop),
        pdop=_f(pdop),
    )


@dataclass
class PqtmTar:
    """Parsed PQTMTAR (dual-antenna Time And Attitude) fields.

    Synopsis (spec 2.3.42, LG580P-only):
    $PQTMTAR,<MsgVer>,<Time>,<Quality>,<Res>,<Length>,<Pitch>,<Roll>,
    <Heading>,<Acc_Pitch>,<Acc_Roll>,<Acc_Heading>,<UsedSV>*<Checksum>

    <Heading> is the true (compass) heading of the ANT1->ANT2 baseline,
    0..360 deg clockwise from true north -- the same convention as the
    standard HDT/THS sentences, and the NED-style convention u-blox exposes
    as qgc_heading. It must be converted to the repo's ENU yaw convention
    (East=0 deg, CCW positive) before publishing: enu_deg = 90 - heading_deg.
    """

    msg_ver: int
    time: str
    quality: Optional[int]
    length_m: Optional[float]          # antenna baseline length
    pitch_deg: Optional[float]
    roll_deg: Optional[float]
    heading_deg: Optional[float]       # true heading, CW from north
    acc_pitch_deg: Optional[float]
    acc_roll_deg: Optional[float]
    acc_heading_deg: Optional[float]
    used_sv: Optional[int]
    # Derived
    fix_status: int                    # 0=No RTK, 1=Float, 2=Fixed


def parse_pqtmtar(fields: list[str]) -> Optional[PqtmTar]:
    """Parse PQTMTAR data fields (formatter already stripped) into a PqtmTar."""
    if len(fields) < 11:
        return None

    (msg_ver, time, quality, _res, length, pitch, roll,
     heading, acc_pitch, acc_roll, acc_heading) = fields[:11]
    used_sv = fields[11] if len(fields) > 11 else ''

    msg_ver_i = _i(msg_ver)
    if msg_ver_i is None:
        return None

    quality_i = _i(quality)

    return PqtmTar(
        msg_ver=msg_ver_i,
        time=time,
        quality=quality_i,
        length_m=_f(length),
        pitch_deg=_f(pitch),
        roll_deg=_f(roll),
        heading_deg=_f(heading),
        acc_pitch_deg=_f(acc_pitch),
        acc_roll_deg=_f(acc_roll),
        acc_heading_deg=_f(acc_heading),
        used_sv=_i(used_sv),
        fix_status=_rtk_status_from_quality(quality_i),
    )

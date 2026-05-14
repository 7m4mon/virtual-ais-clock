"""
NMEA 0183 position sentence output tool

Generate standard GPS/NMEA 0183 position sentences from a specified
latitude/longitude and send them repeatedly to a serial COM port.

This program outputs:
- $GPRMC
- $GPGGA
- $GPGLL
- $GPVTG
- $GPGBS

Main features:
- Uses the current UTC time in generated sentences
- Sends NMEA 0183 text sentences to a user-specified serial port
- Supports configurable latitude, longitude, baud rate, interval,
  speed over ground, course over ground, and altitude
- Can be stopped cleanly with Ctrl+C

Typical use case:
- Feed external equipment or PC software with simulated GPS/NMEA data
- Test NMEA 0183 input functions without a real GPS receiver

Notes:
- This is a software test / simulation tool.
- It does not receive real GNSS data.
- It is intended for development, lab testing, and integration checks.
"""
"""
NMEA0183 Position Sentence Output Program

指定した緯度・経度をもとに、GPRMC, GPGGA, GPGLL, GPVTG, GPGBS の
各NMEA0183センテンスを生成し、現在のUTC時刻を反映して
定期的にCOMポートへ送信するPythonプログラム。

使い方:
    python nmea_out.py --port COM3 --baud 4800 --lat -37.8136 --lon 144.9631

作成日:
    2026-03-26

作者:
    7M4MON
"""

import argparse
import datetime
import time
import serial


def nmea_checksum(sentence_body: str) -> str:
    cs = 0
    for ch in sentence_body:
        cs ^= ord(ch)
    return f"{cs:02X}"


def make_nmea(sentence_body: str) -> str:
    return f"${sentence_body}*{nmea_checksum(sentence_body)}"


def decimal_to_nmea_lat(lat: float):
    hemisphere = "N" if lat >= 0 else "S"
    lat_abs = abs(lat)
    degrees = int(lat_abs)
    minutes = (lat_abs - degrees) * 60
    return f"{degrees:02d}{minutes:07.4f}", hemisphere


def decimal_to_nmea_lon(lon: float):
    hemisphere = "E" if lon >= 0 else "W"
    lon_abs = abs(lon)
    degrees = int(lon_abs)
    minutes = (lon_abs - degrees) * 60
    return f"{degrees:03d}{minutes:07.4f}", hemisphere


def build_sentences(
    lat: float,
    lon: float,
    sog_knots: float = 0.0,
    cog_deg: float = 0.0,
    altitude_m: float = 50.0
):
    now = datetime.datetime.utcnow()

    time_str = now.strftime("%H%M%S") + f".{int(now.microsecond / 10000):02d}"
    date_str = now.strftime("%d%m%y")

    lat_str, lat_ns = decimal_to_nmea_lat(lat)
    lon_str, lon_ew = decimal_to_nmea_lon(lon)

    # GPRMC: Recommended Minimum Navigation Information
    gprmc = make_nmea(
        f"GPRMC,{time_str},A,{lat_str},{lat_ns},{lon_str},{lon_ew},{sog_knots:.1f},{cog_deg:.1f},{date_str},,,A"
    )

    # GPGGA: Global Positioning System Fix Data
    gpgga = make_nmea(
        f"GPGGA,{time_str},{lat_str},{lat_ns},{lon_str},{lon_ew},1,08,0.9,{altitude_m:.1f},M,0.0,M,,"
    )

    # GPGLL: Geographic Position – Latitude/Longitude
    gpgll = make_nmea(
        f"GPGLL,{lat_str},{lat_ns},{lon_str},{lon_ew},{time_str},A,A"
    )

    # GPVTG: Track Made Good and Ground Speed
    gpkmh = sog_knots * 1.852
    gpvtg = make_nmea(
        f"GPVTG,{cog_deg:.1f},T,,M,{sog_knots:.1f},N,{gpkmh:.1f},K,A"
    )

    # GPGBS: GNSS Satellite Fault Detection
    # まずはRAIM用に最低限の固定値を送る
    # フィールド:
    # UTC, err_lat, err_lon, err_alt, failed_sat_id, prob_missed, bias, stddev_bias, system_id, signal_id
    gpgbs = make_nmea(
        f"GPGBS,{time_str},1.0,1.0,2.0,,,,,,"
    )

    return [gprmc, gpgga, gpgll, gpvtg, gpgbs]


def main():
    parser = argparse.ArgumentParser(
        description="Send NMEA0183 position sentences to a COM port repeatedly."
    )
    parser.add_argument("--port", required=True, help="COM port name, e.g. COM3")
    parser.add_argument("--baud", type=int, default=4800, help="Baud rate (default: 4800)")
    parser.add_argument("--lat", type=float, required=True, help="Latitude in decimal degrees")
    parser.add_argument("--lon", type=float, required=True, help="Longitude in decimal degrees")
    parser.add_argument("--interval", type=float, default=1.0, help="Send interval in seconds (default: 1.0)")
    parser.add_argument("--sog", type=float, default=0.0, help="Speed over ground in knots (default: 0.0)")
    parser.add_argument("--cog", type=float, default=0.0, help="Course over ground in degrees (default: 0.0)")
    parser.add_argument("--alt", type=float, default=50.0, help="Altitude in meters for GPGGA (default: 50.0)")

    args = parser.parse_args()

    ser = serial.Serial(
        port=args.port,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=1
    )

    print(f"Opened {args.port} at {args.baud} bps")
    print("Press Ctrl+C to stop.")

    try:
        while True:
            sentences = build_sentences(
                lat=args.lat,
                lon=args.lon,
                sog_knots=args.sog,
                cog_deg=args.cog,
                altitude_m=args.alt
            )

            for s in sentences:
                line = s + "\r\n"
                ser.write(line.encode("ascii"))
                print(s)

            time.sleep(args.interval)

    except KeyboardInterrupt:
        print("\nStopped by user.")

    finally:
        ser.close()
        print("Serial port closed.")


if __name__ == "__main__":
    main()
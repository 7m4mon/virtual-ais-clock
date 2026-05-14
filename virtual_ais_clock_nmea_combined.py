"""
virtual-ais-clock + own-ship NMEA output

Generate an analog clock using virtual AIS targets and output it together
with own-ship GPS/NMEA sentences on a single serial port and optional TCP server.

This program DOES NOT transmit any radio signal.
It only generates NMEA/AIS text sentences on a PC and sends them to:
  1) a serial COM port
  2) optional TCP clients

Output data includes:
- AIS:
    * !AIVDM position reports (Message 1)
    * !AIVDM static data reports (Message 24 Part A / Part B)
- GPS / own-ship NMEA:
    * $GPRMC
    * $GPGGA
    * $GPGLL
    * $GPVTG
    * $GPGBS

Main features:
- Outputs own-ship NMEA position data
- Generates virtual AIS targets arranged as:
    * center marker
    * hour hand
    * minute hand
    * second hand
    * 12 clock dial markers
- Can send both AIS and GPS sentences through one serial stream
- Can optionally mirror the same mixed stream over TCP
- Supports clean shutdown with Ctrl+C

Typical use case:
- Feed a chart plotter or PC application that accepts both AIS and GPS
  data from a single serial input
- Display an analog clock made of virtual AIS targets
- Provide own-ship position at the same time

Notes:
- This is a software visualization / testing tool.
- It is intended for safe offline experiments and display purposes.
- It is NOT intended for real navigation or real AIS transmission.
- A baud rate of 38400 bps is recommended when mixing AIS and GPS.
"""

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
AIS clock targets + own-ship NMEA position output

統合版:
- virtual_ais_clock.py の AIS疑似ターゲット出力
- nmea_position_output.py の 自船位置 NMEA0183 出力

1つのCOMポートへ、以下を混在出力します。
- AIS: !AIVDM / Message 1, 24
- GPS: $GPRMC, $GPGGA, $GPGLL, $GPVTG, $GPGBS

想定用途:
- 受け側アプリ/機器が 1 本のシリアル入力で AIS と GPS を同時に受けられる場合
- ボーレートは 38400 bps を推奨

例:
    python ais_nmea_combined.py --port COM12 --baud 38400 --lat -37.8136 --lon 144.9631

オプション:
- --tcp-port を指定すると、AIS/GPS混在データをTCPでも配信可能
- --no-tcp でTCPサーバー無効
"""

import argparse
import datetime
import math
import socket
import threading
import time
from datetime import datetime as dt, timezone, timedelta

import serial


# =========================================================
# グローバル状態
# =========================================================

shutdown_event = threading.Event()
client_threads = []
tcp_clients = []
tcp_clients_lock = threading.Lock()

CONFIG = None
serial_output = None


# =========================================================
# 出力先管理
# =========================================================

class SerialOutput:
    def __init__(self, port, baudrate, bytesize, parity, stopbits, timeout):
        self.port = port
        self.baudrate = baudrate
        self.bytesize = bytesize
        self.parity = parity
        self.stopbits = stopbits
        self.timeout = timeout
        self.ser = None
        self.lock = threading.Lock()

    def open(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=self.bytesize,
                parity=self.parity,
                stopbits=self.stopbits,
                timeout=self.timeout,
            )
            print(f"[*] Serial output opened: {self.port} @ {self.baudrate} bps")
        except Exception as e:
            self.ser = None
            print(f"[!] Failed to open serial port {self.port}: {e}")

    def write_line(self, line: str):
        if self.ser is None:
            return
        try:
            with self.lock:
                self.ser.write(line.encode("ascii"))
        except Exception as e:
            print(f"[!] Serial write error: {e}")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
                print("[*] Serial port closed.")
            except Exception:
                pass
            self.ser = None


# =========================================================
# NMEA 共通ユーティリティ
# =========================================================

def nmea_checksum(sentence_body: str) -> str:
    cs = 0
    for ch in sentence_body:
        cs ^= ord(ch)
    return f"{cs:02X}"


def make_nmea(sentence_body: str, talker_prefix: str = "$") -> str:
    return f"{talker_prefix}{sentence_body}*{nmea_checksum(sentence_body)}\r\n"


# =========================================================
# 自船GPSセンテンス生成 (nmea_out.py ベース)
# =========================================================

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


def build_ownship_nmea_sentences(
    lat: float,
    lon: float,
    sog_knots: float = 0.0,
    cog_deg: float = 0.0,
    altitude_m: float = 50.0,
):
    now = datetime.datetime.utcnow()

    time_str = now.strftime("%H%M%S") + f".{int(now.microsecond / 10000):02d}"
    date_str = now.strftime("%d%m%y")

    lat_str, lat_ns = decimal_to_nmea_lat(lat)
    lon_str, lon_ew = decimal_to_nmea_lon(lon)

    gprmc = make_nmea(
        f"GPRMC,{time_str},A,{lat_str},{lat_ns},{lon_str},{lon_ew},{sog_knots:.1f},{cog_deg:.1f},{date_str},,,A"
    )

    gpgga = make_nmea(
        f"GPGGA,{time_str},{lat_str},{lat_ns},{lon_str},{lon_ew},1,08,0.9,{altitude_m:.1f},M,0.0,M,,"
    )

    gpgll = make_nmea(
        f"GPGLL,{lat_str},{lat_ns},{lon_str},{lon_ew},{time_str},A,A"
    )

    gpkmh = sog_knots * 1.852
    gpvtg = make_nmea(
        f"GPVTG,{cog_deg:.1f},T,,M,{sog_knots:.1f},N,{gpkmh:.1f},K,A"
    )

    gpgbs = make_nmea(
        f"GPGBS,{time_str},1.0,1.0,2.0,,,,,,"
    )

    return [gprmc, gpgga, gpgll, gpvtg, gpgbs]


# =========================================================
# AIS utility (ais_clock.py ベース)
# =========================================================

def wrap_ais_nmea(sentence_body: str) -> str:
    return f"!{sentence_body}*{nmea_checksum(sentence_body)}\r\n"


def twos_complement(value: int, bits: int) -> int:
    if value < 0:
        value = (1 << bits) + value
    return value


def int_to_bits(value: int, width: int) -> str:
    return format(value & ((1 << width) - 1), f"0{width}b")


def ais_char_to_sixbit(c: str) -> int:
    c = c.upper()
    table = "@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_ !\"#$%&'()*+,-./0123456789:;<=>?"
    idx = table.find(c)
    if idx < 0:
        idx = table.find(" ")
    return idx


def ais_string_to_bits(text: str, length_chars: int) -> str:
    text = (text[:length_chars]).ljust(length_chars)
    bits = ""
    for ch in text:
        bits += int_to_bits(ais_char_to_sixbit(ch), 6)
    return bits


def ais_sixbit_armoring(bitstr: str):
    fill_bits = (6 - (len(bitstr) % 6)) % 6
    bitstr += "0" * fill_bits

    payload = ""
    for i in range(0, len(bitstr), 6):
        val = int(bitstr[i:i+6], 2)
        ch = val + 48
        if ch > 87:
            ch += 8
        payload += chr(ch)
    return payload, fill_bits


def make_aivdm_from_bits(bitstr: str, channel="A"):
    payload, fill_bits = ais_sixbit_armoring(bitstr)
    sentence_body = f"AIVDM,1,1,,{channel},{payload},{fill_bits}"
    return wrap_ais_nmea(sentence_body)


# =========================================================
# AIS Message 1
# =========================================================

def encode_ais_position_report(
    mmsi: int,
    lat_deg: float,
    lon_deg: float,
    sog_kn: float = 0.0,
    cog_deg: float = 0.0,
    heading_deg: int = 511,
    nav_status: int = 0,
    timestamp_sec: int = None,
    pos_acc: int = 0,
):
    if timestamp_sec is None:
        timestamp_sec = dt.utcnow().second

    lon_ais = int(round(lon_deg * 60 * 10000))
    lat_ais = int(round(lat_deg * 60 * 10000))

    lon_ais = twos_complement(lon_ais, 28)
    lat_ais = twos_complement(lat_ais, 27)

    sog_ais = int(round(sog_kn * 10))
    if sog_ais > 1022:
        sog_ais = 1022

    cog_ais = int(round(cog_deg * 10)) % 3600
    if heading_deg < 0 or heading_deg > 359:
        heading_deg = 511

    rot_ais = 128

    bits = ""
    bits += int_to_bits(1, 6)
    bits += int_to_bits(0, 2)
    bits += int_to_bits(mmsi, 30)
    bits += int_to_bits(nav_status, 4)
    bits += int_to_bits(rot_ais, 8)
    bits += int_to_bits(sog_ais, 10)
    bits += int_to_bits(pos_acc, 1)
    bits += int_to_bits(lon_ais, 28)
    bits += int_to_bits(lat_ais, 27)
    bits += int_to_bits(cog_ais, 12)
    bits += int_to_bits(heading_deg, 9)
    bits += int_to_bits(timestamp_sec % 60, 6)
    bits += int_to_bits(0, 2)
    bits += int_to_bits(0, 3)
    bits += int_to_bits(0, 1)
    bits += int_to_bits(0, 19)

    return make_aivdm_from_bits(bits, "A")


# =========================================================
# AIS Message 24
# =========================================================

def encode_ais_msg24_part_a(mmsi: int, ship_name: str):
    bits = ""
    bits += int_to_bits(24, 6)
    bits += int_to_bits(0, 2)
    bits += int_to_bits(mmsi, 30)
    bits += int_to_bits(0, 2)
    bits += ais_string_to_bits(ship_name, 20)
    return make_aivdm_from_bits(bits, "A")


def encode_ais_msg24_part_b(
    mmsi: int,
    ship_type: int = 36,
    vendor_id: str = "CLK",
    callsign: str = "CLOCK",
    dim_bow: int = 1,
    dim_stern: int = 1,
    dim_port: int = 1,
    dim_starboard: int = 1,
):
    bits = ""
    bits += int_to_bits(24, 6)
    bits += int_to_bits(0, 2)
    bits += int_to_bits(mmsi, 30)
    bits += int_to_bits(1, 2)
    bits += int_to_bits(ship_type, 8)
    bits += ais_string_to_bits(vendor_id, 3)
    bits += ais_string_to_bits("", 4)
    bits += ais_string_to_bits(callsign, 7)
    bits += int_to_bits(dim_bow, 9)
    bits += int_to_bits(dim_stern, 9)
    bits += int_to_bits(dim_port, 6)
    bits += int_to_bits(dim_starboard, 6)
    bits += int_to_bits(0, 6)
    return make_aivdm_from_bits(bits, "A")


# =========================================================
# 位置計算
# =========================================================

def point_from_center_nm(center_lat, center_lon, radius_nm, bearing_deg):
    rad = math.radians(bearing_deg)
    dlat_deg = (radius_nm * math.cos(rad)) / 60.0

    cos_lat = math.cos(math.radians(center_lat))
    if abs(cos_lat) < 1e-9:
        cos_lat = 1e-9

    dlon_deg = (radius_nm * math.sin(rad)) / (60.0 * cos_lat)
    return center_lat + dlat_deg, center_lon + dlon_deg


def clock_angles(now):
    sec = now.second + now.microsecond / 1_000_000.0
    minute = now.minute + sec / 60.0
    hour = (now.hour % 12) + minute / 60.0

    sec_angle = sec * 6.0
    min_angle = minute * 6.0
    hour_angle = hour * 30.0
    return hour_angle, min_angle, sec_angle


def make_hand_ships(
    base_mmsi,
    prefix,
    count,
    max_radius_nm,
    angle_deg,
    inward=False,
    ship_type=36,
    sog_kn=0.1,
):
    ships = []
    for i in range(1, count + 1):
        r = max_radius_nm * i / count
        lat, lon = point_from_center_nm(CONFIG.center_lat, CONFIG.center_lon, r, angle_deg)

        if inward:
            course = (angle_deg + 180.0) % 360.0
        else:
            course = angle_deg % 360.0

        ships.append({
            "mmsi": base_mmsi + i,
            "name": f"{prefix}{i:02d}",
            "lat": lat,
            "lon": lon,
            "cog": course,
            "hdg": int(round(course)) % 360,
            "ship_type": ship_type,
            "sog_kn": sog_kn,
        })
    return ships


def make_hour_markers():
    ships = []
    for hour_index in range(12):
        angle_deg = hour_index * 30.0
        lat, lon = point_from_center_nm(
            CONFIG.center_lat,
            CONFIG.center_lon,
            CONFIG.marker_ring_radius_nm,
            angle_deg,
        )

        course = (angle_deg + 180.0) % 360.0

        ships.append({
            "mmsi": CONFIG.marker_base_mmsi + hour_index,
            "name": f"M{hour_index:02d}",
            "lat": lat,
            "lon": lon,
            "cog": course,
            "hdg": int(round(course)) % 360,
            "ship_type": CONFIG.ship_type_marker,
            "sog_kn": CONFIG.marker_sog_kn,
        })
    return ships


def generate_clock_targets():
    now = dt.now(CONFIG.clock_tz) if CONFIG.use_local_clock_time else dt.utcnow()
    hour_angle, min_angle, sec_angle = clock_angles(now)

    targets = [{
        "mmsi": CONFIG.center_mmsi,
        "name": "CENTER",
        "lat": CONFIG.center_lat,
        "lon": CONFIG.center_lon,
        "cog": 0.0,
        "hdg": 0,
        "ship_type": CONFIG.ship_type_center,
        "sog_kn": CONFIG.center_sog_kn,
    }]

    targets.extend(make_hour_markers())

    targets.extend(make_hand_ships(
        CONFIG.hour_base_mmsi,
        "HOUR",
        CONFIG.hour_hand_ships,
        CONFIG.hour_hand_length_nm,
        hour_angle,
        inward=True,
        ship_type=CONFIG.ship_type_hour,
        sog_kn=CONFIG.hour_sog_kn,
    ))

    targets.extend(make_hand_ships(
        CONFIG.minute_base_mmsi,
        "MIN",
        CONFIG.minute_hand_ships,
        CONFIG.minute_hand_length_nm,
        min_angle,
        inward=True,
        ship_type=CONFIG.ship_type_minute,
        sog_kn=CONFIG.minute_sog_kn,
    ))

    targets.extend(make_hand_ships(
        CONFIG.second_base_mmsi,
        "SEC",
        CONFIG.second_hand_ships,
        CONFIG.second_hand_length_nm,
        sec_angle,
        inward=False,
        ship_type=CONFIG.ship_type_second,
        sog_kn=CONFIG.second_sog_kn,
    ))

    return targets, now


# =========================================================
# 送信
# =========================================================

def broadcast_line(line: str):
    serial_output.write_line(line)

    if not CONFIG.enable_tcp:
        return

    dead_clients = []
    with tcp_clients_lock:
        for conn, addr in tcp_clients:
            try:
                conn.sendall(line.encode("ascii"))
            except Exception:
                dead_clients.append((conn, addr))

        for conn, addr in dead_clients:
            try:
                conn.close()
            except Exception:
                pass
            if (conn, addr) in tcp_clients:
                tcp_clients.remove((conn, addr))
            print(f"[-] Client disconnected: {addr}")


# =========================================================
# TCP server
# =========================================================

class ClientHandler(threading.Thread):
    def __init__(self, conn, addr):
        super().__init__(daemon=True)
        self.conn = conn
        self.addr = addr

    def run(self):
        print(f"[+] Client connected: {self.addr}")
        with tcp_clients_lock:
            tcp_clients.append((self.conn, self.addr))

        try:
            while not shutdown_event.is_set():
                try:
                    data = self.conn.recv(1024)
                    if not data:
                        break
                except socket.timeout:
                    continue
                except Exception:
                    break
        finally:
            with tcp_clients_lock:
                if (self.conn, self.addr) in tcp_clients:
                    tcp_clients.remove((self.conn, self.addr))
            try:
                self.conn.close()
            except Exception:
                pass
            print(f"[-] Client disconnected: {self.addr}")


class CombinedTxThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.last_static_sent = 0.0
        self.last_nmea_sent = 0.0

    def run(self):
        while not shutdown_event.is_set():
            targets, now = generate_clock_targets()
            current_time = time.time()

            # AIS static info (Message 24)
            if current_time - self.last_static_sent >= CONFIG.static_info_interval:
                for t in targets:
                    broadcast_line(encode_ais_msg24_part_a(t["mmsi"], t["name"]))
                    broadcast_line(encode_ais_msg24_part_b(
                        t["mmsi"],
                        ship_type=t["ship_type"],
                        vendor_id="CLK",
                        callsign=t["name"][:7],
                        dim_bow=1,
                        dim_stern=1,
                        dim_port=1,
                        dim_starboard=1,
                    ))
                self.last_static_sent = current_time

            # AIS dynamic info (Message 1)
            for t in targets:
                sentence = encode_ais_position_report(
                    mmsi=t["mmsi"],
                    lat_deg=t["lat"],
                    lon_deg=t["lon"],
                    sog_kn=t["sog_kn"],
                    cog_deg=t["cog"],
                    heading_deg=t["hdg"],
                    nav_status=0,
                    timestamp_sec=now.second,
                )
                broadcast_line(sentence)

            # Own ship GPS sentences
            if current_time - self.last_nmea_sent >= CONFIG.ownship_interval:
                ownship_sentences = build_ownship_nmea_sentences(
                    lat=CONFIG.ownship_lat,
                    lon=CONFIG.ownship_lon,
                    sog_knots=CONFIG.ownship_sog,
                    cog_deg=CONFIG.ownship_cog,
                    altitude_m=CONFIG.ownship_alt,
                )
                for s in ownship_sentences:
                    broadcast_line(s)
                self.last_nmea_sent = current_time

            shutdown_event.wait(CONFIG.update_interval)


# =========================================================
# 設定
# =========================================================

class Config:
    def __init__(self, args):
        # Serial
        self.serial_port = args.port
        self.serial_baudrate = args.baud
        self.serial_bytesize = serial.EIGHTBITS
        self.serial_parity = serial.PARITY_NONE
        self.serial_stopbits = serial.STOPBITS_ONE
        self.serial_timeout = 0

        # TCP
        self.enable_tcp = not args.no_tcp
        self.host = args.host
        self.tcp_port = args.tcp_port

        # Own ship NMEA
        self.ownship_lat = args.lat
        self.ownship_lon = args.lon
        self.ownship_sog = args.sog
        self.ownship_cog = args.cog
        self.ownship_alt = args.alt
        self.ownship_interval = args.ownship_interval

        # AIS Clock center
        self.center_lat = args.center_lat if args.center_lat is not None else args.lat
        self.center_lon = args.center_lon if args.center_lon is not None else args.lon

        # Timing
        self.update_interval = args.update_interval
        self.static_info_interval = args.static_interval

        # Clock time base
        self.use_local_clock_time = args.use_local_clock_time
        self.clock_tz = timezone(timedelta(hours=args.tz_offset_hours))

        # Geometry [NM]
        self.hour_hand_length_nm = args.hour_len
        self.minute_hand_length_nm = args.minute_len
        self.second_hand_length_nm = args.second_len
        self.marker_ring_radius_nm = args.marker_radius

        # Ship counts
        self.hour_hand_ships = args.hour_ships
        self.minute_hand_ships = args.minute_ships
        self.second_hand_ships = args.second_ships

        # MMSI
        self.center_mmsi = args.center_mmsi
        self.hour_base_mmsi = args.hour_base_mmsi
        self.minute_base_mmsi = args.minute_base_mmsi
        self.second_base_mmsi = args.second_base_mmsi
        self.marker_base_mmsi = args.marker_base_mmsi

        # Ship type
        self.ship_type_center = 37
        self.ship_type_hour = 36
        self.ship_type_minute = 52
        self.ship_type_second = 60
        self.ship_type_marker = 31

        # Speed
        self.hour_sog_kn = args.hour_sog
        self.minute_sog_kn = args.minute_sog
        self.second_sog_kn = args.second_sog
        self.center_sog_kn = 0.0
        self.marker_sog_kn = 0.0


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="Output both own-ship NMEA and AIS clock targets to one COM port."
    )

    # Serial
    parser.add_argument("--port", required=True, help="COM port name, e.g. COM12")
    parser.add_argument("--baud", type=int, default=38400, help="Baud rate (default: 38400)")

    # Own ship
    parser.add_argument("--lat", type=float, required=True, help="Own ship latitude in decimal degrees")
    parser.add_argument("--lon", type=float, required=True, help="Own ship longitude in decimal degrees")
    parser.add_argument("--sog", type=float, default=0.0, help="Own ship speed over ground in knots")
    parser.add_argument("--cog", type=float, default=0.0, help="Own ship course over ground in degrees")
    parser.add_argument("--alt", type=float, default=50.0, help="Own ship altitude in meters for GPGGA")
    parser.add_argument("--ownship-interval", type=float, default=1.0, help="Own ship NMEA send interval in seconds")

    # AIS clock center
    parser.add_argument("--center-lat", type=float, default=None, help="AIS clock center latitude (default: same as --lat)")
    parser.add_argument("--center-lon", type=float, default=None, help="AIS clock center longitude (default: same as --lon)")

    # Timing
    parser.add_argument("--update-interval", type=float, default=1.0, help="AIS update interval in seconds")
    parser.add_argument("--static-interval", type=float, default=30.0, help="AIS static info interval in seconds")

    # Time zone / clock base
    parser.add_argument("--use-local-clock-time", action="store_true", help="Use local timezone for clock hands")
    parser.add_argument("--tz-offset-hours", type=int, default=10, help="UTC offset hours when using local clock time")

    # Geometry
    parser.add_argument("--hour-len", type=float, default=4.0, help="Hour hand length [NM]")
    parser.add_argument("--minute-len", type=float, default=7.0, help="Minute hand length [NM]")
    parser.add_argument("--second-len", type=float, default=8.5, help="Second hand length [NM]")
    parser.add_argument("--marker-radius", type=float, default=9.8, help="Marker ring radius [NM]")

    # Ship counts
    parser.add_argument("--hour-ships", type=int, default=4, help="Number of hour hand ships")
    parser.add_argument("--minute-ships", type=int, default=7, help="Number of minute hand ships")
    parser.add_argument("--second-ships", type=int, default=8, help="Number of second hand ships")

    # MMSI
    parser.add_argument("--center-mmsi", type=int, default=999000001)
    parser.add_argument("--hour-base-mmsi", type=int, default=999001000)
    parser.add_argument("--minute-base-mmsi", type=int, default=999002000)
    parser.add_argument("--second-base-mmsi", type=int, default=999003000)
    parser.add_argument("--marker-base-mmsi", type=int, default=999004000)

    # Speeds
    parser.add_argument("--hour-sog", type=float, default=0.0)
    parser.add_argument("--minute-sog", type=float, default=0.1)
    parser.add_argument("--second-sog", type=float, default=0.1)

    # TCP output
    parser.add_argument("--host", default="0.0.0.0", help="TCP bind host")
    parser.add_argument("--tcp-port", type=int, default=10110, help="TCP bind port")
    parser.add_argument("--no-tcp", action="store_true", help="Disable TCP server")

    return parser


# =========================================================
# 起動
# =========================================================

def start_server():
    tx_thread = CombinedTxThread()
    tx_thread.start()

    if not CONFIG.enable_tcp:
        print("Serial-only mode. Press Ctrl+C to stop.")
        try:
            while not shutdown_event.is_set():
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n[!] Ctrl+C detected, shutting down...")
            shutdown_event.set()
        finally:
            tx_thread.join(timeout=2.0)
            serial_output.close()
            print("[*] Server stopped.")
        return

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((CONFIG.host, CONFIG.tcp_port))
        s.listen(5)
        s.settimeout(1.0)

        print(f"Combined AIS/NMEA TCP server listening on {CONFIG.host}:{CONFIG.tcp_port}")
        print(f"Serial output enabled on {CONFIG.serial_port}")
        print("Press Ctrl+C to stop.")

        try:
            while not shutdown_event.is_set():
                try:
                    conn, addr = s.accept()
                    conn.settimeout(1.0)
                except socket.timeout:
                    continue

                th = ClientHandler(conn, addr)
                th.start()
                client_threads.append(th)

        except KeyboardInterrupt:
            print("\n[!] Ctrl+C detected, shutting down...")
            shutdown_event.set()

        finally:
            shutdown_event.set()
            for th in client_threads:
                th.join(timeout=2.0)
            tx_thread.join(timeout=2.0)

            with tcp_clients_lock:
                for conn, _ in tcp_clients:
                    try:
                        conn.close()
                    except Exception:
                        pass
                tcp_clients.clear()

            serial_output.close()
            print("[*] Server stopped.")


def main():
    global CONFIG, serial_output

    parser = build_arg_parser()
    args = parser.parse_args()
    CONFIG = Config(args)

    serial_output = SerialOutput(
        port=CONFIG.serial_port,
        baudrate=CONFIG.serial_baudrate,
        bytesize=CONFIG.serial_bytesize,
        parity=CONFIG.serial_parity,
        stopbits=CONFIG.serial_stopbits,
        timeout=CONFIG.serial_timeout,
    )
    serial_output.open()

    if serial_output.ser is None:
        raise SystemExit(1)

    print("Own ship position:")
    print(f"  lat={CONFIG.ownship_lat}, lon={CONFIG.ownship_lon}, sog={CONFIG.ownship_sog}, cog={CONFIG.ownship_cog}")
    print("AIS clock center:")
    print(f"  lat={CONFIG.center_lat}, lon={CONFIG.center_lon}")

    start_server()


if __name__ == "__main__":
    main()

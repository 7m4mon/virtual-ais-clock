# =========================================================
# virtual-ais-clock
#
# Generate virtual AIS targets that form an analog clock and
# output them as NMEA 0183 AIS sentences.
#
# This program DOES NOT transmit any radio signal.
# It only creates AIS-like text sentences on a PC and sends them
# to:
#   1) TCP clients (for example OpenCPN)
#   2) an optional serial COM port
#
# Main features:
# - Uses Null Island (0.0, 0.0) as the clock center
# - Creates virtual ships for:
#     * center marker
#     * hour hand
#     * minute hand
#     * second hand
#     * 12 hour markers around the dial
# - Sends AIS position reports (Message 1)
# - Sends AIS static data reports (Message 24 Part A / Part B)
# - Supports both TCP and serial output at the same time
# - Can be stopped cleanly with Ctrl+C
#
# Typical use case:
# OpenCPN connects to this program as a TCP client and displays
# the generated virtual AIS targets as if they were real vessels.
# This makes it possible to draw an analog clock on the chart.
#
# Notes:
# - This is a software visualization / experiment tool.
# - It is intended for safe offline testing and display purposes.
# - It is NOT intended for navigation or real AIS transmission.
# =========================================================

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import socket
import threading
import time
from datetime import datetime, timezone, timedelta

import serial

# =========================================================
# 設定
# =========================================================

HOST = "0.0.0.0"
PORT = 10110

# COMポート出力
ENABLE_SERIAL_OUTPUT = True
SERIAL_PORT = "COM12"       # 例: COM5
SERIAL_BAUDRATE = 38400    # NMEA/AIS用途なら 38400 が無難
SERIAL_BYTESIZE = serial.EIGHTBITS
SERIAL_PARITY = serial.PARITY_NONE
SERIAL_STOPBITS = serial.STOPBITS_ONE
SERIAL_TIMEOUT = 0

# Null島
CENTER_LAT = 0.0
CENTER_LON = 0.0

UPDATE_INTERVAL = 1.0
STATIC_INFO_INTERVAL = 30.0

USE_MELBOURNE_TIME = True
MELBOURNE_TZ = timezone(timedelta(hours=11))  # 簡易固定

# 針の長さ [NM]
HOUR_HAND_LENGTH_NM   = 4.0
MINUTE_HAND_LENGTH_NM = 7.0
SECOND_HAND_LENGTH_NM = 8.5

# マーカー半径 [NM]
MARKER_RING_RADIUS_NM = 9.8

# 船数
HOUR_HAND_SHIPS   = 4
MINUTE_HAND_SHIPS = 7
SECOND_HAND_SHIPS = 8

# MMSI
CENTER_MMSI       = 999000001
HOUR_BASE_MMSI    = 999001000
MINUTE_BASE_MMSI  = 999002000
SECOND_BASE_MMSI  = 999003000
MARKER_BASE_MMSI  = 999004000

# ship type
SHIP_TYPE_CENTER = 37
SHIP_TYPE_HOUR   = 36
SHIP_TYPE_MINUTE = 52
SHIP_TYPE_SECOND = 60
SHIP_TYPE_MARKER = 31

# 速度設定
HOUR_SOG_KN   = 0.0
MINUTE_SOG_KN = 0.1
SECOND_SOG_KN = 0.1
CENTER_SOG_KN = 0.0
MARKER_SOG_KN = 0.0

shutdown_event = threading.Event()
client_threads = []
tcp_clients = []
tcp_clients_lock = threading.Lock()

# =========================================================
# 出力先管理
# =========================================================

class SerialOutput:
    def __init__(self):
        self.ser = None
        self.lock = threading.Lock()

    def open(self):
        if not ENABLE_SERIAL_OUTPUT:
            return

        try:
            self.ser = serial.Serial(
                port=SERIAL_PORT,
                baudrate=SERIAL_BAUDRATE,
                bytesize=SERIAL_BYTESIZE,
                parity=SERIAL_PARITY,
                stopbits=SERIAL_STOPBITS,
                timeout=SERIAL_TIMEOUT,
            )
            print(f"[*] Serial output opened: {SERIAL_PORT} @ {SERIAL_BAUDRATE} bps")
        except Exception as e:
            self.ser = None
            print(f"[!] Failed to open serial port {SERIAL_PORT}: {e}")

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

serial_output = SerialOutput()

# =========================================================
# NMEA / AIS utility
# =========================================================

def nmea_checksum(sentence_body: str) -> str:
    csum = 0
    for ch in sentence_body:
        csum ^= ord(ch)
    return f"{csum:02X}"

def wrap_nmea(sentence_body: str) -> str:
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
    return wrap_nmea(sentence_body)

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
        timestamp_sec = datetime.utcnow().second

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
        lat, lon = point_from_center_nm(CENTER_LAT, CENTER_LON, r, angle_deg)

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
            CENTER_LAT,
            CENTER_LON,
            MARKER_RING_RADIUS_NM,
            angle_deg
        )

        course = (angle_deg + 180.0) % 360.0

        ships.append({
            "mmsi": MARKER_BASE_MMSI + hour_index,
            "name": f"M{hour_index:02d}",
            "lat": lat,
            "lon": lon,
            "cog": course,
            "hdg": int(round(course)) % 360,
            "ship_type": SHIP_TYPE_MARKER,
            "sog_kn": MARKER_SOG_KN,
        })
    return ships

def generate_clock_targets():
    now = datetime.now(MELBOURNE_TZ) if USE_MELBOURNE_TIME else datetime.utcnow()
    hour_angle, min_angle, sec_angle = clock_angles(now)

    targets = [{
        "mmsi": CENTER_MMSI,
        "name": "CENTER",
        "lat": CENTER_LAT,
        "lon": CENTER_LON,
        "cog": 0.0,
        "hdg": 0,
        "ship_type": SHIP_TYPE_CENTER,
        "sog_kn": CENTER_SOG_KN,
    }]

    targets.extend(make_hour_markers())

    targets.extend(make_hand_ships(
        HOUR_BASE_MMSI,
        "HOUR",
        HOUR_HAND_SHIPS,
        HOUR_HAND_LENGTH_NM,
        hour_angle,
        inward=True,
        ship_type=SHIP_TYPE_HOUR,
        sog_kn=HOUR_SOG_KN,
    ))

    targets.extend(make_hand_ships(
        MINUTE_BASE_MMSI,
        "MIN",
        MINUTE_HAND_SHIPS,
        MINUTE_HAND_LENGTH_NM,
        min_angle,
        inward=True,
        ship_type=SHIP_TYPE_MINUTE,
        sog_kn=MINUTE_SOG_KN,
    ))

    targets.extend(make_hand_ships(
        SECOND_BASE_MMSI,
        "SEC",
        SECOND_HAND_SHIPS,
        SECOND_HAND_LENGTH_NM,
        sec_angle,
        inward=False,
        ship_type=SHIP_TYPE_SECOND,
        sog_kn=SECOND_SOG_KN,
    ))

    return targets, now

# =========================================================
# 送信
# =========================================================

def broadcast_line(line: str):
    # COMへ出力
    serial_output.write_line(line)

    # TCPクライアント全員へ出力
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

class AISTxThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.last_static_sent = 0.0

    def run(self):
        while not shutdown_event.is_set():
            targets, now = generate_clock_targets()

            current_time = time.time()
            if current_time - self.last_static_sent >= STATIC_INFO_INTERVAL:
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

            shutdown_event.wait(UPDATE_INTERVAL)

def start_server():
    serial_output.open()

    tx_thread = AISTxThread()
    tx_thread.start()

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((HOST, PORT))
        s.listen(5)
        s.settimeout(1.0)

        print(f"AIS TCP server listening on {HOST}:{PORT}")
        if ENABLE_SERIAL_OUTPUT:
            print(f"Serial output enabled on {SERIAL_PORT}")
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

if __name__ == "__main__":
    start_server()
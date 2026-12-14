"""SparkFun Optical Tracking Odometry Sensor (OTOS, PAA5160E1 + LSM6DSO) — registry a UDP formát.

Registry (I2C adresa 0x17, little-endian int16; ověřeno proti knihovně SparkFun Qwiic_OTOS_Py):
  0x00 product id (0x5F), 0x01 HW, 0x02 FW verze
  0x04 / 0x05 lineární / úhlový skalár (int8, měřítko 1 + 0,001·n)
  0x06 kalibrace IMU (zapsat počet vzorků ≤ 255, à 2,4 ms; odpočítává k 0; senzor musí stát)
  0x07 reset (bit 0 = vynulovat polohu)
  0x0E signal process (bit0 LUT, bit1 akcelerometr, bit2 rotace, bit3 variance)
  0x1F status (bit0 náklon, bit1 optické sledování, bit6 chyba PAA, bit7 chyba LSM)
  0x20 poloha x, y, h | 0x26 rychlost x, y, ω | 0x2C zrychlení x, y, α          (po 3× int16)
  0x32 σ polohy       | 0x38 σ rychlosti      | 0x3E σ zrychlení                (po 3× int16)
Poloha, rychlost a zrychlení jsou v rámci senzoru při posledním resetu („field“); v rámci senzoru
(body) = otočení o −heading. σ jsou statistické veličiny filtru OTOS (podle SparkFun ne skutečná chyba).

UDP paket (little-endian), broadcast z otos_forwarder.py:
  v1 (37 B): magic b'OTOS' | ver u8 | status u8 | seq u32 | t_mono_ns u64 | 9× int16 (poloha,
             rychlost, zrychlení) | i2c_errors u8
  v2 (56 B): jako v1 + 9× int16 σ (poloha, rychlost, zrychlení) za hodnotami | i2c_errors u8 |
             resets u8 (čítač resetů polohy / kalibrací od startu forwarderu, mod 256)
t_mono_ns = CLOCK_MONOTONIC RPi těsně před čtením registrů (na HW čas TAPu ho mapuje tap_capture.py).
"""
import math
import struct

ADDR = 0x17
PRODUCT_ID = 0x5F
REG_PRODUCT, REG_SCALAR_LIN, REG_SCALAR_ANG, REG_IMU_CALIB, REG_RESET = 0x00, 0x04, 0x05, 0x06, 0x07
REG_SIGNAL, REG_STATUS, REG_POS, REG_POS_STD = 0x0E, 0x1F, 0x20, 0x32

INT16_TO_M = 10.0 / 32768                    # ±10 m
INT16_TO_RAD = math.pi / 32768               # ±180°
INT16_TO_MPS = 5.0 / 32768                   # ±5 m/s
INT16_TO_RPS = math.radians(2000.0) / 32768  # ±2000 °/s
INT16_TO_MPSS = 16 * 9.80665 / 32768         # ±16 g
INT16_TO_RPSS = math.pi * 1000.0 / 32768
SCALES = (INT16_TO_M, INT16_TO_M, INT16_TO_RAD, INT16_TO_MPS, INT16_TO_MPS, INT16_TO_RPS,
          INT16_TO_MPSS, INT16_TO_MPSS, INT16_TO_RPSS)

MAGIC = b'OTOS'
VERSION = 2
PACKET_V1 = struct.Struct('<4sBBIQ9hB')
PACKET_V2 = struct.Struct('<4sBBIQ9h9hBB')
STATUS_BITS = {0: 'náklon', 1: 'optické sledování', 6: 'chyba PAA', 7: 'chyba LSM'}
NAMES = ('x', 'y', 'h', 'vx', 'vy', 'w', 'ax', 'ay', 'alpha')


def pack(status, seq, t_mono_ns, raw9, std9, i2c_errors, resets):
    return PACKET_V2.pack(MAGIC, VERSION, status, seq & 0xFFFFFFFF, t_mono_ns, *raw9, *std9,
                          min(i2c_errors, 255), resets & 0xFF)


def unpack(payload):
    """Paket v1 / v2 → dict v SI (None, není-li to OTOS paket).

    Rámec field: x, y, h, vx, vy, w, ax, ay, alpha; rámec senzoru (body): vx_b, vy_b, ax_b, ay_b.
    v2 navíc σ ('s_' + název, ve field rámci) a resets; u v1 jsou σ NaN a resets None."""
    if len(payload) < PACKET_V1.size or payload[:4] != MAGIC:
        return None
    ver = payload[4]
    if ver >= 2 and len(payload) >= PACKET_V2.size:
        _, ver, status, seq, t_ns, *r = PACKET_V2.unpack_from(payload)
        raw, std, err, resets = r[:9], r[9:18], r[18], r[19]
    else:
        _, ver, status, seq, t_ns, *r = PACKET_V1.unpack_from(payload)
        raw, std, err, resets = r[:9], None, r[9], None
    d = {'ver': ver, 'seq': seq, 't': t_ns * 1e-9, 't_ns': t_ns, 'status': status, 'i2c_errors': err,
         'resets': resets, 'raw': raw}
    for k, v, s in zip(NAMES, raw, SCALES):
        d[k] = v * s
    for k, v, s in zip(NAMES, std or (None,) * 9, SCALES):
        d['s_' + k] = v * s if v is not None else float('nan')
    c, s = math.cos(d['h']), math.sin(d['h'])
    d['vx_b'], d['vy_b'] = c * d['vx'] + s * d['vy'], -s * d['vx'] + c * d['vy']
    d['ax_b'], d['ay_b'] = c * d['ax'] + s * d['ay'], -s * d['ax'] + c * d['ay']
    return d


def status_text(status):
    flags = [name for bit, name in STATUS_BITS.items() if status >> bit & 1]
    return ', '.join(flags) if flags else 'OK'

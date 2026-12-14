"""Čte SparkFun OTOS (PAA5160E1) po I2C na RPi a posílá ho po UDP (formát v otos_protocol.py, v2).

    python3 otos_forwarder.py [--udp-target 192.168.20.255:12347] [--rate 100] [--calib auto|always|never]

Logování přes síťový TAP: systemd služba otos-forward (../scripts/setup_otos_service.sh) ho spouští
po startu RPi s --quiet; broadcast zachytí TAP s HW časem a rozparsuje velocity_stack/scripts/
tap_capture.py (typ zařízení "otos").

Start: kontrola ID (opakuje se, než senzor naběhne), skaláry, kalibrace IMU, vynulování polohy.
Kalibrace IMU (~0,6 s, senzor musí stát) se v režimu auto dělá jen při prvním startu po bootu RPi
(značka /dev/shm/otos_calibrated s boot_id): restart služby během jízdy tak kalibraci nezkazí,
OTOS si ji drží, dokud je napájený. Pak periodicky čte status (0x1F), polohu + rychlost +
zrychlení (18 B od 0x20) a jejich σ (18 B od 0x32).
Na UDP portu --cmd-port (výchozí 12348) přijímá příkazy b'reset' (vynulovat polohu) a b'calib'
(znovu kalibrovat IMU + reset) — posílá je otos_view.py; každý zvýší čítač resets v paketu.
"""
import argparse
import socket
import struct
import sys
import time

import smbus

import otos_protocol as P

CALIB_MARK = '/dev/shm/otos_calibrated'


def boot_id():
    try:
        with open('/proc/sys/kernel/random/boot_id') as f:
            return f.read().strip()
    except OSError:
        return ''


def calibrated_this_boot():
    try:
        with open(CALIB_MARK) as f:
            return f.read().strip() == boot_id()
    except OSError:
        return False


def calibrate(bus, samples, log):
    """Kalibrace IMU (senzor musí stát) + reset polohy; True, když senzor kalibraci dokončil."""
    bus.write_byte_data(P.ADDR, P.REG_IMU_CALIB, samples)
    time.sleep(0.003)
    done = False
    for _ in range(samples + 100):                    # 2,4 ms na vzorek, kontrola po 3 ms
        if bus.read_byte_data(P.ADDR, P.REG_IMU_CALIB) == 0:
            done = True
            break
        time.sleep(0.003)
    bus.write_byte_data(P.ADDR, P.REG_RESET, 0x01)
    log(f'IMU kalibrace ({samples} vzorků) {"hotová" if done else "NEDOKONČENA"}, reset polohy')
    if done:
        try:
            with open(CALIB_MARK, 'w') as f:
                f.write(boot_id())
        except OSError:
            pass
    return done


def open_sensor(bus_no, log, attempts=20):
    """Otevře I2C a ověří product id; opakuje (senzor po zapnutí chvíli neodpovídá)."""
    last = None
    for _ in range(attempts):
        try:
            bus = smbus.SMBus(bus_no)
            pid = bus.read_byte_data(P.ADDR, P.REG_PRODUCT)
            if pid == P.PRODUCT_ID:
                return bus
            last = f'product id 0x{pid:02x}'
        except OSError as e:
            last = str(e)
        time.sleep(0.5)
    log(f'na I2C-{bus_no} 0x{P.ADDR:02x} není OTOS ({last})')
    sys.exit(1)                                       # systemd službu spustí znovu


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--udp-target', default='192.168.20.255:12347')
    ap.add_argument('--cmd-port', type=int, default=12348)
    ap.add_argument('--rate', type=float, default=100.0, help='čtení za sekundu')
    ap.add_argument('--calib', choices=('auto', 'always', 'never'), default='auto',
                    help='kalibrace IMU při startu: auto = jen poprvé po bootu RPi')
    ap.add_argument('--calib-samples', type=int, default=255)
    ap.add_argument('--linear-scalar', type=int, default=0, help='int8: měřítko 1 + 0,001·n')
    ap.add_argument('--angular-scalar', type=int, default=0)
    ap.add_argument('--quiet', action='store_true', help='jen start a události (systemd)')
    a = ap.parse_args()

    def log(msg):
        print(msg, flush=True)

    bus = open_sensor(a.bus, log)
    hw, fw = bus.read_byte_data(P.ADDR, 0x01), bus.read_byte_data(P.ADDR, 0x02)
    log(f'OTOS hw 0x{hw:02x} fw 0x{fw:02x}')
    bus.write_i2c_block_data(P.ADDR, P.REG_SCALAR_LIN, list(struct.pack('bb', a.linear_scalar, a.angular_scalar)))
    resets = 0
    if a.calib == 'always' or (a.calib == 'auto' and not calibrated_this_boot()):
        calibrate(bus, a.calib_samples, log)
        resets += 1
    else:
        why = '--calib never' if a.calib == 'never' else 'už proběhla po tomto bootu'
        log(f'kalibrace IMU přeskočena ({why}), poloha se nenuluje')

    ip, port = a.udp_target.rsplit(':', 1)
    dest = (ip, int(port))
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    out.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd.bind(('', a.cmd_port))
    cmd.setblocking(False)

    period, nxt = 1.0 / a.rate, time.monotonic()
    seq = errors = sent = send_errors = 0
    pkt = None
    t_print = time.monotonic()
    log(f'posílám -> {ip}:{port}, {a.rate:g} Hz; příkazy na :{a.cmd_port}')
    while True:
        try:
            c, src = cmd.recvfrom(64)
            if c.strip() == b'reset':
                bus.write_byte_data(P.ADDR, P.REG_RESET, 0x01)
                resets += 1
                log(f'reset polohy ({src[0]})')
            elif c.strip() == b'calib':
                calibrate(bus, a.calib_samples, log)
                resets += 1
                nxt = time.monotonic()
        except BlockingIOError:
            pass
        except OSError as e:
            errors += 1
            log(f'příkaz selhal: {e}')
        try:
            t_ns = time.monotonic_ns()
            status = bus.read_byte_data(P.ADDR, P.REG_STATUS)
            raw = struct.unpack('<9h', bytes(bus.read_i2c_block_data(P.ADDR, P.REG_POS, 18)))
            std = struct.unpack('<9h', bytes(bus.read_i2c_block_data(P.ADDR, P.REG_POS_STD, 18)))
        except OSError:
            errors += 1
            if errors in (1, 10, 100) or errors % 1000 == 0:
                log(f'I2C chyba #{errors}')
        else:
            pkt = P.pack(status, seq, t_ns, raw, std, errors, resets)
            try:
                out.sendto(pkt, dest)
                sent += 1
            except OSError as e:                          # bez linky / routy — čtení běží dál
                send_errors += 1
                if send_errors in (1, 100) or send_errors % 10000 == 0:
                    log(f'UDP chyba #{send_errors}: {e}')
            seq += 1
        if not a.quiet and pkt and time.monotonic() - t_print > 2.0:
            d = P.unpack(pkt)
            log(f'{sent} paketů, I2C chyb {errors} | x {d["x"]:+.3f} y {d["y"]:+.3f} m h {d["h"] * 57.3:+.1f}° | '
                f'v {d["vx_b"]:+.3f} {d["vy_b"]:+.3f} m/s (σ {d["s_vx"]:.3f}) ω {d["w"]:+.3f} | '
                f'{P.status_text(d["status"])}')
            t_print = time.monotonic()
        nxt += period
        dt = nxt - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        else:
            nxt = time.monotonic()


if __name__ == '__main__':
    main()

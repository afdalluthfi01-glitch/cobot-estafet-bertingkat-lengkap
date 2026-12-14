"""
Estafet_bertingkat_lengkap.py
=============================
Controller Tugas 4 (Case Lengkap / Showcase Final):
Cobot Estafet Niryo Ned BERTINGKAT 2 LEVEL + Zona Taruh Kiri B +
Standby Sambut Lurus + Deteksi Kegagalan (`GAGAL`) ke Zona Kiri Robot A!

Alur 3 Tongkat:
  - BATON1 (Merah)  : Estafet NORMAL dari Zona Hijau bawah -> serah 22 cm ->
                      Zona Taruh Biru (Sebelah Kiri Robot B, podium atas z = 0.16 m).
  - BATON2 (Kuning) : UJI DETEKSI KEGAGALAN (`SIMULASI_GAGAL_BATON = 'BATON2'`)!
                      Robot B sengaja meleset -75 mm -> `cek_genggam_berhasil()` mendeteksi
                      gagal -> Robot B mundur ke standby sambut & kirim `GAGAL:BATON2` ->
                      Robot A TIDAK MELEPAS tongkat! Robot A mengayun 90 deg ke kiri dirinya
                      sendiri dan meletakkan BATON2 dengan aman di ZONA GAGAL (merah marun,
                      sebelah kiri Robot A di (-0.26, 0.00, 0.015)), lalu kirim `KEMBALI:BATON2`.
  - BATON3 (Ungu)   : Pemulihan NORMAL! Estafet sukses sampai Zona Taruh Biru kiri atas.
"""

import math
import os
import sys
from controller import Supervisor
import ik_solver as nk


# =============================================================================
# PARAMETER UTAMA
# =============================================================================

PERAN = sys.argv[1] if len(sys.argv) > 1 else 'A'
LAWAN = 'B' if PERAN == 'A' else 'A'
TONGKAT = ('BATON1', 'BATON2', 'BATON3')

# Uji deteksi kegagalan pada tongkat ke-2 (kuning); ubah ke '' jika ingin semua normal
SIMULASI_GAGAL_BATON = os.environ.get('T4_SIMULASI_GAGAL', 'BATON2')
INJEKSI_MELESET_X = -0.075       # geser -75 mm (sisi kanan B, bebas senggolan)
AMBANG_GALAT_GENGGAM_MM = 22.0   # batas maks jarak 3D TCP B ke titik genggam ideal tongkat

RADIUS = 0.015
GRASP_DZ = 0.005
OFFSET = 0.04

Z_SERAH = 0.22
SAFE_DZ = 0.13
LIFT_DZ = 0.10
STEP_LEN = 0.01

JOINT_SPEED = 1.2
GRIPPER_INIT_SPEED = 0.5
GRIPPER_SPEED = 0.015
GRIP_OPEN, GRIP_CLOSE = 0.01, 0.0
HOME_Q = [0.0] * 6
READY_LOCAL = (0.17, 0.12, 0.22)
MAKS_TUNGGU = 5000

YAW_DEPAN = 0.0
YAW_BELAKANG = math.pi
YAW_KIRI = math.pi / 2.0

SERAH_XY = (0.0, 0.28)

# Zona taruh normal (podium atas, sebelah KIRI Robot B: +x dunia)
PLACE_XY = {
    'BATON1': (0.26, 0.48),
    'BATON2': (0.26, 0.56),
    'BATON3': (0.26, 0.64),
}

# Zona gagal / reject (lantai bawah, sebelah KIRI Robot A: -x dunia)
GAGAL_XY = (-0.26, 0.00)

AUTO_QUIT = os.environ.get('WEBOTS_AUTO_QUIT') == '1'


# =============================================================================
# INISIALISASI WEBOTS
# =============================================================================

robot = Supervisor()
STEP_MS = int(robot.getBasicTimeStep())

SELF_NODE = robot.getSelf()
if SELF_NODE is None:
    raise RuntimeError("[%s] `supervisor TRUE` wajib diaktifkan pada node Ned." % PERAN)

NODE_LAWAN = robot.getFromDef('NED_' + LAWAN)
if NODE_LAWAN is None:
    raise RuntimeError("[%s] Node DEF NED_%s tidak ditemukan." % (PERAN, LAWAN))

BASE_POS = SELF_NODE.getPosition()
BASE_ROT = SELF_NODE.getOrientation()
Z_LANTAI = BASE_POS[2]

MOTORS, SENSORS = [], []
for _i in range(1, 7):
    _m = robot.getDevice('joint_%d' % _i)
    _m.setVelocity(min(JOINT_SPEED, _m.getMaxVelocity()))
    MOTORS.append(_m)
    _s = robot.getDevice('joint_%d_sensor' % _i)
    _s.enable(STEP_MS)
    SENSORS.append(_s)

GRIP_L = robot.getDevice('gripper::left')
GRIP_R = robot.getDevice('gripper::right')


def set_gripper_speed(v):
    for g in (GRIP_L, GRIP_R):
        if g is not None:
            g.setVelocity(min(float(v), g.getMaxVelocity()))


set_gripper_speed(GRIPPER_INIT_SPEED)

z_serah_min = [999.0]
ringkasan_hasil = []    # [(nama, status_protokol, err_tcp_mm, zona_tujuan)]


# =============================================================================
# TRANSFORMASI 3D, ORIENTASI & IK 6-DOF
# =============================================================================

def ke_lokal(p):
    d = [p[i] - BASE_POS[i] for i in range(3)]
    return tuple(sum(BASE_ROT[j * 3 + i] * d[j] for j in range(3)) for i in range(3))


def ke_dunia(p):
    return tuple(
        sum(BASE_ROT[i * 3 + j] * p[j] for j in range(3)) + BASE_POS[i]
        for i in range(3)
    )


def tool_rotation(yaw=0.0):
    z = (math.cos(yaw), math.sin(yaw), 0.0)
    y = (0.0, 0.0, 1.0)
    x = nk.cross(y, z)
    cols = (x, y, z)
    return tuple(tuple(cols[c][r] for c in range(3)) for r in range(3))


def titik_genggam(pusat, yaw):
    xg = (-math.sin(yaw), math.cos(yaw), 0.0)
    xw = [sum(BASE_ROT[i * 3 + j] * xg[j] for j in range(3)) for i in range(3)]
    return (pusat[0] - OFFSET * xw[0], pusat[1] - OFFSET * xw[1])


def seed_awal(titik_lokal, yaw):
    q1 = -math.atan2(titik_lokal[0], titik_lokal[1])
    q6 = math.atan2(math.sin(q1 - yaw), math.cos(q1 - yaw))
    return [
        [q1, 0.6, 0.8, 0.0, -0.4, q6],
        [q1, 0.2, 0.6, 0.0, -0.7, q6],
        [q1, -0.2, 0.4, 0.0, -0.9, q6],
        [q1, 0.0, 0.0, 0.0, 0.0, q6],
    ]


def ik_ke(pos, q_seed, yaw):
    rot = tool_rotation(yaw)
    terbaik = None
    for seed in [q_seed] + seed_awal(pos, yaw) + [HOME_Q]:
        hasil = nk.solve_ik(pos, rot, seed)
        if terbaik is None or hasil['pos_err'] < terbaik['pos_err']:
            terbaik = hasil
        if hasil['success']:
            break
    return terbaik


# =============================================================================
# AKTUATOR, LINTASAN & PROTOKOL KOORDINASI
# =============================================================================

def sudut_aktual():
    return [s.getValue() for s in SENSORS]


def kirim_sudut(q, toleransi=0.005, maks_step=120):
    for m, val in zip(MOTORS, q):
        m.setPosition(float(val))
    for _ in range(maks_step):
        if robot.step(STEP_MS) == -1:
            return False
        aktual = sudut_aktual()
        if max(abs(a - b) for a, b in zip(aktual, q)) <= toleransi:
            return True
    return True


def gripper(pos, langkah=45):
    if GRIP_L is not None:
        GRIP_L.setPosition(float(pos))
    if GRIP_R is not None:
        GRIP_R.setPosition(float(pos))
    for _ in range(langkah):
        if robot.step(STEP_MS) == -1:
            return False
    return True


def posisi_tongkat(nama):
    node = robot.getFromDef(nama)
    if node is None:
        raise RuntimeError("[%s] Node DEF %s tidak ditemukan!" % (PERAN, nama))
    return node.getPosition()


def gerak_lurus(tujuan_dunia, yaw):
    tujuan = ke_lokal(tujuan_dunia)
    q = sudut_aktual()
    awal, _ = nk.fk(q)
    jarak = nk.norm(nk.sub(tujuan, awal))
    n = max(1, int(math.ceil(jarak / STEP_LEN)))
    for i in range(1, n + 1):
        f = i / n
        titik = tuple(a + f * (b - a) for a, b in zip(awal, tujuan))
        hasil = ik_ke(titik, q, yaw)
        if not hasil['success']:
            print('[%s] IK lurus GAGAL di titik lokal' % PERAN, [round(c, 3) for c in titik],
                  '| galat %.1f mm' % (hasil['pos_err'] * 1000), flush=True)
            return False
        q = hasil['angles']
        tol_step = 0.001 if i == n else 0.005
        if not kirim_sudut(q, toleransi=tol_step):
            return False
    return True


def ayun_ke(tujuan_dunia, yaw):
    tujuan = ke_lokal(tujuan_dunia)
    q = sudut_aktual()
    hasil = ik_ke(tujuan, q, yaw)
    if not hasil['success']:
        print('[%s] IK ayun_ke GAGAL di titik lokal' % PERAN, [round(c, 3) for c in tujuan],
              '| galat %.1f mm' % (hasil['pos_err'] * 1000), flush=True)
        return False
    return kirim_sudut(hasil['angles'], toleransi=0.005, maks_step=300)


def ayun_busur(tujuan_dunia, yaw_awal, yaw_akhir, langkah_sudut=0.06):
    tujuan = ke_lokal(tujuan_dunia)
    q = sudut_aktual()
    awal, _ = nk.fk(q)
    phi0, phi1 = math.atan2(awal[0], awal[1]), math.atan2(tujuan[0], tujuan[1])
    r0, r1 = math.hypot(awal[0], awal[1]), math.hypot(tujuan[0], tujuan[1])
    n = max(1, int(math.ceil(abs(phi1 - phi0) / langkah_sudut)))
    for i in range(1, n + 1):
        f = i / n
        phi, r = phi0 + f * (phi1 - phi0), r0 + f * (r1 - r0)
        titik = (r * math.sin(phi), r * math.cos(phi), awal[2] + f * (tujuan[2] - awal[2]))
        hasil = ik_ke(titik, q, yaw_awal + f * (yaw_akhir - yaw_awal))
        if not hasil['success']:
            print('[%s] IK busur GAGAL di titik lokal' % PERAN, [round(c, 3) for c in titik],
                  '| galat %.1f mm' % (hasil['pos_err'] * 1000), flush=True)
            return False
        q = hasil['angles']
        tol_step = 0.001 if i == n else 0.02
        max_s = 120 if i == n else 40
        if not kirim_sudut(q, toleransi=tol_step, maks_step=max_s):
            return False
    return True


def ke_siap():
    return ayun_ke(ke_dunia(READY_LOCAL), YAW_DEPAN)


def ke_standby_sambut():
    """Pose standby Robot B: lurus menghadap depan (q1=0, yaw=0) di (0.0, 0.38, 0.36) m."""
    return ayun_ke((0.0, 0.38, Z_SERAH + 0.14), YAW_DEPAN)


def kirim_pesan(teks):
    robot.setCustomData(teks)
    print('[%s] kirim   -> %s' % (PERAN, teks), flush=True)


def baca_pesan():
    return NODE_LAWAN.getField('customData').getSFString()


def tunggu_pesan(teks):
    print('[%s] menunggu <- %s' % (PERAN, teks), flush=True)
    for _ in range(MAKS_TUNGGU):
        if baca_pesan() == teks:
            return True
        if robot.step(STEP_MS) == -1:
            return False
    print('[%s] TIMEOUT menunggu %s' % (PERAN, teks), flush=True)
    return False


def tunggu_salah_satu(daftar_pesan):
    print('[%s] menunggu <- %s' % (PERAN, ' ATAU '.join(daftar_pesan)), flush=True)
    for _ in range(MAKS_TUNGGU):
        pesan = baca_pesan()
        if pesan in daftar_pesan:
            return pesan
        if robot.step(STEP_MS) == -1:
            return None
    print('[%s] TIMEOUT menunggu %s' % (PERAN, daftar_pesan), flush=True)
    return None


def cek_genggam_berhasil(nama):
    """Verifikasi apakah Ned B benar-benar menggenggam ujung tongkat `nama`."""
    tcp_dunia = ke_dunia(nk.fk(sudut_aktual())[0])
    cx, cy, cz = posisi_tongkat(nama)
    tx_ideal, ty_ideal = titik_genggam((cx, cy), YAW_DEPAN)
    ideal_dunia = (tx_ideal, ty_ideal, cz + GRASP_DZ)
    err_mm = nk.norm(nk.sub(tcp_dunia, ideal_dunia)) * 1000.0
    ok = (err_mm <= AMBANG_GALAT_GENGGAM_MM) and (cz >= Z_SERAH - 0.04)
    return ok, err_mm, cz


# =============================================================================
# PERAN NED A (BAWAH + ZONA GAGAL KIRI A) & NED B (ATAS + PLACE KIRI B)
# =============================================================================

def peran_a():
    """Ned A: ambil di bawah -> angkat 22 cm -> serah. Jika GAGAL -> taruh di ZONA GAGAL (kiri A)."""
    perlu_tunggu_selesai = False
    sebelumnya = None
    rx, ry = titik_genggam(GAGAL_XY, YAW_KIRI)     # TCP A untuk taruh di sebelah kiri A (-0.22, 0.00)
    z_taruh_gagal = RADIUS + GRASP_DZ + 0.002      # 0.022 m di lantai bawah

    for nama in TONGKAT:
        cx, cy, cz = posisi_tongkat(nama)
        ax, ay = titik_genggam((cx, cy), YAW_BELAKANG)
        sx, sy = titik_genggam(SERAH_XY, YAW_DEPAN)
        z_ambil = cz + GRASP_DZ

        print('[A | %s] ambil tongkat di zona hijau bawah' % nama, flush=True)
        if not gripper(GRIP_OPEN):
            return False
        if not ayun_ke((ax, ay, z_ambil + LIFT_DZ), YAW_BELAKANG):
            return False
        if not gerak_lurus((ax, ay, z_ambil), YAW_BELAKANG):
            return False
        if not gripper(GRIP_CLOSE, 60):
            return False
        if not gerak_lurus((ax, ay, Z_SERAH), YAW_BELAKANG):
            return False

        p_cek = posisi_tongkat(nama)
        print('[A | CEK ANGKAT] %s = %s (z=%.3f m)' % (
            nama, [round(v, 4) for v in p_cek], p_cek[2]
        ), flush=True)

        if perlu_tunggu_selesai and sebelumnya is not None:
            if not tunggu_pesan('SELESAI:' + sebelumnya):
                return False

        print('[A | %s] ayun busur datar 22 cm ke titik serah' % nama, flush=True)
        if not ayun_busur((sx, sy, Z_SERAH), YAW_BELAKANG, 2 * math.pi):
            return False

        kirim_pesan('SIAP:' + nama)
        balasan = tunggu_salah_satu(('GENGGAM:' + nama, 'GAGAL:' + nama))
        if balasan is None:
            return False

        if balasan == 'GENGGAM:' + nama:
            # --- JALUR NORMAL: B berhasil genggam -> A melepas & menyingkir ---
            print('[A | %s] B berhasil genggam -> lepas ke B & menyingkir' % nama, flush=True)
            if not gripper(GRIP_OPEN, 60):
                return False
            if not gerak_lurus((sx, sy, Z_SERAH + 0.07), YAW_DEPAN):
                return False
            if not ke_siap():
                return False
            kirim_pesan('LEPAS:' + nama)
            perlu_tunggu_selesai = True
        else:
            # --- JALUR FAIL-SAFE (GAGAL): A TIDAK MELEPAS -> TARUH DI KIRI ROBOT A ---
            print('[A | %s] >>> Menerima GAGAL:%s -> GRIPPER TETAP MENUTUP (TIDAK DILEPAS)!' % (nama, nama), flush=True)
            print('[A | %s] Mengayun 90 deg ke ZONA GAGAL (sebelah KIRI Robot A)...' % nama, flush=True)
            if not ayun_busur((rx, ry, Z_SERAH), YAW_DEPAN, YAW_KIRI, langkah_sudut=0.045):
                return False
            if not gerak_lurus((rx, ry, z_taruh_gagal), YAW_KIRI):
                return False
            if not gripper(GRIP_OPEN, 60):
                return False
            if not gerak_lurus((rx, ry, Z_LANTAI + SAFE_DZ), YAW_KIRI):
                return False
            if not ke_siap():
                return False
            kirim_pesan('KEMBALI:' + nama)
            perlu_tunggu_selesai = False

        sebelumnya = nama
    return True


def peran_b():
    """Ned B: standby lurus -> terima di 22 cm -> cek genggam -> normal ke kiri B / gagal kirim GAGAL."""
    safe_z_b = Z_LANTAI + SAFE_DZ
    z_taruh = Z_LANTAI + RADIUS + GRASP_DZ + 0.002

    for nama in TONGKAT:
        if not tunggu_pesan('SIAP:' + nama):
            return False

        gx, gy = titik_genggam(PLACE_XY[nama], YAW_KIRI)
        uji_gagal = (nama == SIMULASI_GAGAL_BATON)

        def target_terima():
            cx, cy, cz = posisi_tongkat(nama)
            tx, ty = titik_genggam((cx, cy), YAW_DEPAN)
            if uji_gagal:
                tx += INJEKSI_MELESET_X
            return tx, ty, cz + GRASP_DZ

        def ke_atas_tongkat():
            tx, ty, tz = target_terima()
            return gerak_lurus((tx, ty, tz + 0.06), YAW_DEPAN)

        def turun_ke_tongkat():
            tx, ty, tz = target_terima()
            return gerak_lurus((tx, ty, tz), YAW_DEPAN)

        def naik_vertikal_ke_podium():
            tcp_dunia = ke_dunia(nk.fk(sudut_aktual())[0])
            return gerak_lurus((tcp_dunia[0], tcp_dunia[1], safe_z_b), YAW_DEPAN)

        print('[B | %s] dekati titik serah%s' % (
            nama, ' (SIMULASI MELESET -75mm)' if uji_gagal else ''
        ), flush=True)

        ik_ok = (
            gripper(GRIP_OPEN, 15)
            and ke_atas_tongkat()
            and turun_ke_tongkat()
            and gripper(GRIP_CLOSE, 60)
        )

        ok_genggam, err_mm, cz = cek_genggam_berhasil(nama) if ik_ok else (False, 999.0, 0.0)

        if not ok_genggam:
            # --- JALUR GAGAL: mundur ke standby sambut -> kirim GAGAL ---
            print('[B | %s] >>> DETEKSI GAGAL GENGGAM! (galat TCP=%.1f mm, z=%.3f m) -> kirim GAGAL:%s' % (
                nama, err_mm, cz, nama
            ), flush=True)
            if not gripper(GRIP_OPEN, 60):
                return False
            if ik_ok:
                tx, ty, tz = target_terima()
                gerak_lurus((tx, ty, tz + 0.06), YAW_DEPAN)
            if not ke_standby_sambut():
                return False
            kirim_pesan('GAGAL:' + nama)
            if not tunggu_pesan('KEMBALI:' + nama):
                return False
            ringkasan_hasil.append((nama, 'GAGAL -> Kiri A (aman)', err_mm, 'Zona Gagal Kiri A'))
            continue

        # --- JALUR NORMAL: kirim GENGGAM -> tunggu LEPAS -> naik 29cm -> taruh di kiri B ---
        print('[B | %s] Genggaman terverifikasi OK (galat TCP=%.1f mm) -> kirim GENGGAM' % (nama, err_mm), flush=True)
        kirim_pesan('GENGGAM:' + nama)
        if not tunggu_pesan('LEPAS:' + nama):
            return False

        z_serah_min[0] = min(z_serah_min[0], posisi_tongkat(nama)[2])
        if not naik_vertikal_ke_podium():
            return False
        if not ayun_busur((gx, gy, safe_z_b), YAW_DEPAN, YAW_KIRI, langkah_sudut=0.045):
            return False
        kirim_pesan('SELESAI:' + nama)
        z_serah_min[0] = min(z_serah_min[0], posisi_tongkat(nama)[2])
        if not gerak_lurus((gx, gy, z_taruh), YAW_KIRI):
            return False
        if not gripper(GRIP_OPEN, 60):
            return False
        if not gerak_lurus((gx, gy, safe_z_b), YAW_KIRI):
            return False
        if not ke_standby_sambut():
            return False
        ringkasan_hasil.append((nama, 'BERHASIL (GENGGAM)', err_mm, 'Zona Biru Kiri B'))
    return True


def cetak_ringkasan():
    print('\n======= RINGKASAN TUGAS 4 (BERTINGKAT + PLACE KIRI B + GAGAL KIRI A) =======', flush=True)
    print('Basis A: (0.00, 0.00, 0.00) m | Basis B (Podium): (0.00, 0.56, 0.16) m', flush=True)
    print('Simulasi GAGAL aktif pada: %s -> dialihkan ke Zona Gagal Kiri A %s' % (
        SIMULASI_GAGAL_BATON or 'OFF', GAGAL_XY
    ), flush=True)
    print('----------------------------------------------------------------------------', flush=True)
    for nama, status_p, err_tcp, zona in ringkasan_hasil:
        p = posisi_tongkat(nama)
        if 'Gagal' in zona:
            ref_xy, ref_z = GAGAL_XY, RADIUS
        else:
            ref_xy, ref_z = PLACE_XY[nama], Z_LANTAI + RADIUS
        err_xy = math.hypot(p[0] - ref_xy[0], p[1] - ref_xy[1]) * 1000.0
        err_z = abs(p[2] - ref_z) * 1000.0
        print(
            '%-7s | %-23s | TCP: %4.1f mm | Akhir: (%+.3f,%+.3f,%+.3f) | XY: %3.1f mm | Z: %3.1f mm'
            % (nama, status_p, err_tcp, p[0], p[1], p[2], err_xy, err_z),
            flush=True,
        )
    print('----------------------------------------------------------------------------', flush=True)
    print('Tinggi pusat terendah saat serah normal : %.3f m (di atas podium %.3f m)' % (
        z_serah_min[0], Z_LANTAI
    ), flush=True)
    print('Total waktu simulasi                    : %.1f detik' % robot.getTime(), flush=True)
    print('============================================================================\n', flush=True)


def main():
    robot.setCustomData('')
    if robot.step(STEP_MS) == -1:
        return

    print('[%s] Mulai CASE LENGKAP (Bertingkat + Kiri B + GAGAL=%s ke Kiri A) | basis = %s' % (
        PERAN, SIMULASI_GAGAL_BATON or 'OFF', [round(c, 3) for c in BASE_POS]
    ), flush=True)

    if not gripper(GRIP_OPEN, 5):
        return
    if PERAN == 'A':
        if not ke_siap():
            return
    else:
        if not ke_standby_sambut():
            return
    set_gripper_speed(GRIPPER_SPEED)

    sukses = peran_a() if PERAN == 'A' else peran_b()

    if sukses and PERAN == 'A':
        ke_siap()
        print('[A] Selesai menjalankan skenario lengkap 3 tongkat.', flush=True)

    if sukses and PERAN == 'B':
        cetak_ringkasan()
        if AUTO_QUIT:
            for _ in range(10):
                robot.step(STEP_MS)
            robot.simulationQuit(0)

    while robot.step(STEP_MS) != -1:
        pass


if __name__ == '__main__':
    main()

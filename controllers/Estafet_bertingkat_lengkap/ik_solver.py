"""
ik_solver.py
============
Modul Forward Kinematics (FK), Full 6-DOF Geometric Jacobian, Manipulabilitas,
dan Inverse Kinematics (IK) 6-DOF (posisi + orientasi) untuk robot Niryo Ned
(Webots R2025a, Ned.proto).

Pengembangan lanjutan dari `controllers/niryo_ned_pnp/ik_solver.py` (Pertemuan 12)
untuk kebutuhan Pertemuan 14 (Cobot Estafet Niryo Ned):
1. Mempertahankan model Standard DH terkalibrasi dari proyek Pick and Place,
   dengan pemisahan offset wrist (`a5 = 0.00925 m`) dan offset gripper
   (`dx6 = 0.00755 m`, `dy6 = -0.0007 m`) serta arah putar `joint_6` (`+1.0`),
   sehingga sumbu `joint_6` tetap vertikal saat gripper menghadap ke bawah dan
   memenuhi hubungan yaw:
       psi_gripper = q1 - q6  (mod 2*pi)
2. Menambahkan Full 6-DOF Geometric Jacobian (3 baris posisi + 3 baris orientasi)
   dan solver 6-DOF Pose IK berbasis Damped Least Squares (Levenberg-Marquardt)
   agar posisi TCP sekaligus orientasi yaw gripper dapat dikendalikan penuh.
3. Menyediakan antarmuka modul ringkas (`fk`, `solve_ik`, `cross`, `sub`, `norm`)
   yang selaras dengan kode `Estafet_ned.py` pada materi Pertemuan 14.
"""

import math
import numpy as np


# =============================================================================
# FUNGSI VEKTOR RINGKAS (KOMPATIBEL DENGAN LISTING KODE MATERI PERTEMUAN 14)
# =============================================================================

def cross(a, b):
    """Perkalian silang dua vektor 3D."""
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def sub(a, b):
    """Pengurangan vektor a - b."""
    return tuple(x - y for x, y in zip(a, b))


def norm(v):
    """Norma Euclidean vektor."""
    return math.sqrt(sum(x * x for x in v))


# =============================================================================
# KELAS UTAMA KINEMATIKA NIRYO NED (LANJUTAN DARI PROYEK PICK AND PLACE)
# =============================================================================

class NiryoNedIK:
    """Solver Forward & Inverse Kinematics 6-DOF (Posisi + Orientasi) Niryo Ned."""

    def __init__(self):
        # ---------------------------------------------------------------------
        # 1. Parameter Standard DH terkalibrasi terhadap Ned.proto (Webots R2025a)
        #    Format: [a (m), alpha (rad), d (m), theta_offset (rad), theta_sign]
        #    Sudut DH: theta_i = theta_sign * q[i] + theta_offset
        #
        #    Perubahan kunci dari versi PnP (Pertemuan 12):
        #    - Offset lateral total 16.8 mm dipisah menjadi:
        #        * a5  = 0.00925 m pada wrist_link (sebelum joint_6, sesuai URDF Ned)
        #        * dx6 = 0.00755 m pada hand/gripper (sesudah joint_6)
        #      sehingga sumbu joint_6 tepat sejajar sumbu Z vertikal saat gripper
        #      menghadap ke bawah (tidak miring beta5 = 9.16 derajat).
        #    - theta_sign joint_6 = +1.0, sehingga saat gripper menghadap ke bawah
        #      (z5 mengarah ke -Z basis), putaran +q6 berlawanan arah +q1:
        #        psi_gripper = q1 - q6 (mod 2*pi).
        # ---------------------------------------------------------------------
        beta2 = float(np.arctan2(0.012, 0.221))
        len_l2 = float(np.hypot(0.221, 0.012))

        self.dh_params = [
            [0.0,     -np.pi / 2, 0.1715,  np.pi / 2,         1.0],   # Joint 1 (Base yaw)
            [len_l2,   0.0,       0.0,    -np.pi / 2 + beta2, 1.0],   # Joint 2 (Shoulder)
            [0.032,   -np.pi / 2, 0.0,    -beta2,             1.0],   # Joint 3 (Elbow)
            [0.0,      np.pi / 2, 0.230,   0.0,               1.0],   # Joint 4 (Forearm roll)
            [0.00925, -np.pi / 2, 0.0,     0.0,              -1.0],   # Joint 5 (Wrist pitch)
            [0.0,      0.0,       0.1042,  0.0,               1.0],   # Joint 6 (Hand yaw)
        ]

        # Offset titik tengah celah gripper (TCP) di dalam frame-6 (hand_link),
        # selaras dengan pusat bukaan simetris rahang Ned.proto Webots R2025a.
        self.tcp_offset_local = np.array([0.00755, -0.0007, 0.0, 1.0], dtype=float)

        # Penyelarasan frame-6 ke konvensi frame tool pada materi Pertemuan 14:
        #   kolom 0 (x_tool) = +x6 = arah memanjang tongkat (-sin(yaw), cos(yaw), 0)
        #   kolom 1 (y_tool) = -z6 = arah tegak ke atas     (0, 0, 1)
        #   kolom 2 (z_tool) = +y6 = arah rahang menutup    (cos(yaw), sin(yaw), 0)
        self.tool_rot_align = np.array([
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0],
            [0.0, -1.0, 0.0],
        ], dtype=float)

        # ---------------------------------------------------------------------
        # 2. Batas sudut sendi (Joint Limits) dari Ned.proto dalam radian
        # ---------------------------------------------------------------------
        self.joint_limits = np.array([
            [-2.8,  2.8],   # joint_1
            [-0.8,  0.8],   # joint_2
            [-1.5,  1.3],   # joint_3
            [-2.0,  2.0],   # joint_4
            [-1.5,  1.5],   # joint_5
            [-2.5,  2.5],   # joint_6
        ], dtype=float)

        self.limit_margin = 1e-5

    # =========================================================================
    # BAGIAN 1: KINEMATIKA MAJU (FORWARD KINEMATICS)
    # =========================================================================

    @staticmethod
    def dh_matrix(a, alpha, d, theta):
        """Matriks transformasi homogen 4x4 konvensi Standard DH."""
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)
        return np.array([
            [ct,  -st * ca,   st * sa,  a * ct],
            [st,   ct * ca,  -ct * sa,  a * st],
            [0.0,  sa,        ca,       d],
            [0.0,  0.0,       0.0,      1.0],
        ], dtype=float)

    def forward_kinematics(self, q):
        """
        Menghitung posisi 3D TCP, matriks rotasi 3x3 frame tool, dan daftar
        transformasi kumulatif T_0^0 .. T_0^6 terhadap frame basis robot.

        Return:
            (pos_tcp (3,), rot_tool (3, 3), transforms (list of 7 matriks 4x4))
        """
        if len(q) != 6:
            raise ValueError("Diperlukan tepat 6 sudut sendi untuk Niryo Ned.")

        T = np.eye(4, dtype=float)
        transforms = [T.copy()]

        for i in range(6):
            a, alpha, d, theta_offset, theta_sign = self.dh_params[i]
            theta = theta_sign * float(q[i]) + theta_offset
            T = T @ self.dh_matrix(a, alpha, d, theta)
            transforms.append(T.copy())

        pos_tcp = (T @ self.tcp_offset_local)[:3]
        rot_tool = T[:3, :3] @ self.tool_rot_align
        return pos_tcp, rot_tool, transforms

    # =========================================================================
    # BAGIAN 2: FULL 6-DOF GEOMETRIC JACOBIAN & MANIPULABILITAS
    # =========================================================================

    def compute_full_jacobian(self, q):
        """
        Menghitung Geometric Jacobian penuh (6x6) untuk 6 sendi revolute:
            J_v,i = (theta_sign_i * z_{i-1}) x (p_tcp - p_{i-1})   (kecepatan linear)
            J_w,i =  theta_sign_i * z_{i-1}                        (kecepatan sudut)
        """
        pos_tcp, rot_tool, transforms = self.forward_kinematics(q)
        J = np.zeros((6, 6), dtype=float)

        for i in range(6):
            theta_sign = self.dh_params[i][4]
            z_prev = theta_sign * transforms[i][:3, 2]
            p_prev = transforms[i][:3, 3]
            J[:3, i] = np.cross(z_prev, pos_tcp - p_prev)
            J[3:, i] = z_prev

        return pos_tcp, rot_tool, J

    @staticmethod
    def compute_manipulability(J):
        """Indeks Manipulabilitas Yoshikawa w = sqrt(det(J * J^T))."""
        JJT = J @ J.T
        return float(np.sqrt(max(0.0, np.linalg.det(JJT))))

    @staticmethod
    def orientation_error(rot_curr, rot_target):
        """
        Vektor galat orientasi 3D (axis-angle aproksimasi orde-1, akurat di sekitar solusi):
            e_o = 0.5 * (x_c x x_d + y_c x y_d + z_c x z_d)
        """
        return 0.5 * (
            np.cross(rot_curr[:, 0], rot_target[:, 0])
            + np.cross(rot_curr[:, 1], rot_target[:, 1])
            + np.cross(rot_curr[:, 2], rot_target[:, 2])
        )

    @staticmethod
    def orientation_angle_error(rot_curr, rot_target):
        """Besar sudut rotasi galat (radian) antara rot_curr dan rot_target."""
        R_err = rot_curr.T @ rot_target
        cos_theta = float(np.clip(0.5 * (np.trace(R_err) - 1.0), -1.0, 1.0))
        return float(np.arccos(cos_theta))

    def clamp_joints(self, q):
        """Memotong sudut sendi agar tetap berada di dalam limit motor + margin aman."""
        low = self.joint_limits[:, 0] + self.limit_margin
        high = self.joint_limits[:, 1] - self.limit_margin
        return np.clip(np.asarray(q, dtype=float), low, high)

    # =========================================================================
    # BAGIAN 3: INVERSE KINEMATICS 6-DOF (POSISI + ORIENTASI)
    # =========================================================================

    def solve_pose_ik(
        self,
        target_pos,
        target_rot,
        q_seed,
        pos_tol=1e-3,
        rot_tol=1e-2,
        max_iter=120,
        damping=0.02,
    ):
        """
        Menyelesaikan Inverse Kinematics 6-DOF (posisi TCP + orientasi tool 3x3)
        dari satu tebakan awal `q_seed` menggunakan Damped Least Squares (DLS)
        dengan backtracking line search dan joint limit clamping.

        Return:
            dict berisi:
                'angles'   : list[float] 6 sudut sendi solusi (rad)
                'success'  : bool (True bila pos_err <= pos_tol dan rot_err <= rot_tol)
                'pos_err'  : float galat posisi (m)
                'rot_err'  : float galat sudut orientasi (rad)
                'iters'    : int jumlah iterasi
                'manip'    : float manipulabilitas posisi pada solusi akhir
        """
        p_des = np.asarray(target_pos, dtype=float)
        R_des = np.asarray(target_rot, dtype=float)
        q = self.clamp_joints(q_seed)

        # Bobot keseimbangan antara galat posisi (meter) dan orientasi (radian)
        w_rot = 0.20

        pos_curr, rot_curr, J = self.compute_full_jacobian(q)
        pos_err = float(np.linalg.norm(p_des - pos_curr))
        rot_err = self.orientation_angle_error(rot_curr, R_des)

        best_q = q.copy()
        best_pos_err = pos_err
        best_rot_err = rot_err
        best_cost = pos_err + w_rot * rot_err
        best_iter = 0

        for iteration in range(1, max_iter + 1):
            if pos_err <= pos_tol and rot_err <= rot_tol:
                return {
                    "angles": [float(v) for v in q],
                    "success": True,
                    "pos_err": pos_err,
                    "rot_err": rot_err,
                    "iters": iteration - 1,
                    "manip": self.compute_manipulability(J[:3, :]),
                }

            ep = p_des - pos_curr
            eo = self.orientation_error(rot_curr, R_des)

            # Gabungkan galat 6D dengan skala orientasi
            e_vec = np.concatenate([ep, w_rot * eo])
            J_w = J.copy()
            J_w[3:, :] *= w_rot

            lam = damping if pos_err > 0.01 else damping * 0.5
            A = (J_w @ J_w.T) + (lam ** 2) * np.eye(6)
            try:
                dq = J_w.T @ np.linalg.solve(A, e_vec)
            except np.linalg.LinAlgError:
                break

            max_dq = float(np.max(np.abs(dq)))
            if max_dq > 0.25:
                dq = dq * (0.25 / max_dq)

            cost_curr = pos_err + w_rot * rot_err
            accepted = False
            for gain in (1.0, 0.5, 0.25, 0.125, 0.0625):
                q_trial = self.clamp_joints(q + gain * dq)
                p_t, R_t, _ = self.forward_kinematics(q_trial)
                pe_t = float(np.linalg.norm(p_des - p_t))
                re_t = self.orientation_angle_error(R_t, R_des)
                cost_t = pe_t + w_rot * re_t

                if cost_t < cost_curr - 1e-9:
                    q = q_trial
                    pos_err = pe_t
                    rot_err = re_t
                    accepted = True
                    break

            if not accepted:
                break

            pos_curr, rot_curr, J = self.compute_full_jacobian(q)
            cost_now = pos_err + w_rot * rot_err
            if cost_now < best_cost:
                best_cost = cost_now
                best_q = q.copy()
                best_pos_err = pos_err
                best_rot_err = rot_err
                best_iter = iteration

        _, _, J_best = self.compute_full_jacobian(best_q)
        ok = (best_pos_err <= pos_tol) and (best_rot_err <= rot_tol)
        return {
            "angles": [float(v) for v in best_q],
            "success": ok,
            "pos_err": best_pos_err,
            "rot_err": best_rot_err,
            "iters": best_iter,
            "manip": self.compute_manipulability(J_best[:3, :]),
        }


# =============================================================================
# INSTANCE GLOBAL & API RINGKAS (`import ik_solver as nk`)
# =============================================================================

_SOLVER = NiryoNedIK()


def fk(q):
    """Forward kinematics ringkas: mengembalikan (posisi_tuple, rotasi_3x3_tuple)."""
    pos, rot, _ = _SOLVER.forward_kinematics(q)
    return (
        (float(pos[0]), float(pos[1]), float(pos[2])),
        tuple(tuple(float(rot[r, c]) for c in range(3)) for r in range(3)),
    )


def solve_ik(pos, rot, seed, pos_tol=1e-3, rot_tol=1e-2):
    """Inverse kinematics 6-DOF ringkas, kompatibel dengan Estafet_ned.py."""
    return _SOLVER.solve_pose_ik(pos, rot, seed, pos_tol=pos_tol, rot_tol=rot_tol)

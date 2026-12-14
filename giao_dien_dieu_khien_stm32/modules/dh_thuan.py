# v417
"""Forward kinematics, analytical batch Jacobian, Velocity Ellipsoid Axes & Decoupli..."""
import math
import struct
import numpy as np
from .thong_so_robot import A_MM, D_MM, ALPHA_DO
A = A_MM
ALPHA = np.radians(ALPHA_DO)
D = D_MM
_CA = tuple((0.0 if a % 360.0 in (90.0, 270.0) else 1.0 if a % 360.0 == 0.0 else -1.0 if a % 360.0 == 180.0 else math.cos(math.radians(a)) for a in ALPHA_DO))
_SA = tuple((0.0 if a % 360.0 in (0.0, 180.0) else 1.0 if a % 360.0 == 90.0 else -1.0 if a % 360.0 == 270.0 else math.sin(math.radians(a)) for a in ALPHA_DO))
_A = tuple(A_MM)
_D = tuple(D_MM)
_DH_STEP_PARAMS = tuple(zip(_CA, _SA, _A, _D))
_CA_ARR = np.array(_CA, dtype=np.float64)
_SA_ARR = np.array(_SA, dtype=np.float64)
_A_ARR = np.array(_A, dtype=np.float64)
_D_ARR = np.array(_D, dtype=np.float64)
_CA_ARR.setflags(write=False)
_SA_ARR.setflags(write=False)
_A_ARR.setflags(write=False)
_D_ARR.setflags(write=False)
_A1_VAL, _A2_VAL = (_A[0], _A[1])
_D1_VAL, _D4_VAL, _D6_VAL = (_D[0], _D[3], _D[5])
_EYE4 = np.eye(4, dtype=np.float64)
_EYE4.setflags(write=False)
_PACK16_INTO = struct.Struct('=16d').pack_into
_EYE4_BYTES = struct.Struct('=16d').pack(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
_Z0_UNIT = np.array([0.0, 0.0, 1.0], dtype=np.float64)
_P0_ZERO = np.array([0.0, 0.0, 0.0], dtype=np.float64)
_Z0_UNIT.setflags(write=False)
_P0_ZERO.setflags(write=False)
_IS_STD_SPHERICAL_WRIST = tuple(ALPHA_DO) == (90.0, 0.0, 90.0, -90.0, 90.0, 0.0) and _A[2:] == (0.0, 0.0, 0.0, 0.0) and (_D[1] == 0.0) and (_D[2] == 0.0) and (_D[4] == 0.0)

def fk_all(q, _cos=math.cos, _sin=math.sin, _pack_into=_PACK16_INTO, _frombuf=np.frombuffer, _f64=np.float64, _params=_DH_STEP_PARAMS, _eye4_b=_EYE4_BYTES):
    """q[6] rad -> 7 khung T_0^0 .. T_0^6 (mảng (7, 4, 4), mm)."""
    q0, q1, q2, q3, q4, q5 = q.tolist() if isinstance(q, np.ndarray) and q.shape == (6,) else (float(q[0]), float(q[1]), float(q[2]), float(q[3]), float(q[4]), float(q[5]))
    buf = bytearray(896)
    buf[:128] = _eye4_b
    r00, r01, r02, p0 = (1.0, 0.0, 0.0, 0.0)
    r10, r11, r12, p1 = (0.0, 1.0, 0.0, 0.0)
    r20, r21, r22, p2 = (0.0, 0.0, 1.0, 0.0)
    offset = 128
    for qi, (ca, sa, a, d) in zip((q0, q1, q2, q3, q4, q5), _params):
        c = _cos(qi)
        s = _sin(qi)
        n00 = r00 * c + r01 * s
        n10 = r10 * c + r11 * s
        n20 = r20 * c + r21 * s
        a10 = -s * ca
        a11 = c * ca
        n01 = r00 * a10 + r01 * a11 + r02 * sa
        n11 = r10 * a10 + r11 * a11 + r12 * sa
        n21 = r20 * a10 + r21 * a11 + r22 * sa
        a20 = s * sa
        a21 = -c * sa
        n02 = r00 * a20 + r01 * a21 + r02 * ca
        n12 = r10 * a20 + r11 * a21 + r12 * ca
        n22 = r20 * a20 + r21 * a21 + r22 * ca
        a30 = a * c
        a31 = a * s
        np0 = r00 * a30 + r01 * a31 + r02 * d + p0
        np1 = r10 * a30 + r11 * a31 + r12 * d + p1
        np2 = r20 * a30 + r21 * a31 + r22 * d + p2
        _pack_into(buf, offset, n00, n01, n02, np0, n10, n11, n12, np1, n20, n21, n22, np2, 0.0, 0.0, 0.0, 1.0)
        offset += 128
        r00, r01, r02, p0 = (n00, n01, n02, np0)
        r10, r11, r12, p1 = (n10, n11, n12, np1)
        r20, r21, r22, p2 = (n20, n21, n22, np2)
    return _frombuf(buf, dtype=_f64).reshape((7, 4, 4))

def create_kinematics_workspace(N, with_jacobian=True, _empty=np.empty, _zeros=np.zeros, _f64=np.float64):
    """Tạo bộ đệm Workspace tĩnh tái sử dụng cho chuỗi N tư thế kinematics (Round 26)."""
    ws = {'N': N, 'c1': _empty(N, dtype=_f64), 's1': _empty(N, dtype=_f64), 'c2': _empty(N, dtype=_f64), 's2': _empty(N, dtype=_f64), 'q23': _empty(N, dtype=_f64), 'c23': _empty(N, dtype=_f64), 's23': _empty(N, dtype=_f64), 'c4': _empty(N, dtype=_f64), 's4': _empty(N, dtype=_f64), 'c5': _empty(N, dtype=_f64), 's5': _empty(N, dtype=_f64), 'w': _empty(N, dtype=_f64), 'h_mid': _empty(N, dtype=_f64), 's_lat': _empty(N, dtype=_f64)}
    if with_jacobian:
        ws['T_curr'] = _zeros((N, 4, 4), dtype=_f64)
        ws['T_next'] = _zeros((N, 4, 4), dtype=_f64)
        ws['Ai'] = _zeros((N, 4, 4), dtype=_f64)
        ws['Ai'][:, 3, 3] = 1.0
        ws['z'] = _zeros((6, N, 3), dtype=_f64)
        ws['z'][0, :, 2] = 1.0
        ws['p'] = _zeros((6, N, 3), dtype=_f64)
        ws['r'] = _empty((N, 3), dtype=_f64)
        ws['c'] = _empty(N, dtype=_f64)
        ws['s'] = _empty(N, dtype=_f64)
    return ws

def fk_batch(Q_rad, return_full=False, out=None, workspace=None, _asarray=np.asarray, _f64=np.float64, _cos=np.cos, _sin=np.sin, _empty=np.empty, _zeros=np.zeros, _add=np.add, _multiply=np.multiply, _matmul=np.matmul):
    """Tính toán động học thuận TCP đồng thời cho cả chuỗi N điểm góc khớp (Round 18 / R..."""
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == _f64 else _asarray(Q_rad, dtype=_f64)
    if Q_arr.ndim == 1:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    a1, a2 = (_A1_VAL, _A2_VAL)
    d1, d4, d6 = (_D1_VAL, _D4_VAL, _D6_VAL)
    if not return_full:
        p = out if out is not None else _empty((N, 3), dtype=_f64)
        if workspace is not None and workspace.get('N', 0) >= N:
            ws = workspace
            c1 = _cos(Q_arr[:, 0], out=ws['c1'][:N])
            s1 = _sin(Q_arr[:, 0], out=ws['s1'][:N])
            c2 = _cos(Q_arr[:, 1], out=ws['c2'][:N])
            s2 = _sin(Q_arr[:, 1], out=ws['s2'][:N])
            q23 = _add(Q_arr[:, 1], Q_arr[:, 2], out=ws['q23'][:N])
            c23 = _cos(q23, out=ws['c23'][:N])
            s23 = _sin(q23, out=ws['s23'][:N])
            c4 = _cos(Q_arr[:, 3], out=ws['c4'][:N])
            s4 = _sin(Q_arr[:, 3], out=ws['s4'][:N])
            c5 = _cos(Q_arr[:, 4], out=ws['c5'][:N])
            s5 = _sin(Q_arr[:, 4], out=ws['s5'][:N])
            w = ws['w'][:N]
            _multiply(a2, c2, out=w)
            w += a1 + d4 * s23
            h_mid = ws['h_mid'][:N]
            _multiply(s5, c4, out=h_mid)
            _multiply(h_mid, c23, out=h_mid)
            h_mid += s23 * c5
            s_lat = ws['s_lat'][:N]
            _multiply(s5, s4, out=s_lat)
            s5_c4 = s5 * c4
        else:
            c1 = _cos(Q_arr[:, 0])
            s1 = _sin(Q_arr[:, 0])
            c2 = _cos(Q_arr[:, 1])
            s2 = _sin(Q_arr[:, 1])
            q23 = Q_arr[:, 1] + Q_arr[:, 2]
            c23 = _cos(q23)
            s23 = _sin(q23)
            c4 = _cos(Q_arr[:, 3])
            s4 = _sin(Q_arr[:, 3])
            c5 = _cos(Q_arr[:, 4])
            s5 = _sin(Q_arr[:, 4])
            s5_c4 = s5 * c4
            w = a1 + a2 * c2 + d4 * s23
            h_mid = c23 * s5_c4 + s23 * c5
            s_lat = s5 * s4
        w_d6_h = w + d6 * h_mid
        d6_s_lat = d6 * s_lat
        p[:, 0] = c1 * w_d6_h + s1 * d6_s_lat
        p[:, 1] = s1 * w_d6_h - c1 * d6_s_lat
        p[:, 2] = d1 + a2 * s2 - d4 * c23 + d6 * (s23 * s5_c4 - c23 * c5)
        return p
    T = out if out is not None else _empty((N, 4, 4), dtype=_f64)
    T[:, 3, :3] = 0.0
    T[:, 3, 3] = 1.0
    if _IS_STD_SPHERICAL_WRIST:
        if workspace is not None and workspace.get('N', 0) >= N:
            ws = workspace
            c1 = _cos(Q_arr[:, 0], out=ws['c1'][:N])
            s1 = _sin(Q_arr[:, 0], out=ws['s1'][:N])
            c2 = _cos(Q_arr[:, 1], out=ws['c2'][:N])
            s2 = _sin(Q_arr[:, 1], out=ws['s2'][:N])
            q23 = _add(Q_arr[:, 1], Q_arr[:, 2], out=ws['q23'][:N])
            c23 = _cos(q23, out=ws['c23'][:N])
            s23 = _sin(q23, out=ws['s23'][:N])
            c4 = _cos(Q_arr[:, 3], out=ws['c4'][:N])
            s4 = _sin(Q_arr[:, 3], out=ws['s4'][:N])
            c5 = _cos(Q_arr[:, 4], out=ws['c5'][:N])
            s5 = _sin(Q_arr[:, 4], out=ws['s5'][:N])
        else:
            c1 = _cos(Q_arr[:, 0])
            s1 = _sin(Q_arr[:, 0])
            c2 = _cos(Q_arr[:, 1])
            s2 = _sin(Q_arr[:, 1])
            q23 = Q_arr[:, 1] + Q_arr[:, 2]
            c23 = _cos(q23)
            s23 = _sin(q23)
            c4 = _cos(Q_arr[:, 3])
            s4 = _sin(Q_arr[:, 3])
            c5 = _cos(Q_arr[:, 4])
            s5 = _sin(Q_arr[:, 4])
        c6 = _cos(Q_arr[:, 5])
        s6 = _sin(Q_arr[:, 5])
        c4s5 = c4 * s5
        s4s5 = s4 * s5
        m2 = c23 * c4s5 + s23 * c5
        T[:, 0, 2] = c1 * m2 + s1 * s4s5
        T[:, 1, 2] = s1 * m2 - c1 * s4s5
        T[:, 2, 2] = s23 * c4s5 - c23 * c5
        w = a1 + a2 * c2 + d4 * s23
        T[:, 0, 3] = c1 * w + d6 * T[:, 0, 2]
        T[:, 1, 3] = s1 * w + d6 * T[:, 1, 2]
        T[:, 2, 3] = d1 + a2 * s2 - d4 * c23 + d6 * T[:, 2, 2]
        c4c5 = c4 * c5
        s4c5 = s4 * c5
        r36_00 = c4c5 * c6 - s4 * s6
        r36_10 = s4c5 * c6 + c4 * s6
        r36_20 = -s5 * c6
        m0 = c23 * r36_00 + s23 * r36_20
        T[:, 0, 0] = c1 * m0 + s1 * r36_10
        T[:, 1, 0] = s1 * m0 - c1 * r36_10
        T[:, 2, 0] = s23 * r36_00 - c23 * r36_20
        r36_01 = -c4c5 * s6 - s4 * c6
        r36_11 = -s4c5 * s6 + c4 * c6
        r36_21 = s5 * s6
        m1 = c23 * r36_01 + s23 * r36_21
        T[:, 0, 1] = c1 * m1 + s1 * r36_11
        T[:, 1, 1] = s1 * m1 - c1 * r36_11
        T[:, 2, 1] = s23 * r36_01 - c23 * r36_21
        return T
    Ai = workspace['Ai'][:N] if workspace is not None and 'Ai' in workspace and (workspace['Ai'].shape[0] >= N) else _zeros((N, 4, 4), dtype=_f64)
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c = _cos(Q_arr[:, i])
        s = _sin(Q_arr[:, i])
        ca = _CA[i]
        sa = _SA[i]
        a_val = _A[i]
        d_val = _D[i]
        Ai[:, 0, 0] = c
        Ai[:, 0, 1] = -s * ca
        Ai[:, 0, 2] = s * sa
        Ai[:, 0, 3] = a_val * c
        Ai[:, 1, 0] = s
        Ai[:, 1, 1] = c * ca
        Ai[:, 1, 2] = -c * sa
        Ai[:, 1, 3] = a_val * s
        Ai[:, 2, 0] = 0.0
        Ai[:, 2, 1] = sa
        Ai[:, 2, 2] = ca
        Ai[:, 2, 3] = d_val
        if i == 0:
            T[:] = Ai
        else:
            T[:] = _matmul(T, Ai)
    return T

def _jacobian_spherical_wrist_closed(Q_arr, J, _cos=np.cos, _sin=np.sin, _zeros_like=np.zeros_like, _ones_like=np.ones_like, _full_like=np.full_like, _empty=np.empty, _f64=np.float64, _subtract=np.subtract, _ascontig=np.ascontiguousarray):
    """Jacobian hình học đóng cho cổ tay cầu chuẩn alpha=(90,0,90,-90,90,0): không matmul (N,4,4)."""
    a1, a2 = _A1_VAL, _A2_VAL
    d1, d4, d6 = _D1_VAL, _D4_VAL, _D6_VAL
    c1 = _cos(Q_arr[:, 0]); s1 = _sin(Q_arr[:, 0])
    c2 = _cos(Q_arr[:, 1]); s2 = _sin(Q_arr[:, 1])
    q23 = Q_arr[:, 1] + Q_arr[:, 2]
    c23 = _cos(q23); s23 = _sin(q23)
    c4 = _cos(Q_arr[:, 3]); s4 = _sin(Q_arr[:, 3])
    c5 = _cos(Q_arr[:, 4]); s5 = _sin(Q_arr[:, 4])
    zero = _zeros_like(c1)
    one = _ones_like(c1)
    X3_0, X3_1, X3_2 = (c1 * c23, s1 * c23, s23)
    X3 = (X3_0, X3_1, X3_2)
    z1 = (s1, -c1, zero)
    Y3 = z1
    z3_0, z3_1, z3_2 = (c1 * s23, s1 * s23, -c23)
    z3 = (z3_0, z3_1, z3_2)
    z4 = (-s4 * X3_0 + c4 * s1, -s4 * X3_1 - c4 * c1, -s4 * X3_2)
    z5 = (s5 * (c4 * X3_0 + s4 * s1) + c5 * z3_0, s5 * (c4 * X3_1 - s4 * c1) + c5 * z3_1, s5 * (c4 * X3_2) + c5 * z3_2)
    r2 = a1 + a2 * c2
    p1 = (a1 * c1, a1 * s1, _full_like(c1, d1))
    p2_0, p2_1, p2_2 = (c1 * r2, s1 * r2, d1 + a2 * s2)
    p2 = (p2_0, p2_1, p2_2)
    p4_0, p4_1, p4_2 = (p2_0 + d4 * z3_0, p2_1 + d4 * z3_1, p2_2 + d4 * z3_2)
    p4 = (p4_0, p4_1, p4_2)
    pe_0, pe_1, pe_2 = (p4_0 + d6 * z5[0], p4_1 + d6 * z5[1], p4_2 + d6 * z5[2])
    pe = (pe_0, pe_1, pe_2)
    z0 = (zero, zero, one)
    p0 = (zero, zero, zero)
    cols = ((z0, p0), (z1, p1), (z1, p2), (z3, p2), (z4, p4), (z5, p4))
    JT = _empty((6, 6, len(c1)), dtype=_f64)
    for i, (z, p) in enumerate(cols):
        rx = pe_0 - p[0]; ry = pe_1 - p[1]; rz = pe_2 - p[2]
        _subtract(z[1] * rz, z[2] * ry, out=JT[0, i])
        _subtract(z[2] * rx, z[0] * rz, out=JT[1, i])
        _subtract(z[0] * ry, z[1] * rx, out=JT[2, i])
        JT[3, i] = z[0]
        JT[4, i] = z[1]
        JT[5, i] = z[2]
    if J is None:
        return _ascontig(JT.transpose(2, 0, 1))
    J[...] = JT.transpose(2, 0, 1)
    return J


def jacobian_batch(Q_rad, out=None, workspace=None):
    """Tính toán ma trận Jacobian hình học 6x6 J(q) cho chuỗi N tư thế đồng thời (Round..."""
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == np.float64 else np.asarray(Q_rad, dtype=np.float64)
    if Q_arr.ndim == 1:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    if workspace is None and _IS_STD_SPHERICAL_WRIST:
        return _jacobian_spherical_wrist_closed(Q_arr, out)
    J = out if out is not None else np.zeros((N, 6, 6), dtype=np.float64)
    has_ws = workspace is not None and workspace.get('N', 0) >= N and ('z' in workspace)
    if has_ws:
        T_curr = workspace['T_curr'][:N]
        T_curr[:, :, :] = 0.0
        T_curr[:, 0, 0] = 1.0
        T_curr[:, 1, 1] = 1.0
        T_curr[:, 2, 2] = 1.0
        T_curr[:, 3, 3] = 1.0
        Ai = workspace['Ai'][:N]
        Ai[:, :, :] = 0.0
        Ai[:, 3, 3] = 1.0
        z_buf = workspace['z'][:, :N, :]
        z_buf[:, :, :] = 0.0
        z_buf[0, :, 2] = 1.0
        p_buf = workspace['p'][:, :N, :]
        p_buf[:, :, :] = 0.0
        c_buf = workspace['c'][:N]
        s_buf = workspace['s'][:N]
        r_buf = workspace['r'][:N]
        T_next = workspace['T_next'][:N]
        for i in range(6):
            np.cos(Q_arr[:, i], out=c_buf)
            np.sin(Q_arr[:, i], out=s_buf)
            ca = _CA[i]
            sa = _SA[i]
            a_val = _A[i]
            d_val = _D[i]
            Ai[:, 0, 0] = c_buf
            Ai[:, 0, 1] = -s_buf * ca
            Ai[:, 0, 2] = s_buf * sa
            Ai[:, 0, 3] = a_val * c_buf
            Ai[:, 1, 0] = s_buf
            Ai[:, 1, 1] = c_buf * ca
            Ai[:, 1, 2] = -c_buf * sa
            Ai[:, 1, 3] = a_val * s_buf
            Ai[:, 2, 0] = 0.0
            Ai[:, 2, 1] = sa
            Ai[:, 2, 2] = ca
            Ai[:, 2, 3] = d_val
            if i == 0:
                T_curr[:] = Ai
            else:
                np.matmul(T_curr, Ai, out=T_next)
                T_curr[:] = T_next
            if i < 5:
                z_buf[i + 1] = T_curr[:, :3, 2]
                p_buf[i + 1] = T_curr[:, :3, 3]
        p6 = T_curr[:, :3, 3]
        for i in range(6):
            zi = z_buf[i]
            pi = p_buf[i]
            np.subtract(p6, pi, out=r_buf)
            J[:, 0, i] = zi[:, 1] * r_buf[:, 2] - zi[:, 2] * r_buf[:, 1]
            J[:, 1, i] = zi[:, 2] * r_buf[:, 0] - zi[:, 0] * r_buf[:, 2]
            J[:, 2, i] = zi[:, 0] * r_buf[:, 1] - zi[:, 1] * r_buf[:, 0]
            J[:, 3, i] = zi[:, 0]
            J[:, 4, i] = zi[:, 1]
            J[:, 5, i] = zi[:, 2]
        return J
    T_curr = np.zeros((N, 4, 4), dtype=np.float64)
    T_curr[:, 0, 0] = 1.0
    T_curr[:, 1, 1] = 1.0
    T_curr[:, 2, 2] = 1.0
    T_curr[:, 3, 3] = 1.0
    z_list = [np.tile(_Z0_UNIT, (N, 1))]
    p_list = [np.tile(_P0_ZERO, (N, 1))]
    Ai = np.zeros((N, 4, 4), dtype=np.float64)
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c = np.cos(Q_arr[:, i])
        s = np.sin(Q_arr[:, i])
        ca = _CA[i]
        sa = _SA[i]
        a_val = _A[i]
        d_val = _D[i]
        Ai[:, 0, 0] = c
        Ai[:, 0, 1] = -s * ca
        Ai[:, 0, 2] = s * sa
        Ai[:, 0, 3] = a_val * c
        Ai[:, 1, 0] = s
        Ai[:, 1, 1] = c * ca
        Ai[:, 1, 2] = -c * sa
        Ai[:, 1, 3] = a_val * s
        Ai[:, 2, 0] = 0.0
        Ai[:, 2, 1] = sa
        Ai[:, 2, 2] = ca
        Ai[:, 2, 3] = d_val
        if i == 0:
            T_curr = Ai.copy()
        else:
            T_curr = np.matmul(T_curr, Ai)
        if i < 5:
            z_list.append(T_curr[:, :3, 2].copy())
            p_list.append(T_curr[:, :3, 3].copy())
    p6 = T_curr[:, :3, 3]
    for i in range(6):
        zi = z_list[i]
        pi = p_list[i]
        r = p6 - pi
        J[:, 0, i] = zi[:, 1] * r[:, 2] - zi[:, 2] * r[:, 1]
        J[:, 1, i] = zi[:, 2] * r[:, 0] - zi[:, 0] * r[:, 2]
        J[:, 2, i] = zi[:, 0] * r[:, 1] - zi[:, 1] * r[:, 0]
        J[:, 3, i] = zi[:, 0]
        J[:, 4, i] = zi[:, 1]
        J[:, 5, i] = zi[:, 2]
    return J

def fk_batch_soa(q1, q2, q3, q4, q5, q6, out=None, _empty=np.empty, _f64=np.float64, _cos=np.cos, _sin=np.sin):
    """Struct-of-Arrays (SoA) layout Forward Kinematics TCP (Round 20)."""
    N = len(q1)
    p = out if out is not None else _empty((N, 3), dtype=_f64)
    a1, a2 = (_A1_VAL, _A2_VAL)
    d1, d4, d6 = (_D1_VAL, _D4_VAL, _D6_VAL)
    c1 = _cos(q1)
    s1 = _sin(q1)
    c2 = _cos(q2)
    s2 = _sin(q2)
    q23 = q2 + q3
    c23 = _cos(q23)
    s23 = _sin(q23)
    c4 = _cos(q4)
    s4 = _sin(q4)
    c5 = _cos(q5)
    s5 = _sin(q5)
    s5_c4 = s5 * c4
    w = a1 + a2 * c2 + d4 * s23
    h_mid = c23 * s5_c4 + s23 * c5
    s_lat = s5 * s4
    w_d6_h = w + d6 * h_mid
    d6_s_lat = d6 * s_lat
    p[:, 0] = c1 * w_d6_h + s1 * d6_s_lat
    p[:, 1] = s1 * w_d6_h - c1 * d6_s_lat
    p[:, 2] = d1 + a2 * s2 - d4 * c23 + d6 * (s23 * s5_c4 - c23 * c5)
    return p

def rotmat_to_quat_batch(R_batch, _asarray=np.asarray, _f64=np.float64, _empty=np.empty, _isfinite=np.isfinite, _where=np.where, _any=np.any, _sqrt=np.sqrt, _maximum=np.maximum):
    """(N, 3, 3) ma trận quay -> (N, 4) Quaternion đơn vị [w, x, y, z] chuẩn hóa (Round..."""
    R = R_batch if isinstance(R_batch, np.ndarray) and R_batch.dtype == _f64 else _asarray(R_batch, dtype=_f64)
    if R.ndim == 2:
        R = R[None, :, :]
    N = len(R)
    if N == 0:
        return _empty((0, 4), dtype=_f64)
    if not bool(_isfinite(R).all()):
        R = _where(_isfinite(R), R, 0.0)
    quats = _empty((N, 4), dtype=_f64)
    t0 = R[:, 0, 0]
    t1 = R[:, 1, 1]
    t2 = R[:, 2, 2]
    tr = t0 + t1 + t2
    mask0 = tr > 0.0
    if _any(mask0):
        s0 = 2.0 * _sqrt(_maximum(1.0 + tr[mask0], 1e-30))
        quats[mask0, 0] = 0.25 * s0
        quats[mask0, 1] = (R[mask0, 2, 1] - R[mask0, 1, 2]) / s0
        quats[mask0, 2] = (R[mask0, 0, 2] - R[mask0, 2, 0]) / s0
        quats[mask0, 3] = (R[mask0, 1, 0] - R[mask0, 0, 1]) / s0
    mask1 = ~mask0 & (t0 >= t1) & (t0 >= t2)
    if _any(mask1):
        s1 = 2.0 * _sqrt(_maximum(1.0 + t0[mask1] - t1[mask1] - t2[mask1], 1e-30))
        quats[mask1, 0] = (R[mask1, 2, 1] - R[mask1, 1, 2]) / s1
        quats[mask1, 1] = 0.25 * s1
        quats[mask1, 2] = (R[mask1, 0, 1] + R[mask1, 1, 0]) / s1
        quats[mask1, 3] = (R[mask1, 0, 2] + R[mask1, 2, 0]) / s1
    mask2 = ~mask0 & ~mask1 & (t1 >= t2)
    if _any(mask2):
        s2 = 2.0 * _sqrt(_maximum(1.0 + t1[mask2] - t0[mask2] - t2[mask2], 1e-30))
        quats[mask2, 0] = (R[mask2, 0, 2] - R[mask2, 2, 0]) / s2
        quats[mask2, 1] = (R[mask2, 0, 1] + R[mask2, 1, 0]) / s2
        quats[mask2, 2] = 0.25 * s2
        quats[mask2, 3] = (R[mask2, 1, 2] + R[mask2, 2, 1]) / s2
    mask3 = ~mask0 & ~mask1 & ~mask2
    if _any(mask3):
        s3 = 2.0 * _sqrt(_maximum(1.0 + t2[mask3] - t0[mask3] - t1[mask3], 1e-30))
        quats[mask3, 0] = (R[mask3, 1, 0] - R[mask3, 0, 1]) / s3
        quats[mask3, 1] = (R[mask3, 0, 2] + R[mask3, 2, 0]) / s3
        quats[mask3, 2] = (R[mask3, 1, 2] + R[mask3, 2, 1]) / s3
        quats[mask3, 3] = 0.25 * s3
    norms = np.linalg.norm(quats, axis=1, keepdims=True)
    deg = ~(norms[:, 0] > 1e-30)
    if _any(deg):
        quats[deg] = (1.0, 0.0, 0.0, 0.0)
        norms[deg, 0] = 1.0
    quats /= norms
    return quats

def quat_to_rotmat_batch(quats, _asarray=np.asarray, _f64=np.float64, _empty=np.empty, _isfinite=np.isfinite, _where=np.where, _any=np.any):
    """(N, 4) Quaternion [w, x, y, z] -> (N, 3, 3) ma trận quay trực giao SO(3) (Round 21)."""
    Q = quats if isinstance(quats, np.ndarray) and quats.dtype == _f64 else _asarray(quats, dtype=_f64)
    if Q.ndim == 1:
        Q = Q[None, :]
    N = len(Q)
    if N == 0:
        return _empty((0, 3, 3), dtype=_f64)
    if not bool(_isfinite(Q).all()):
        Q = _where(_isfinite(Q), Q, 0.0)
    norms = np.linalg.norm(Q, axis=1, keepdims=True)
    deg = ~(norms[:, 0] > 1e-150)
    if _any(deg):
        Q = Q.copy()
        Q[deg] = (1.0, 0.0, 0.0, 0.0)
        norms = _where(deg[:, None], 1.0, norms)
    Q = Q / norms
    w = Q[:, 0]
    x = Q[:, 1]
    y = Q[:, 2]
    z = Q[:, 3]
    R = _empty((N, 3, 3), dtype=_f64)
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    R[:, 0, 0] = 1.0 - 2.0 * (yy + zz)
    R[:, 0, 1] = 2.0 * (xy - wz)
    R[:, 0, 2] = 2.0 * (xz + wy)
    R[:, 1, 0] = 2.0 * (xy + wz)
    R[:, 1, 1] = 1.0 - 2.0 * (xx + zz)
    R[:, 1, 2] = 2.0 * (yz - wx)
    R[:, 2, 0] = 2.0 * (xz - wy)
    R[:, 2, 1] = 2.0 * (yz + wx)
    R[:, 2, 2] = 1.0 - 2.0 * (xx + yy)
    return R

def slerp_batch(q0, q1, t_fraction):
    """Nội suy cầu Spherical Linear Interpolation (SLERP) cho quaternion (Round 21)."""
    Q0 = np.asarray(q0, dtype=np.float64)
    Q1 = np.asarray(q1, dtype=np.float64)
    if Q0.ndim == 1:
        Q0 = Q0[None, :]
    if Q1.ndim == 1:
        Q1 = Q1[None, :]
    t = np.asarray(t_fraction, dtype=np.float64)
    if t.ndim == 0:
        N = max(len(Q0), len(Q1))
        t = np.full(N, float(t))
    else:
        N = max(len(Q0), len(Q1), len(t))
        if len(t) != N:
            t = np.full(N, float(t[0])) if len(t) == 1 else np.tile(t, (N + len(t) - 1) // len(t))[:N]
    if N == 0:
        return np.empty((0, 4), dtype=np.float64)
    if len(Q0) != N:
        Q0 = np.tile(Q0, (N, 1))
    if len(Q1) != N:
        Q1 = np.tile(Q1, (N, 1))
    if not bool(np.isfinite(Q0).all()):
        Q0 = np.where(np.isfinite(Q0), Q0, 0.0)
    if not bool(np.isfinite(Q1).all()):
        Q1 = np.where(np.isfinite(Q1), Q1, 0.0)
    n0 = np.linalg.norm(Q0, axis=1, keepdims=True)
    deg0 = ~(n0[:, 0] > 1e-150)
    if np.any(deg0):
        Q0 = Q0.copy()
        Q0[deg0] = (1.0, 0.0, 0.0, 0.0)
        n0 = np.where(deg0[:, None], 1.0, n0)
    Q0_n = Q0 / n0
    n1 = np.linalg.norm(Q1, axis=1, keepdims=True)
    deg1 = ~(n1[:, 0] > 1e-150)
    if np.any(deg1):
        Q1 = Q1.copy()
        Q1[deg1] = (1.0, 0.0, 0.0, 0.0)
        n1 = np.where(deg1[:, None], 1.0, n1)
    Q1_n = Q1 / n1
    dot_raw = np.sum(Q0_n * Q1_n, axis=1, keepdims=True)
    neg_mask = dot_raw[:, 0] < 0.0
    Q1_adj = Q1_n.copy()
    if np.any(neg_mask):
        Q1_adj[neg_mask] = -Q1_adj[neg_mask]
    dot = np.clip(np.abs(dot_raw), 0.0, 1.0)
    theta_0 = np.arccos(dot)
    sin_theta_0 = np.sin(theta_0)
    linear_mask = sin_theta_0[:, 0] < 1e-06
    t_col = t[:, None]
    s0 = np.empty_like(t_col)
    s1 = np.empty_like(t_col)
    if np.any(linear_mask):
        tl = t_col[linear_mask]
        om_t = 1.0 - tl
        th2 = theta_0[linear_mask] * theta_0[linear_mask]
        s0[linear_mask] = om_t * (1.0 + tl * (1.0 + om_t) * th2 * (1.0 / 6.0))
        s1[linear_mask] = tl * (1.0 + om_t * (1.0 + tl) * th2 * (1.0 / 6.0))
    non_lin = ~linear_mask
    if np.any(non_lin):
        theta = theta_0[non_lin] * t_col[non_lin]
        denom_sin = sin_theta_0[non_lin]
        s0[non_lin] = np.sin(theta_0[non_lin] - theta) / denom_sin
        s1[non_lin] = np.sin(theta) / denom_sin
    Q_res = s0 * Q0_n + s1 * Q1_adj
    n_res = np.linalg.norm(Q_res, axis=1, keepdims=True)
    deg_res = ~(n_res[:, 0] > 1e-15)
    if np.any(deg_res):
        qd = Q0_n[deg_res]
        ortho = np.stack([-qd[:, 1], qd[:, 0], -qd[:, 3], qd[:, 2]], axis=1)
        ortho /= np.maximum(np.linalg.norm(ortho, axis=1, keepdims=True), 1e-30)
        Q_res[deg_res] = ortho
        n_res[deg_res, 0] = 1.0
    Q_res /= n_res
    return Q_res

def yoshikawa_manipulability_batch(Q_rad, J_batch=None, out=None, _asarray=np.asarray, _f64=np.float64, _empty=np.empty, _all=np.all, _isfinite=np.isfinite, _where=np.where, _abs=np.abs):
    """Tính toán chỉ số khả năng thao tác Yoshikawa w = |det(J)| cho N tư thế (Round 21)."""
    if J_batch is None:
        J_batch = jacobian_batch(Q_rad)
    J_arr = J_batch if isinstance(J_batch, np.ndarray) and J_batch.dtype == _f64 else _asarray(J_batch, dtype=_f64)
    N = len(J_arr)
    w = out if out is not None else _empty(N, dtype=_f64)
    if N == 0:
        return w
    finite_mask = _all(_isfinite(J_arr), axis=(1, 2))
    J_safe = _where(finite_mask[:, None, None], J_arr, 0.0)
    dets = _abs(np.linalg.det(J_safe))
    w[:] = _where(finite_mask, dets, 0.0)
    return w

def fk_all_joints_batch(Q_rad, out=None, return_transforms=False, _asarray=np.asarray, _f64=np.float64, _zeros=np.zeros, _cos=np.cos, _sin=np.sin, _matmul=np.matmul):
    """Batch Full-Link Chain Kinematics (Round 22)."""
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == _f64 else _asarray(Q_rad, dtype=_f64)
    if Q_arr.ndim == 1:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    if return_transforms:
        F_all = out if out is not None else _zeros((N, 7, 4, 4), dtype=_f64)
        for k in range(4):
            F_all[:, 0, k, k] = 1.0
        T_curr = _zeros((N, 4, 4), dtype=_f64)
        for k in range(4):
            T_curr[:, k, k] = 1.0
        Ai = _zeros((N, 4, 4), dtype=_f64)
        Ai[:, 3, 3] = 1.0
        for i in range(6):
            c = _cos(Q_arr[:, i])
            s = _sin(Q_arr[:, i])
            ca = _CA[i]
            sa = _SA[i]
            a_val = _A[i]
            d_val = _D[i]
            Ai[:, 0, 0] = c
            Ai[:, 0, 1] = -s * ca
            Ai[:, 0, 2] = s * sa
            Ai[:, 0, 3] = a_val * c
            Ai[:, 1, 0] = s
            Ai[:, 1, 1] = c * ca
            Ai[:, 1, 2] = -c * sa
            Ai[:, 1, 3] = a_val * s
            Ai[:, 2, 0] = 0.0
            Ai[:, 2, 1] = sa
            Ai[:, 2, 2] = ca
            Ai[:, 2, 3] = d_val
            T_curr = _matmul(T_curr, Ai)
            F_all[:, i + 1] = T_curr
        return F_all
    pts_all = out if out is not None else _zeros((N, 7, 3), dtype=_f64)
    pts_all[:, 0, :] = 0.0
    T_curr = _zeros((N, 4, 4), dtype=_f64)
    for k in range(4):
        T_curr[:, k, k] = 1.0
    Ai = _zeros((N, 4, 4), dtype=_f64)
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c = _cos(Q_arr[:, i])
        s = _sin(Q_arr[:, i])
        ca = _CA[i]
        sa = _SA[i]
        a_val = _A[i]
        d_val = _D[i]
        Ai[:, 0, 0] = c
        Ai[:, 0, 1] = -s * ca
        Ai[:, 0, 2] = s * sa
        Ai[:, 0, 3] = a_val * c
        Ai[:, 1, 0] = s
        Ai[:, 1, 1] = c * ca
        Ai[:, 1, 2] = -c * sa
        Ai[:, 1, 3] = a_val * s
        Ai[:, 2, 0] = 0.0
        Ai[:, 2, 1] = sa
        Ai[:, 2, 2] = ca
        Ai[:, 2, 3] = d_val
        T_curr = _matmul(T_curr, Ai)
        pts_all[:, i + 1, :] = T_curr[:, :3, 3]
    return pts_all

def se3_inverse_batch(T_batch, out=None, refine_ortho=True, _asarray=np.asarray, _f64=np.float64, _zeros=np.zeros, _transpose=np.transpose, _matmul=np.matmul):
    """Compensated Fast SE(3) Rigid-Body Inverse for N Homogeneous Transforms (Round 24)."""
    T = T_batch if isinstance(T_batch, np.ndarray) and T_batch.dtype == _f64 else _asarray(T_batch, dtype=_f64)
    is_single = T.ndim == 2
    if is_single:
        T = T[None, :, :]
    N = len(T)
    T_inv = out if out is not None else _zeros((N, 4, 4), dtype=_f64)
    R = T[:, :3, :3]
    Rt = _transpose(R, (0, 2, 1))
    p = T[:, :3, 3:4]
    if refine_ortho:
        p_inv0 = -_matmul(Rt, p)
        res_e = _matmul(R, p_inv0) + p
        p_inv = p_inv0 - _matmul(Rt, res_e)
        T_inv[:, :3, 3:4] = p_inv
    else:
        T_inv[:, :3, 3:4] = -_matmul(Rt, p)
    T_inv[:, :3, :3] = Rt
    T_inv[:, 3, 3] = 1.0
    return T_inv[0] if is_single else T_inv

def se3_error_batch(T_actual, T_desired, _asarray=np.asarray, _f64=np.float64, _transpose=np.transpose, _matmul=np.matmul, _clip=np.clip, _arccos=np.arccos, _max=np.max):
    """Tính toán sai số tư thế Đề-các và góc quay Lie SE(3) hàng loạt (Round 23)."""
    Ta = T_actual if isinstance(T_actual, np.ndarray) and T_actual.dtype == _f64 else _asarray(T_actual, dtype=_f64)
    Td = T_desired if isinstance(T_desired, np.ndarray) and T_desired.dtype == _f64 else _asarray(T_desired, dtype=_f64)
    if Ta.ndim == 2:
        Ta = Ta[None, :, :]
    if Td.ndim == 2:
        Td = Td[None, :, :]
    dp = Td[:, :3, 3] - Ta[:, :3, 3]
    pos_err = np.linalg.norm(dp, axis=1)
    Ra_t = _transpose(Ta[:, :3, :3], (0, 2, 1))
    R_err = _matmul(Ra_t, Td[:, :3, :3])
    traces = R_err[:, 0, 0] + R_err[:, 1, 1] + R_err[:, 2, 2]
    cos_angles = _clip((traces - 1.0) * 0.5, -1.0, 1.0)
    rot_err = _arccos(cos_angles)
    return {'pos_error': pos_err, 'rot_error_rad': rot_err, 'max_pos_err': float(_max(pos_err)) if len(pos_err) > 0 else 0.0, 'max_rot_err': float(_max(rot_err)) if len(rot_err) > 0 else 0.0}

_DT_FLOOR_S = 1e-4


def _time_steps(dt, times, N):
    """Bước thời gian (N-1,) từ dt vô hướng, mảng dt (N-1,) hoặc mốc thời gian times (N,); kẹp sàn chống chia 0."""
    if times is not None:
        t = np.asarray(times, dtype=np.float64).ravel()
        if t.shape != (N,) or not np.all(np.isfinite(t)):
            raise ValueError('Mảng thời gian times phải có đúng N giá trị hữu hạn')
        h = np.diff(t)
    elif np.ndim(dt) == 0:
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('Chu kỳ dt tính vận tốc/gia tốc Descartes phải là số dương hữu hạn')
        return None, dt
    else:
        h = np.asarray(dt, dtype=np.float64).ravel()
        if h.shape == (N,):
            h = h[1:]
        if h.shape != (max(N - 1, 0),) or not np.all(np.isfinite(h)):
            raise ValueError('Mảng dt phải có N-1 (hoặc N) giá trị hữu hạn')
    if np.any(h < 0.0):
        raise ValueError('Mốc thời gian Descartes phải không giảm')
    return np.maximum(h, _DT_FLOOR_S), None


def _ddt_apply(J, X, h, dt):
    """(dJ/dt)·X theo sai phân trung tâm/biên, không cấp phát dJ (N,6,6)."""
    N = len(J)
    out = np.zeros((N, J.shape[1]), dtype=np.float64)
    if N < 2:
        return out
    if h is None:
        h = np.full(N - 1, dt, dtype=np.float64)
    if N > 2:
        out[1:-1] = np.einsum('nij,nj->ni', J[2:], X[1:-1])
        out[1:-1] -= np.einsum('nij,nj->ni', J[:-2], X[1:-1])
        out[1:-1] /= (h[1:] + h[:-1])[:, None]
    out[0] = (J[1] - J[0]) @ X[0] / h[0]
    out[-1] = (J[-1] - J[-2]) @ X[-1] / h[-1]
    return out


def cumulative_arc_length(P, out=None, _asarray=np.asarray, _f64=np.float64, _zeros=np.zeros, _empty=np.empty, _sqrt=np.sqrt, _diff=np.diff, _abs=np.abs, _cumsum=np.cumsum):
    """Độ dài cung tích lũy Descartes (trả chính xác 0.0 khi đứng yên, không cộng sàn 1e-12 giả)."""
    pts = P if isinstance(P, np.ndarray) and P.dtype == _f64 else _asarray(P, dtype=_f64)
    N = len(pts)
    if N < 2:
        res = out if out is not None else _zeros(N, dtype=_f64)
        if out is not None and N == 1:
            res[0] = 0.0
        return res
    if pts.ndim == 2 and pts.shape[1] == 3:
        dx = pts[1:, 0] - pts[:-1, 0]
        dy = pts[1:, 1] - pts[:-1, 1]
        dz = pts[1:, 2] - pts[:-1, 2]
        ds = _sqrt(dx * dx + dy * dy + dz * dz)
    elif pts.ndim > 1:
        ds = np.linalg.norm(_diff(pts, axis=0), axis=1)
    else:
        ds = _abs(_diff(pts))
    res = out if out is not None else _empty(N, dtype=_f64)
    res[0] = 0.0
    _cumsum(ds, out=res[1:])
    return res


def _ddt_rows(X, h, dt):
    """dX/dt (N,k) theo sai phân trung tâm/biên với lưới thời gian đều hoặc không đều."""
    N = len(X)
    out = np.zeros_like(X)
    if N < 2:
        return out
    if h is None:
        inv_dt = 1.0 / dt
        if N > 2:
            out[1:-1] = (X[2:] - X[:-2]) * (0.5 * inv_dt)
        out[0] = (X[1] - X[0]) * inv_dt
        out[-1] = (X[-1] - X[-2]) * inv_dt
        return out
    if N > 2:
        out[1:-1] = (X[2:] - X[:-2]) / (h[1:] + h[:-1])[:, None]
    out[0] = (X[1] - X[0]) / h[0]
    out[-1] = (X[-1] - X[-2]) / h[-1]
    return out


def cartesian_vel_acc_batch(Q_rad, Qd_rad=None, Qdd_rad=None, dt=0.03, times=None):
    """Analytic/Numeric Batch Cartesian Velocity & Acceleration (Round 23 / Round 59 lưới dt không đều, chống dt=0)."""
    Q = np.asarray(Q_rad, dtype=np.float64)
    if Q.ndim == 1:
        Q = Q[None, :]
    if Q.shape[1:] != (6,):
        raise ValueError('Q_rad phải có kích thước (N, 6)')
    N = len(Q)
    h, dt_s = _time_steps(dt, times, N)
    if Qd_rad is None:
        P = fk_batch(Q)
        s = cumulative_arc_length(P)
        v_lin = _ddt_rows(P, h, dt_s)
        a_lin = _ddt_rows(v_lin, h, dt_s)
        speed = np.sqrt(v_lin[:, 0] * v_lin[:, 0] + v_lin[:, 1] * v_lin[:, 1] + v_lin[:, 2] * v_lin[:, 2])
        accel_norm = np.sqrt(a_lin[:, 0] * a_lin[:, 0] + a_lin[:, 1] * a_lin[:, 1] + a_lin[:, 2] * a_lin[:, 2])
        return {'pos': P, 'arc_length': s, 'linear_vel': v_lin, 'linear_acc': a_lin, 'speed': speed, 'accel_norm': accel_norm}
    Qd = np.asarray(Qd_rad, dtype=np.float64)
    if Qd.ndim == 1:
        Qd = Qd[None, :]
    if Q.shape != Qd.shape:
        raise ValueError('Q_rad và Qd_rad phải cùng kích thước (N, 6)')
    if Qdd_rad is None:
        Qdd = _ddt_rows(Qd, h, dt_s)
    else:
        Qdd = np.asarray(Qdd_rad, dtype=np.float64)
        if Qdd.ndim == 1:
            Qdd = Qdd[None, :]
    J = jacobian_batch(Q)
    V = np.einsum('nij,nj->ni', J, Qd)
    v_lin = V[:, :3]
    v_ang = V[:, 3:]
    acc_cart = np.einsum('nij,nj->ni', J, Qdd)
    acc_cart += _ddt_apply(J, Qd, h, dt_s)
    a_lin = acc_cart[:, :3]
    a_ang = acc_cart[:, 3:]
    return {'linear_vel': v_lin, 'angular_vel': v_ang, 'linear_acc': a_lin, 'angular_acc': a_ang, 'speed': np.linalg.norm(v_lin, axis=1), 'accel_norm': np.linalg.norm(a_lin, axis=1)}

def fast_euclidean_distance_batch(P1, P2, out=None, _asarray=np.asarray, _f64=np.float64, _empty=np.empty, _square=np.square, _maximum=np.maximum, _sqrt=np.sqrt):
    """Fast Vectorized 3D Euclidean Distance Profiler (Round 25)."""
    P1_arr = P1 if isinstance(P1, np.ndarray) and P1.dtype == _f64 else _asarray(P1, dtype=_f64)
    P2_arr = P2 if isinstance(P2, np.ndarray) and P2.dtype == _f64 else _asarray(P2, dtype=_f64)
    if P1_arr.ndim == 1:
        P1_arr = P1_arr[None, :]
    if P2_arr.ndim == 1:
        P2_arr = P2_arr[None, :]
    N = len(P1_arr)
    if len(P2_arr) != N and len(P2_arr) != 1:
        raise ValueError(f'Kích thước không tương thích: {P1_arr.shape} vs {P2_arr.shape}')
    if out is None:
        out = _empty(N, dtype=_f64)
    elif out.shape != (N,):
        raise ValueError(f'out array phải có shape ({N},)')
    dx = P1_arr[:, 0] - P2_arr[:, 0]
    dy = P1_arr[:, 1] - P2_arr[:, 1]
    dz = P1_arr[:, 2] - P2_arr[:, 2]
    _square(dx, out=out)
    out += dy * dy
    out += dz * dz
    _maximum(out, 0.0, out=out)
    _sqrt(out, out=out)
    return out

def manipulability_ellipsoid_batch(J_batch, _asarray=np.asarray, _f64=np.float64, _matmul=np.matmul, _swapaxes=np.swapaxes, _sqrt=np.sqrt, _maximum=np.maximum, _clip=np.clip, _arccos=np.arccos, _cos=np.cos, _stack=np.stack, _sort=np.sort, _two_thirds_pi=2.0 * math.pi / 3.0):
    """Vectorized Closed-Form Cardano Manipulability Ellipsoid Principal Axes Extraction..."""
    J = J_batch if isinstance(J_batch, np.ndarray) and J_batch.dtype == _f64 else _asarray(J_batch, dtype=_f64)
    if J.ndim != 3 or J.shape[1] < 3 or J.shape[2] != 6:
        raise ValueError('J_batch phải có shape (N, 6, 6) hoặc (N, 3, 6)')
    J_v = J[:, :3, :]
    B = _matmul(J_v, _swapaxes(J_v, 1, 2))
    b00, b11, b22 = (B[:, 0, 0], B[:, 1, 1], B[:, 2, 2])
    b01, b02, b12 = (B[:, 0, 1], B[:, 0, 2], B[:, 1, 2])
    q = (b00 + b11 + b22) * (1.0 / 3.0)
    m00, m11, m22 = (b00 - q, b11 - q, b22 - q)
    p2 = (m00 * m00 + m11 * m11 + m22 * m22 + 2.0 * (b01 * b01 + b02 * b02 + b12 * b12)) * (1.0 / 6.0)
    p = _sqrt(_maximum(p2, 1e-24))
    det_m = m00 * (m11 * m22 - b12 * b12) - b01 * (b01 * m22 - b12 * b02) + b02 * (b01 * b12 - m11 * b02)
    r = det_m / (2.0 * p * p * p)
    r = _clip(r, -1.0, 1.0)
    phi = _arccos(r) * (1.0 / 3.0)
    lam1 = q + 2.0 * p * _cos(phi)
    lam3 = q + 2.0 * p * _cos(phi + _two_thirds_pi)
    lam2 = 3.0 * q - lam1 - lam3
    lams = _stack([lam1, lam2, lam3], axis=1)
    lams = _sort(lams, axis=1)[:, ::-1]
    lams = _maximum(lams, 0.0)
    sigmas = _sqrt(lams)
    vol_w = sigmas[:, 0] * sigmas[:, 1] * sigmas[:, 2]
    anisotropy = sigmas[:, 0] / _maximum(sigmas[:, 2], 1e-09)
    return {'axes': sigmas, 'volume_index': vol_w, 'anisotropy': anisotropy}

def fk_and_jacobian_batch(Q_rad, out_fk=None, out_j=None):
    """Fast Precomputed Trigonometric Table / Vectorized sincos Reuse FK + Jacobian (Rou..."""
    Q_arr = np.asarray(Q_rad, dtype=np.float64)
    if Q_arr.ndim == 1:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    sin_Q = np.sin(Q_arr)
    cos_Q = np.cos(Q_arr)
    J = out_j if out_j is not None and out_j.shape == (N, 6, 6) else np.zeros((N, 6, 6), dtype=np.float64)
    T_curr = np.zeros((N, 4, 4), dtype=np.float64)
    T_curr[:, 0, 0] = 1.0
    T_curr[:, 1, 1] = 1.0
    T_curr[:, 2, 2] = 1.0
    T_curr[:, 3, 3] = 1.0
    z_list = [np.tile(_Z0_UNIT, (N, 1))]
    p_list = [np.tile(_P0_ZERO, (N, 1))]
    Ai = np.zeros((N, 4, 4), dtype=np.float64)
    Ai[:, 3, 3] = 1.0
    for i in range(6):
        c = cos_Q[:, i]
        s = sin_Q[:, i]
        ca = _CA_ARR[i]
        sa = _SA_ARR[i]
        a_val = _A_ARR[i]
        d_val = _D_ARR[i]
        Ai[:, 0, 0] = c
        Ai[:, 0, 1] = -s * ca
        Ai[:, 0, 2] = s * sa
        Ai[:, 0, 3] = a_val * c
        Ai[:, 1, 0] = s
        Ai[:, 1, 1] = c * ca
        Ai[:, 1, 2] = -c * sa
        Ai[:, 1, 3] = a_val * s
        Ai[:, 2, 0] = 0.0
        Ai[:, 2, 1] = sa
        Ai[:, 2, 2] = ca
        Ai[:, 2, 3] = d_val
        if i == 0:
            T_curr = Ai.copy()
        else:
            T_curr = np.matmul(T_curr, Ai)
        if i < 5:
            z_list.append(T_curr[:, :3, 2].copy())
            p_list.append(T_curr[:, :3, 3].copy())
    p6 = T_curr[:, :3, 3]
    if out_fk is not None and out_fk.shape == (N, 3):
        out_fk[:] = p6
        p = out_fk
    else:
        p = p6
    for i in range(6):
        zi = z_list[i]
        pi = p_list[i]
        r = p6 - pi
        J[:, 0, i] = zi[:, 1] * r[:, 2] - zi[:, 2] * r[:, 1]
        J[:, 1, i] = zi[:, 2] * r[:, 0] - zi[:, 0] * r[:, 2]
        J[:, 2, i] = zi[:, 0] * r[:, 1] - zi[:, 1] * r[:, 0]
        J[:, 3:, i] = zi
    return (p, J)

def manipulability_gradient_batch(Q_rad, out=None, workspace=None):
    """Vectorized Analytical Manipulability Gradient (Round 27)."""
    Q_arr = np.asarray(Q_rad, dtype=np.float64)
    is_single = Q_arr.ndim == 1
    if is_single:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    ws = workspace if workspace is not None and workspace.get('N', 0) >= N and ('z' in workspace) else create_kinematics_workspace(N, with_jacobian=True)
    J = jacobian_batch(Q_arr, workspace=ws)
    w = yoshikawa_manipulability_batch(Q_arr, J_batch=J)
    z = ws['z']
    J_v = J[:, :3, :]
    J_w = J[:, 3:, :]
    J_inv = np.linalg.pinv(J)
    grad = out if out is not None and out.shape == (N, 6) else np.empty((N, 6), dtype=np.float64)
    dJ_dqk = np.zeros((N, 6, 6), dtype=np.float64)
    for k in range(6):
        zk = z[k]
        for j in range(6):
            if k <= j:
                dJ_dqk[:, :3, j] = np.cross(zk, J_v[:, :, j])
                dJ_dqk[:, 3:, j] = np.cross(zk, J_w[:, :, j])
            else:
                zj = z[j]
                dJ_dqk[:, :3, j] = np.cross(zj, J_v[:, :, k])
                dJ_dqk[:, 3:, j] = 0.0
        tr_val = np.einsum('nij,nji->n', J_inv, dJ_dqk)
        grad[:, k] = w * tr_val
    return grad[0] if is_single else grad
_COLLISION_PAIRS = ((0, 3), (0, 4), (0, 5), (0, 6), (1, 4), (1, 5), (1, 6), (2, 5), (2, 6), (3, 6))

def check_workspace_and_self_collision_batch(Q_rad, r_min=150.0, r_max=850.0, z_min=-50.0, z_max=900.0, min_link_clearance=60.0, out=None, workspace=None, _asarray=np.asarray, _f64=np.float64, _sum=np.sum, _sqrt=np.sqrt, _maximum=np.maximum, _empty=np.empty, _min=np.min, _pairs=_COLLISION_PAIRS):
    """Vectorized Workspace Boundary & 6-DOF Inter-Link Self-Collision Checker (Round 28)."""
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == _f64 else _asarray(Q_rad, dtype=_f64)
    is_single = Q_arr.ndim == 1
    if is_single:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    pts_all = fk_all_joints_batch(Q_arr, return_transforms=False)
    p_tcp = pts_all[:, 6, :]
    r_sq = _sum(p_tcp * p_tcp, axis=1)
    tcp_radius = _sqrt(_maximum(r_sq, 0.0))
    r_min_sq = float(r_min) ** 2
    r_max_sq = float(r_max) ** 2
    z_tcp = p_tcp[:, 2]
    in_ws = (r_sq >= r_min_sq) & (r_sq <= r_max_sq) & (z_tcp >= float(z_min)) & (z_tcp <= float(z_max))
    num_pairs = len(_pairs)
    d_sq_matrix = _empty((num_pairs, N), dtype=_f64)
    for idx, (p1, p2) in enumerate(_pairs):
        delta = pts_all[:, p1, :] - pts_all[:, p2, :]
        d_sq_matrix[idx] = _sum(delta * delta, axis=1)
    min_d_sq = _min(d_sq_matrix, axis=0)
    min_clearance = _sqrt(_maximum(min_d_sq, 0.0))
    no_coll = min_clearance >= float(min_link_clearance)
    is_safe = in_ws & no_coll
    if is_single:
        return {'is_safe': bool(is_safe[0]), 'in_workspace': bool(in_ws[0]), 'no_self_collision': bool(no_coll[0]), 'min_clearance_mm': float(min_clearance[0]), 'tcp_radius_mm': float(tcp_radius[0])}
    return {'is_safe': is_safe, 'in_workspace': in_ws, 'no_self_collision': no_coll, 'min_clearance_mm': min_clearance, 'tcp_radius_mm': tcp_radius}

def jacobian_isotropy_and_condition_batch(Q_rad, out=None, workspace=None, _asarray=np.asarray, _f64=np.float64, _tile=np.tile, _empty=np.empty, _cross=np.cross, _matmul=np.matmul, _maximum=np.maximum, _sqrt=np.sqrt, _z0_u=_Z0_UNIT, _p0_z=_P0_ZERO):
    """Bộ giải batch giá trị kỳ dị & chỉ số đẳng hướng Jacobian (Round 29)."""
    Q_arr = Q_rad if isinstance(Q_rad, np.ndarray) and Q_rad.dtype == _f64 else _asarray(Q_rad, dtype=_f64)
    is_single = Q_arr.ndim == 1
    if is_single:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    transforms = fk_all_joints_batch(Q_arr, return_transforms=True)
    pts_all = transforms[:, :, :3, 3]
    pw = pts_all[:, 4, :]
    z0 = _tile(_z0_u, (N, 1))
    p0 = _tile(_p0_z, (N, 1))
    z1 = transforms[:, 1, :3, 2]
    p1 = pts_all[:, 1, :]
    z2 = transforms[:, 2, :3, 2]
    p2 = pts_all[:, 2, :]
    z3 = transforms[:, 3, :3, 2]
    z4 = transforms[:, 4, :3, 2]
    z5 = transforms[:, 5, :3, 2]
    J11 = _empty((N, 3, 3), dtype=_f64)
    J11[:, :, 0] = _cross(z0, pw - p0)
    J11[:, :, 1] = _cross(z1, pw - p1)
    J11[:, :, 2] = _cross(z2, pw - p2)
    J22 = _empty((N, 3, 3), dtype=_f64)
    J22[:, :, 0] = z3
    J22[:, :, 1] = z4
    J22[:, :, 2] = z5
    G11 = _matmul(J11, J11.swapaxes(-1, -2))
    eig_pos = np.linalg.eigvalsh(G11)
    eig_pos = _maximum(eig_pos, 0.0)
    s_pos = _sqrt(eig_pos)[:, ::-1]
    G22 = _matmul(J22, J22.swapaxes(-1, -2))
    eig_rot = np.linalg.eigvalsh(G22)
    eig_rot = _maximum(eig_rot, 0.0)
    s_rot = _sqrt(eig_rot)[:, ::-1]
    eps = 1e-12
    iso_pos = s_pos[:, 2] / _maximum(s_pos[:, 0], eps)
    cond_pos = s_pos[:, 0] / _maximum(s_pos[:, 2], eps)
    iso_rot = s_rot[:, 2] / _maximum(s_rot[:, 0], eps)
    cond_rot = s_rot[:, 0] / _maximum(s_rot[:, 2], eps)
    J_full = jacobian_batch(Q_arr, workspace=workspace)
    G_full = _matmul(J_full, J_full.swapaxes(-1, -2))
    eig_6x6 = np.linalg.eigvalsh(G_full)
    eig_6x6 = _maximum(eig_6x6, 0.0)
    s_6x6 = _sqrt(eig_6x6)[:, ::-1]
    iso_6x6 = s_6x6[:, 5] / _maximum(s_6x6[:, 0], eps)
    cond_6x6 = s_6x6[:, 0] / _maximum(s_6x6[:, 5], eps)
    if is_single:
        return {'singular_values_pos': s_pos[0], 'singular_values_rot': s_rot[0], 'isotropy_pos': float(iso_pos[0]), 'condition_pos': float(cond_pos[0]), 'isotropy_rot': float(iso_rot[0]), 'condition_rot': float(cond_rot[0]), 'singular_values_6x6': s_6x6[0], 'isotropy_6x6': float(iso_6x6[0]), 'condition_6x6': float(cond_6x6[0]), 'J11': J11[0], 'J22': J22[0]}
    return {'singular_values_pos': s_pos, 'singular_values_rot': s_rot, 'isotropy_pos': iso_pos, 'condition_pos': cond_pos, 'isotropy_rot': iso_rot, 'condition_rot': cond_rot, 'singular_values_6x6': s_6x6, 'isotropy_6x6': iso_6x6, 'condition_6x6': cond_6x6, 'J11': J11, 'J22': J22}

def fk_dual_quaternion_batch(Q_rad, out=None, return_all_links=False):
    """Vectorized Dual-Quaternion SE(3) Forward Kinematics Chain Batch (Round 30)."""
    Q_arr = np.asarray(Q_rad, dtype=np.float64)
    is_single = Q_arr.ndim == 1
    if is_single:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)

    def _quat_mul(q1, q2):
        w1, x1, y1, z1 = (q1[:, 0], q1[:, 1], q1[:, 2], q1[:, 3])
        w2, x2, y2, z2 = (q2[:, 0], q2[:, 1], q2[:, 2], q2[:, 3])
        return np.column_stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])

    def _dq_mul(dq1, dq2):
        r1, d1 = (dq1[:, :4], dq1[:, 4:])
        r2, d2 = (dq2[:, :4], dq2[:, 4:])
        r = _quat_mul(r1, r2)
        d = _quat_mul(r1, d2) + _quat_mul(d1, r2)
        return np.column_stack([r, d])

    def _dq_to_pos_rot(dq):
        r, d = (dq[:, :4], dq[:, 4:])
        r_conj = np.column_stack([r[:, 0], -r[:, 1], -r[:, 2], -r[:, 3]])
        t_quat = 2.0 * _quat_mul(d, r_conj)
        pos = t_quat[:, 1:4]
        w, x, y, z = (r[:, 0], r[:, 1], r[:, 2], r[:, 3])
        rot = np.empty((len(dq), 3, 3), dtype=np.float64)
        rot[:, 0, 0] = 1.0 - 2.0 * (y * y + z * z)
        rot[:, 0, 1] = 2.0 * (x * y - w * z)
        rot[:, 0, 2] = 2.0 * (x * z + w * y)
        rot[:, 1, 0] = 2.0 * (x * y + w * z)
        rot[:, 1, 1] = 1.0 - 2.0 * (x * x + z * z)
        rot[:, 1, 2] = 2.0 * (y * z - w * x)
        rot[:, 2, 0] = 2.0 * (x * z - w * y)
        rot[:, 2, 1] = 2.0 * (y * z + w * x)
        rot[:, 2, 2] = 1.0 - 2.0 * (x * x + y * y)
        return (pos, rot)
    dq_curr = np.zeros((N, 8), dtype=np.float64)
    dq_curr[:, 0] = 1.0
    if return_all_links:
        all_dq = np.zeros((N, 7, 8), dtype=np.float64)
        all_pos = np.zeros((N, 7, 3), dtype=np.float64)
        all_dq[:, 0] = dq_curr
    alpha_rad = np.radians(ALPHA_DO)
    for i in range(6):
        th = Q_arr[:, i]
        di = float(D_MM[i])
        ai = float(A_MM[i])
        al = float(alpha_rad[i])
        c_th = np.cos(th / 2.0)
        s_th = np.sin(th / 2.0)
        rz = np.column_stack([c_th, np.zeros(N), np.zeros(N), s_th])
        dz = np.column_stack([-0.5 * di * s_th, np.zeros(N), np.zeros(N), 0.5 * di * c_th])
        dq_z = np.column_stack([rz, dz])
        c_al = math.cos(al / 2.0)
        s_al = math.sin(al / 2.0)
        rx = np.column_stack([np.full(N, c_al), np.full(N, s_al), np.zeros(N), np.zeros(N)])
        dx = np.column_stack([np.full(N, -0.5 * ai * s_al), np.full(N, 0.5 * ai * c_al), np.zeros(N), np.zeros(N)])
        dq_x = np.column_stack([rx, dx])
        dq_link = _dq_mul(dq_z, dq_x)
        dq_curr = _dq_mul(dq_curr, dq_link)
        if return_all_links:
            all_dq[:, i + 1] = dq_curr
            pos_link, _ = _dq_to_pos_rot(dq_curr)
            all_pos[:, i + 1] = pos_link
    tcp_pos, tcp_rot = _dq_to_pos_rot(dq_curr)
    if is_single:
        res = {'pos': tcp_pos[0], 'rot': tcp_rot[0], 'dual_quat': dq_curr[0]}
        if return_all_links:
            res['all_pos'] = all_pos[0]
            res['all_dual_quat'] = all_dq[0]
        return res
    res = {'pos': tcp_pos, 'rot': tcp_rot, 'dual_quat': dq_curr}
    if return_all_links:
        res['all_pos'] = all_pos
        res['all_dual_quat'] = all_dq
    return res

def jacobian_transpose_wrench_batch(Q_rad, wrench, out=None, workspace=None, _asarray=np.asarray, _f64=np.float64, _broadcast_to=np.broadcast_to, _matmul=np.matmul):
    """Bộ Biến Đổi Mô-Men Tĩnh / Cân Bằng Ngoại Lực Batch (Round 31)."""
    Q_arr = _asarray(Q_rad, dtype=_f64)
    is_single = Q_arr.ndim == 1
    if is_single:
        Q_arr = Q_arr[None, :]
    N = len(Q_arr)
    J = jacobian_batch(Q_arr, workspace=workspace)
    JT = J.swapaxes(-1, -2)
    F_arr = _asarray(wrench, dtype=_f64)
    if F_arr.ndim == 1:
        if len(F_arr) != 6:
            raise ValueError(f'wrench dạng 1D phải có đúng 6 phần tử [Fx, Fy, Fz, Mx, My, Mz], nhận được {len(F_arr)}')
        F_batch = _broadcast_to(F_arr, (N, 6))
    elif F_arr.ndim == 2:
        if F_arr.shape != (N, 6):
            raise ValueError(f'wrench dạng 2D phải có shape ({N}, 6), nhận được {F_arr.shape}')
        F_batch = F_arr
    else:
        raise ValueError(f'wrench phải có ndim=1 hoặc ndim=2, nhận được ndim={F_arr.ndim}')
    if out is not None:
        out_arr = _asarray(out)
        if out_arr.shape != (N, 6) or out_arr.dtype != _f64:
            raise ValueError(f'out phải là mảng NumPy float64 shape ({N}, 6), nhận được ({out_arr.shape}, {out_arr.dtype})')
        out_3d = out_arr[:, :, None]
        _matmul(JT, F_batch[:, :, None], out=out_3d)
        tau = out_arr
    else:
        tau = _matmul(JT, F_batch[:, :, None])[:, :, 0]
    if is_single:
        return tau[0]
    return tau
def jacobian(q):
    """Analytical 6x6 geometric Jacobian for a single joint configuration."""
    q_arr = np.asarray(q, dtype=np.float64).reshape(1, 6)
    return jacobian_batch(q_arr)[0]


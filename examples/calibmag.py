"""
Magnetometer ellipsoid calibration (hard iron + soft iron).

Based on https://github.com/nliaudat/magnetometer_calibration (corrected by
S. James Remington) and https://teslabs.com/articles/magnetometer-calibration/
Fit method: Li & Griffiths, "Least squares ellipsoid specific fitting", 2004.

Input : CSV with raw x,y,z per line (e.g. MAG0000.CSV from Mag_SD_Calibration.ino)
Usage : python calibrate.py MAG0000.CSV
        python calibrate.py              (uses mag3_raw.csv)
Output: out.txt (calibrated data) + C++ code to paste into the firmware.

Correction applied in firmware:  m_cal = A_inv * (m_raw - b)
"""
import sys
import numpy as np
from scipy import linalg
from matplotlib import pyplot as plt

# Radius of the corrected sphere. 50 = output roughly in microteslas
# (Earth's field in Denmark is about 50 uT). Only matters for magnitude,
# heading only uses the direction.
FIELD_NORM = 50.0


def load_data(path):
    data = np.genfromtxt(path, delimiter=',')
    data = np.atleast_2d(data)[:, :3]
    data = data[np.all(np.isfinite(data), axis=1)]   # drop empty/NaN lines
    return data


def ellipsoid_fit(s):
    """Return M, n, d of the ellipsoid  x^T M x + 2 n^T x + d = 0.
    s: array (3, N) with x, y, z rows."""
    D = np.array([s[0]**2., s[1]**2., s[2]**2.,
                  2.*s[1]*s[2], 2.*s[0]*s[2], 2.*s[0]*s[1],
                  2.*s[0], 2.*s[1], 2.*s[2], np.ones_like(s[0])])

    S = D @ D.T
    S_11, S_12 = S[:6, :6], S[:6, 6:]
    S_21, S_22 = S[6:, :6], S[6:, 6:]

    C = np.array([[-1,  1,  1,  0,  0,  0],
                  [ 1, -1,  1,  0,  0,  0],
                  [ 1,  1, -1,  0,  0,  0],
                  [ 0,  0,  0, -4,  0,  0],
                  [ 0,  0,  0,  0, -4,  0],
                  [ 0,  0,  0,  0,  0, -4]])

    E = linalg.inv(C) @ (S_11 - S_12 @ linalg.inv(S_22) @ S_21)
    E_w, E_v = np.linalg.eig(E)
    v_1 = np.real(E_v[:, np.argmax(np.real(E_w))])
    if v_1[0] < 0:
        v_1 = -v_1
    v_2 = -linalg.inv(S_22) @ S_21 @ v_1

    # h and f swapped as per correction by Roger R on the Teslabs page
    M = np.array([[v_1[0], v_1[5], v_1[4]],
                  [v_1[5], v_1[1], v_1[3]],
                  [v_1[4], v_1[3], v_1[2]]])
    n = np.array([[v_2[0]], [v_2[1]], [v_2[2]]])
    d = v_2[3]
    return M, n, d


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "mag3_raw.csv"
    data = load_data(path)
    print(f"Loaded {path}: {data.shape[0]} samples")
    if data.shape[0] < 100:
        print("WARNING: very few samples, rotate longer / through more orientations.")
    print("First 5 rows raw:\n", data[:5])

    # ---- fit ---------------------------------------------------------------
    M, n, d = ellipsoid_fit(data.T)
    M_1 = linalg.inv(M)
    b = -(M_1 @ n)                                     # hard iron offset (3x1)
    A_1 = np.real(FIELD_NORM / np.sqrt(n.T @ M_1 @ n - d) * linalg.sqrtm(M))

    # ---- apply -------------------------------------------------------------
    result = (A_1 @ (data.T - b)).T                    # m_cal = A_inv (m_raw - b)
    np.savetxt("out.txt", result, fmt="%f", delimiter=",")

    # ---- quality check ------------------------------------------------------
    raw_norm = np.linalg.norm(data - data.mean(axis=0), axis=1)
    cal_norm = np.linalg.norm(result, axis=1)
    print("\nHard iron bias b:\n", b.ravel())
    print("Soft iron matrix A_inv:\n", A_1)
    print(f"\n|m| after calibration: mean {cal_norm.mean():.2f}, "
          f"std {cal_norm.std():.2f} ({100*cal_norm.std()/cal_norm.mean():.1f} %)")
    print("  -> std below ~2-3 % is good. Large values: bad coverage or noise.")

    # ---- plots: raw vs calibrated -------------------------------------------
    fig = plt.figure(figsize=(11, 5))
    for i, (pts, title, col) in enumerate([(data, "raw", "r"),
                                           (result, "calibrated", "g")]):
        ax = fig.add_subplot(1, 2, i + 1, projection="3d")
        ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=2, color=col)
        ax.set_title(title)
        ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
        ax.set_box_aspect((1, 1, 1))
    plt.tight_layout()
    plt.show()

    # ---- C++ output ----------------------------------------------------------
    b_r = np.round(b.ravel(), 3)
    A_r = np.round(A_1, 5)
    print("\n*************************")
    print("code to paste (full matrix): m_cal = A_inv * (m_raw - B)")
    print("*************************")
    print(f"float B[3] = {{ {b_r[0]}f, {b_r[1]}f, {b_r[2]}f }};")
    print("float A_inv[3][3] = {")
    for r in range(3):
        end = "," if r < 2 else ""
        print(f"  {{ {A_r[r,0]}f, {A_r[r,1]}f, {A_r[r,2]}f }}{end}")
    print("};")

    # Repo's MagnetometerCalibration only has bias + per-axis scale:
    # use b and the diagonal of A_inv (ignores the off-diagonal terms).
    diag = np.round(np.diag(A_1), 5)
    offdiag = np.abs(A_1 - np.diag(np.diag(A_1))).max() / np.abs(np.diag(A_1)).max()
    print("\n*************************")
    print("repo version (itc::MagnetometerCalibration, diagonal only)")
    print("*************************")
    print("itc::MagnetometerCalibration magCal;")
    for axis in range(3):
        print(f"magCal.biasUt[{axis}] = {b_r[axis]}f;  magCal.scale[{axis}] = {diag[axis]}f;")
    print("magCal.valid = true;")
    print("imu.setMagnetometerCalibration(magCal);")
    print(f"(largest off-diagonal term = {100*offdiag:.1f} % of diagonal; "
          "below ~5 % the diagonal version is fine)")


if __name__ == "__main__":
    main()
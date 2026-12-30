"""Install the Bailuyuan three-aircraft fit once, or verify an installed case.
Build this directory's probe first. Run without --install to check only.
"""
import argparse
import ctypes as ct
import hashlib
import os
import tempfile
import numpy as np
from flight_logs import ROOT, OUT
from plant import lib, plant, case, DEFAULT

CASE = ROOT / "plants/flexible/data/case3.bin"
BEAMS = 10 + 31 * 13
STATES = BEAMS + 30 * 139
END = STATES + 2 * 552
TAIL = [12, 13, 16, 17, 20, 21]
BASE_SHA = "c58b78a0351bb6a69bcaee0363feadf80f62339a7e1643037367502240e04b78"


FLIGHT_FIT = np.array([-.02004213663592209, .0022565251461115414, 1., 1.,
                       1.3119151548829742, .8676868360698448])

def configure(raw, fit):
    # Absolute coefficients, independent of the number of installations.
    if len(raw) == END:
        if hashlib.sha256(raw.tobytes()).hexdigest() != BASE_SHA:
            raise ValueError("Unexpected uncalibrated case3")
        raw = np.append(raw, [0., 0.])
    if len(raw) != END + 2 or list(raw[:3]) != [3, 31, 30]:
        raise ValueError("Unexpected case3 format")
    beams = raw[BEAMS:STATES].reshape(30, 139)
    # Never apply the fitted multipliers twice, even on a repeated installation.
    np.testing.assert_array_equal(fit[2:4],[1.,1.])
    beams[TAIL, 6:9] = np.array([2.0251237500000006, 2.16237375, -0.22955259055555555]) * fit[[4,5,5]]
    raw[END:] = fit[:2]
    return raw


def main(install, prepare, verify_fit):
    stored = np.fromfile(CASE, dtype="<f8")
    fit = np.loadtxt(OUT/'fitted.txt') if verify_fit else FLIGHT_FIT
    data = configure(stored.copy(), DEFAULT if prepare else fit)
    lib.trimCase.argtypes = [ct.c_char_p, ct.c_void_p, ct.c_void_p]
    lib.trimCase.restype = ct.c_int
    with tempfile.NamedTemporaryFile(dir=CASE.parent, delete=False) as f:
        tmp = f.name
    try:
        data.tofile(tmp)
        if lib.trimCase(tmp.encode(), data[7:].ctypes.data, data[STATES:].ctypes.data):
            raise RuntimeError("Trim failed")
        if not np.isfinite(data).all():
            raise ValueError("Nonfinite trim")
        if prepare:
            np.testing.assert_allclose(data[7:9], [.332577391593, .043317096028], atol=1e-10)
            print('Reference case SHA256 (without mass extension)',hashlib.sha256(data[:END].tobytes()).hexdigest())
            data.tofile(case.decode())
            return
        np.testing.assert_allclose(data[7:9], [.3326624658022321, np.deg2rad(-.1586439633560531)], atol=1e-10)
        if install:
            data.tofile(tmp)
            os.replace(tmp, CASE)
        else:
            tol = 1e-6 if verify_fit else 1e-10
            np.testing.assert_allclose(stored, data, atol=tol, rtol=tol)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    info, _, _, y = plant(linear=False, command=np.zeros((1000, 12)),case_file=str(CASE).encode())
    np.testing.assert_allclose(info[4:9], [.7625, .040190292173766004, .06431532516084712,
                                         .026248166359537257, .0889789915435587], atol=1e-10)
    np.testing.assert_allclose(y-y[0], 0, atol=1e-6)
    print("Stored trim", data[7:9], "2s drift", abs(y-y[0]).max(), "mass/cg/I", info[4:9])
    print("case3 SHA256", hashlib.sha256(CASE.read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--install", action="store_true")
    actions.add_argument("--prepare-fit", action="store_true")
    actions.add_argument("--verify-fit", action="store_true")
    args = parser.parse_args()
    main(args.install, args.prepare_fit, args.verify_fit)

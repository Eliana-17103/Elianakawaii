"""
ChArUco lens calibration for the ThriftyCam (frames saved by ThriftyCamFrameCapture).

Default board = the calib.io board on screen: 7x5 squares, 25 mm squares, 18 mm markers, DICT_6X6_250.
(Its caption says DICT_5X5_250, but the markers are actually 6x6, confirmed with --probe.)
(Square size only scales the board's 3D pose; fx/fy/cx/cy are in pixels and do not depend on it,
so a monitor that doesn't show exactly 25 mm squares is fine.)

Setup (once, from the repo root, PowerShell):
    python -m venv tools\\calibration\\.venv
    tools\\calibration\\.venv\\Scripts\\python.exe -m pip install opencv-python numpy

Run:
    tools\\calibration\\.venv\\Scripts\\python.exe tools\\calibration\\charuco_calibrate.py calib
    (add --show to see the detected corners on each image; any key = next image)

Paste the printed line into aimv3/RobotConfig.java (WEBCAM_FX / FY / CX / CY).
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np

EXPECTED_SIZE = (640, 480)  # RobotConfig.WEBCAM_WIDTH / WEBCAM_HEIGHT
MIN_CORNERS = 8              # per image; fewer than this is too little to trust


def main():
    ap = argparse.ArgumentParser(description="ChArUco calibration -> fx, fy, cx, cy")
    ap.add_argument("folder", help="folder with the VisionPortal-ThriftyCal-*.png frames")
    ap.add_argument("--cols", type=int, default=7, help="squares across")
    ap.add_argument("--rows", type=int, default=5, help="squares down")
    ap.add_argument("--square", type=float, default=25.0, help="square size (mm)")
    ap.add_argument("--marker", type=float, default=18.0, help="marker size (mm)")
    ap.add_argument("--dict", default="DICT_6X6_250", help="ArUco dictionary name")
    ap.add_argument("--legacy", action="store_true", help="old OpenCV (<4.6) board layout")
    ap.add_argument("--show", action="store_true", help="show detections for each image")
    ap.add_argument("--probe", action="store_true", help="try every ArUco dictionary on the first images")
    args = ap.parse_args()

    if args.probe:
        probe(args.folder)
        return

    if not hasattr(cv2.aruco, "CharucoDetector"):
        sys.exit(f"OpenCV {cv2.__version__} is too old; need 4.7+ (pip install -U opencv-python)")

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict))
    board = cv2.aruco.CharucoBoard((args.cols, args.rows), args.square, args.marker, dictionary)
    if args.legacy:
        board.setLegacyPattern(True)
    detector = cv2.aruco.CharucoDetector(board)

    files = sorted(glob.glob(os.path.join(args.folder, "*.png")))
    if not files:
        sys.exit(f"No .png files in {args.folder}")

    obj_pts, img_pts, used, size = [], [], [], None
    for path in files:
        name = os.path.basename(path)
        img = cv2.imread(path)
        if img is None:
            print(f"  skip {name}: can't read")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_size = (gray.shape[1], gray.shape[0])
        if size is None:
            size = img_size
        elif img_size != size:
            print(f"  skip {name}: {img_size[0]}x{img_size[1]} differs from {size[0]}x{size[1]}")
            continue

        ch_corners, ch_ids, m_corners, m_ids = detector.detectBoard(gray)
        n = 0 if ch_ids is None else len(ch_ids)
        n_markers = 0 if m_ids is None else len(m_ids)

        if args.show:
            vis = img.copy()
            if m_ids is not None:
                cv2.aruco.drawDetectedMarkers(vis, m_corners, m_ids)
            if n:
                cv2.aruco.drawDetectedCornersCharuco(vis, ch_corners, ch_ids, (0, 255, 0))
            cv2.imshow("detections (any key = next)", vis)
            cv2.waitKey(0)

        if n < MIN_CORNERS:
            print(f"  skip {name}: {n} corners ({n_markers} markers)")
            continue
        op, ip = board.matchImagePoints(ch_corners, ch_ids)
        obj_pts.append(op)
        img_pts.append(ip)
        used.append(name)
        print(f"  ok   {name}: {n} corners")

    if args.show:
        cv2.destroyAllWindows()

    if len(used) < 3:
        sys.exit(f"Only {len(used)} usable images; need at least 3 (aim for 15-25). "
                 "Try --show to see what is being detected.")
    if len(used) < 10:
        print(f"\nWARNING: only {len(used)} usable images; 15-25 gives a much better result.")

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)

    print("\nPer-image reprojection error (px):")
    for name, op, ip, rv, tv in zip(used, obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(op, rv, tv, K, dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - ip.reshape(-1, 2)) ** 2, axis=1))))
        flag = "   <-- consider deleting and re-running" if err > max(1.0, 3 * rms) else ""
        print(f"  {err:6.3f}  {name}{flag}")

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    print(f"\nImages used: {len(used)}/{len(files)}   Resolution: {size[0]}x{size[1]}")
    print(f"Overall RMS reprojection error: {rms:.3f} px   (under ~0.5 great, under ~1.0 OK)")
    print(f"Distortion (k1 k2 p1 p2 k3): {np.array2string(dist.ravel(), precision=4)}")
    print(f"\nfx={fx:.3f}  fy={fy:.3f}  cx={cx:.3f}  cy={cy:.3f}")
    print("\nPaste into aimv3/RobotConfig.java:")
    print(f"    public static final double WEBCAM_FX = {fx:.3f}, WEBCAM_FY = {fy:.3f}, "
          f"WEBCAM_CX = {cx:.3f}, WEBCAM_CY = {cy:.3f};")

    if size != EXPECTED_SIZE:
        print(f"\nWARNING: images are {size[0]}x{size[1]} but RobotConfig uses "
              f"{EXPECTED_SIZE[0]}x{EXPECTED_SIZE[1]}. These values only apply at {size[0]}x{size[1]}.")


def probe(folder):
    """Report how many markers each predefined dictionary finds, to identify the board's dictionary."""
    files = sorted(glob.glob(os.path.join(folder, "*.png")))[:3]
    names = [n for n in dir(cv2.aruco) if n.startswith("DICT_")]
    print(f"OpenCV {cv2.__version__}")
    for path in files:
        gray = cv2.cvtColor(cv2.imread(path), cv2.COLOR_BGR2GRAY)
        hits = []
        for n in names:
            det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, n)))
            _, ids, rejected = det.detectMarkers(gray)
            hits.append((0 if ids is None else len(ids), len(rejected), n))
        hits.sort(reverse=True)
        print(os.path.basename(path))
        for count, rej, n in hits[:5]:
            print(f"  {n:28s} {count:3d} markers  ({rej} rejected candidates)")


if __name__ == "__main__":
    main()

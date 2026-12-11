"""
Make a printable / on-screen AprilTag (36h11) that the FTC SDK knows the size of, for checking range.

SDK 12 sample tags (AprilTagGameDatabase.getSampleTagLibrary, included in getCurrentGameTagLibrary):
    583 "Robbie" 2 in, 584 "Number 5" 4 in, 585 "C3PO" 6 in, 586 "K9" 6 in
"Size" = edge of the BLACK square (not the white margin around it).

Run:
    tools\\calibration\\.venv\\Scripts\\python.exe tools\\calibration\\make_test_tag.py 585
Writes tools/calibration/tag36h11_<id>.png. Show it on a monitor (zoom until the black square measures
exactly the size above with a ruler) or print it at that size.
"""
import os
import sys

import cv2
import numpy as np

SIZES_IN = {583: 2, 584: 4, 585: 6, 586: 6}


def main():
    tag_id = int(sys.argv[1]) if len(sys.argv) > 1 else 585
    cell = 100                       # px per bit; 36h11 = 8x8 cells including the black border
    side = 8 * cell
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag = cv2.aruco.generateImageMarker(d, tag_id, side, borderBits=1)
    img = cv2.copyMakeBorder(tag, 2 * cell, 2 * cell, 2 * cell, 2 * cell, cv2.BORDER_CONSTANT, value=255)

    # Sanity check: make sure it decodes as the right id.
    _, ids, _ = cv2.aruco.ArucoDetector(d).detectMarkers(img)
    found = [] if ids is None else np.asarray(ids).ravel().tolist()
    assert found == [tag_id], f"self-check failed: decoded {found}"

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"tag36h11_{tag_id}.png")
    cv2.imwrite(out, img)
    size = SIZES_IN.get(tag_id)
    print(f"Wrote {out}")
    print(f"Black square must measure {size} in ({size * 25.4:.1f} mm)" if size
          else "WARNING: this id is not in the SDK sample library, so the SDK won't compute its range.")


if __name__ == "__main__":
    main()

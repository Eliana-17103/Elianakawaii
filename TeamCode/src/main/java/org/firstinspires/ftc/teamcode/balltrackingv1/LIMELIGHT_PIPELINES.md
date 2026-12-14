# balltrackingv1: Limelight pipelines

The Limelight is the **only** camera used for ball (color blob) tracking. ThriftyCam stays on AprilTags.
Pipelines live **on the Limelight**, not in this code: set them up in the Limelight web UI
(USB-connected: `http://limelight.local:5801`, or the Control Hub's Limelight page), then save them in the slots below.

| Slot | Used by | Type | Constant |
|------|---------|------|----------|
| 1 | balltrackingv1 — **pollen** | Color (blob) | `TrackingConstants.POLLEN_PIPELINE` |
| 2 | balltrackingv1 — nectar (future) | Color (blob) | `TrackingConstants.NECTAR_PIPELINE` |
| 3 | aimv3 — Hive AprilTags | AprilTag (fiducial) | `RobotConfig.LL_PIPELINE` (don't touch) |

If you use different slots, change the constants (both are live in Panels); the code switches pipelines itself.

## Pollen pipeline (slot 1) checklist

Menu names differ a bit between Limelight OS versions. Use these as a guide and check them in the UI.

1. **Pipeline type:** Color / color blob (not AprilTag, not neural).
2. **Input:** lowest resolution with a good frame rate (e.g. 640x480 at 90 fps). Turn exposure **down** until pollen is
   bright and the background is dark, so motion blur during the sweep stays low. Keep it the same on every field.
3. **Crosshair:** leave it centered (0, 0). The projection math assumes tx/ty are measured from the image center.
4. **Thresholding (HSV):** use the eyedropper on pollen under field lighting, then widen Hue a little and
   raise Saturation/Value minimums until the floor tiles, alliance tape and people's clothes drop out.
   Test under the lights you'll actually play under.
5. **Erode / dilate:** 1 each to remove speckle.
6. **Contour filtering:**
   - Area: set a minimum so a ball at about 7 ft still passes (also `MIN_TARGET_AREA` in code, % of image).
   - Aspect ratio: about 0.6 to 1.6 (balls are round; this rejects tape lines).
   - Fullness: fairly high (> 60 %) for solid balls.
7. **Output / targeting:**
   - Turn on **multiple targets / individual color results** (not "grouped"/"combined"), so `getColorResults()`
     returns one result per ball. If only one result comes back, the code still works, but it only learns one ball per frame.
   - Targeting point: **center** of the contour.
   - Sort: largest first is fine (the code ranks by path length itself).
8. Save to slot 1. Open **BallTrackingVisionTest**: "tv / blobs" should count the balls in view.

## Calibrating the geometry (after mounting the camera)

Run **Ball Tracking v1 Vision Test (no motors)** with Panels open:

1. Enter `CAMERA_MOUNT_HEADING_OFFSET` (0 = launcher side, 180 = intake side, 90 = left, 270 = right),
   `CAMERA_HEIGHT_INCHES` (floor to lens), `CAMERA_FORWARD_INCHES` / `CAMERA_LEFT_INCHES` (lens from robot center).
2. Place ONE ball straight out from the lens, measure the floor distance (lens to ball center), and enter it as
   `CAL_BALL_DISTANCE_IN`. Copy the "Pitch that makes blob 0 exact" value into `CAMERA_PITCH_DEGREES`.
   Repeat at 2–3 distances and average.
3. Move the ball left/right/far: "robot-rel" should match a tape measure within an inch or two out to about 5 ft.
4. Copy the final values into `TrackingConstants.java` and remove the `// TODO: CALIBRATE` markers you've confirmed.

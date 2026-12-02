


import cv2
import numpy as np
import matplotlib.pyplot as plt

image = cv2.imread("marker.png")

if image is None:
    raise FileNotFoundError("Could not load marker.png")

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_6X6_250
)
detector = cv2.aruco.ArucoDetector(dictionary)

marker_size = 0.05  # 5 cm
half = marker_size / 2

# Coordinate origin at marker center
object_points = np.array([
    [-half,  half, 0],
    [ half,  half, 0],
    [ half, -half, 0],
    [-half, -half, 0]
], dtype=np.float32)



def detect_and_draw(img, title):
    result = img.copy()
    h, w = result.shape[:2]

    focal = float(max(w, h))
    K = np.array([
        [focal, 0, w / 2],
        [0, focal, h / 2],
        [0, 0, 1]
    ], dtype=np.float64)

    distortion = np.zeros(5)
    corners, ids, _ = detector.detectMarkers(result)

    print(f"\n{'=' * 85}")
    print(f"{title:^85}")
    print(f"{'=' * 85}")
    print(
        f"{'ID':>4} | {'X (mm)':>9} | {'Y (mm)':>9} | {'Z (mm)':>9} | "
        f"{'RX (°)':>8} | {'RY (°)':>8} | {'RZ (°)':>8}"
    )
    print("-" * 85)
    
    poses = {}

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(result, corners, ids)

        for marker_id, corner in zip(ids.flatten(), corners):
            success, rvec, tvec = cv2.solvePnP(
                object_points,
                corner.reshape(4, 2),
                K,
                distortion
            )

            if success:
                cv2.drawFrameAxes(
                    result, K, distortion,
                    rvec, tvec, marker_size * 0.5
                )

                x, y, z = tvec.flatten()
                R, _ = cv2.Rodrigues(rvec)
                rx, ry, rz = cv2.RQDecomp3x3(R)[0]

                poses[int(marker_id)] = {
                    "position": tvec.flatten(),
                    "rotation": R
                }

                print(
                    f"{marker_id:>4} | "
                    f"{x*1000:>9.1f} | {y*1000:>9.1f} | {z*1000:>9.1f} | "
                    f"{rx:>8.1f} | {ry:>8.1f} | {rz:>8.1f}"
                )
    else:
        print("No markers detected.")

    print()
    return result, poses



# Original image
original, original_poses = detect_and_draw(
    image, "ORIGINAL IMAGE"
)

# Rotate image 30 degrees, preserving the canvas size
h, w = image.shape[:2]
rotation_matrix = cv2.getRotationMatrix2D(
    (w / 2, h / 2), 30, 1.0
)

rotated = cv2.warpAffine(
    image, rotation_matrix, (w, h),
    borderValue=(255, 255, 255)
)
rotated, rotated_poses = detect_and_draw(
    rotated, "ROTATED IMAGE (30°)"
)



print("\n========== POSE DIFFERENCE ==========")
print(
    f"{'ID':>4} | {'ΔX (mm)':>10} | {'ΔY (mm)':>10} | "
    f"{'ΔZ (mm)':>10} | {'Rotation':>10}"
)
print("-" * 60)

common_ids = sorted(set(original_poses) & set(rotated_poses))

for marker_id in common_ids:
    original_pose = original_poses[marker_id]
    rotated_pose = rotated_poses[marker_id]

    # Position difference in camera coordinates
    delta = (
        rotated_pose["position"] -
        original_pose["position"]
    ) * 1000

    # Relative rotation between the two orientations
    R1 = original_pose["rotation"]
    R2 = rotated_pose["rotation"]

    R_relative = R2 @ R1.T
    angle = np.degrees(
        np.arccos(
            np.clip((np.trace(R_relative) - 1) / 2, -1, 1)
        )
    )

    print(
        f"{marker_id:>4} | "
        f"{delta[0]:>+10.1f} | "
        f"{delta[1]:>+10.1f} | "
        f"{delta[2]:>+10.1f} | "
        f"{angle:>9.1f}°"
    )


fig, axes = plt.subplots(1, 2, figsize=(12, 6))

axes[0].imshow(cv2.cvtColor(original, cv2.COLOR_BGR2RGB))
axes[0].set_title("Original Marker")
axes[0].axis("off")

axes[1].imshow(cv2.cvtColor(rotated, cv2.COLOR_BGR2RGB))
axes[1].set_title("Rotated Marker (30°)")
axes[1].axis("off")

plt.tight_layout()
plt.show()

"""Fit a circle or rectangle to a high-contrast cake in an image.

The ROS node publishes metric cake geometry in base_link. The offline CLI
reports pixel measurements and writes an annotated preview. It works best when the
cake is fully visible against a plain, contrasting background.

Example:
    python3 detect_cake.py --image cake.jpg
    python3 detect_cake.py --image cake.jpg --threshold 40 --show
"""

from collections import deque
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import PointStamped
from tf2_geometry_msgs import do_transform_point
from tf2_ros import TransformException
from sensor_msgs.msg import Image
from std_msgs.msg import String

from project_cameras.camera import Camera


def background_sample_patches(image, center_fraction=0.25,
                              patch_fraction=0.04):
    """Return four image regions centered 25% in from the image edges.

    Each patch is 4% of the image width and height. The returned rectangles use
    half-open pixel coordinates: (x1, y1, x2, y2).
    """
    height, width = image.shape[:2]
    patch_h = min(height, max(3, int(round(height * patch_fraction))))
    patch_w = min(width, max(3, int(round(width * patch_fraction))))
    centers = (
        (center_fraction * width, center_fraction * height),
        ((1.0 - center_fraction) * width, center_fraction * height),
        (center_fraction * width, (1.0 - center_fraction) * height),
        ((1.0 - center_fraction) * width,
         (1.0 - center_fraction) * height),
    )

    regions = []
    for center_x, center_y in centers:
        x1 = max(0, min(width - patch_w,
                        int(round(center_x - patch_w / 2))))
        y1 = max(0, min(height - patch_h,
                        int(round(center_y - patch_h / 2))))
        regions.append((x1, y1, x1 + patch_w, y1 + patch_h))
    return regions


def corner_background(image):
    """Estimate background color from the four inset sample patches."""
    regions = background_sample_patches(image)
    pixels = np.concatenate(
        [image[y1:y2, x1:x2].reshape(-1, 3)
         for x1, y1, x2, y2 in regions], axis=0)
    return np.median(pixels, axis=0), regions


def detection_roi_polygon(sample_regions):
    centers = [
        ((x1 + x2) // 2, (y1 + y2) // 2)
        for x1, y1, x2, y2 in sample_regions
    ]
    # Order vertices around the perimeter: top-left, top-right,
    # bottom-right, bottom-left.
    return np.array([centers[i] for i in (0, 1, 3, 2)], dtype=np.int32)


def roi_foreground(image, threshold, min_saturation, smooth_kernel_size, rgb):
    """Segment a padded crop. Return its inner ROI mask in local coordinates."""
    background, regions = corner_background(image)
    polygon = detection_roi_polygon(regions)
    (left, top), (right, bottom) = polygon[[0, 2]]
    scale = min(image.shape[:2])
    kernel_size = max(3, (scale // 150) | 1)
    blur_size = smooth_kernel_size or max(3, (scale // 200) | 1)
    # Opening and closing use four elementary morphology operations.
    pad = 4 * (kernel_size // 2) + blur_size // 2
    x0, y0 = max(0, left - pad), max(0, top - pad)
    crop = image[y0:bottom + pad + 1, x0:right + pad + 1]

    delta = crop.astype(np.float32) - background.astype(np.float32)
    squared_distance = np.einsum("ijk,ijk->ij", delta, delta)
    conversion = cv2.COLOR_RGB2HSV if rgb else cv2.COLOR_BGR2HSV
    saturation = cv2.cvtColor(crop, conversion)[:, :, 1]
    mask = np.where((squared_distance >= threshold * threshold) &
                    (saturation >= min_saturation), 255, 0).astype(np.uint8)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.GaussianBlur(mask, (blur_size, blur_size), 0)
    _, mask = cv2.threshold(mask, 127, 255, cv2.THRESH_BINARY)
    return mask[top-y0:bottom-y0+1, left-x0:right-x0+1], polygon, regions


def find_cake(image, threshold=30.0, min_area_fraction=0.01,
              min_saturation=30.0, smooth_kernel_size=0, min_fit_fill=0.90,
              *, rgb=False, return_mask=True):
    """Return fitted geometry in full-image pixels, a contour, and optional mask."""
    roi, roi_polygon, sample_regions = roi_foreground(
        image, threshold, min_saturation, smooth_kernel_size, rgb)
    (left, top), (right, bottom) = roi_polygon[[0, 2]]
    contours, _ = cv2.findContours(
        roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
        offset=(int(left), int(top)))
    if not contours:
        raise ValueError("No foreground inside detection area")
    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    if area < image.shape[0] * image.shape[1] * min_area_fraction:
        raise ValueError("Foreground contour is smaller than min_area_fraction")
    x, y, w, h = cv2.boundingRect(contour)
    if x <= left or y <= top or x + w - 1 >= right or y + h - 1 >= bottom:
        raise ValueError("Cake touches the detection-area boundary")
    perimeter = float(cv2.arcLength(contour, True))
    circularity = (4.0 * np.pi * area / (perimeter * perimeter)
                   if perimeter > 0 else 0.0)
    approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)

    corners_px = None

    if len(approx) == 4 and cv2.isContourConvex(approx):
        shape = "rectangle"
        rotated = cv2.minAreaRect(contour)
        (center_x, center_y), (width, height), _ = rotated
        corners_px = cv2.boxPoints(rotated).astype(float)
        fitted_contour = np.rint(corners_px).astype(np.int32).reshape(-1, 1, 2)
        shape_area = float(width * height)
        geometry = {
            "width_px": float(width),
            "height_px": float(height),
        }
    elif circularity >= 0.82:
        shape = "circle"
        (center_x, center_y), radius = cv2.minEnclosingCircle(contour)
        fitted_contour = cv2.ellipse2Poly(
            (round(center_x), round(center_y)),
            (round(radius), round(radius)), 0, 0, 360, 5).reshape(-1, 1, 2)
        shape_area = float(np.pi * radius * radius)
        geometry = {"diameter_px": round(float(2.0 * radius), 1)}
    else:
        shape = "unknown"
        rotated = cv2.minAreaRect(contour)
        (center_x, center_y), (width, height), _ = rotated
        fitted_contour = contour
        shape_area = area
        geometry = {
            "width_px": round(float(width), 1),
            "height_px": round(float(height), 1),
        }

    if shape != "unknown" and (shape_area <= 0 or area < min_fit_fill * shape_area):
        raise ValueError(f"Contour covers too little of fitted {shape} (min_fit_fill={min_fit_fill})")
    result = {
        "shape": shape,
        "center_px": [round(float(center_x), 1), round(float(center_y), 1)],
        "contour_area_px2": round(area, 1),
        "shape_area_px2": round(shape_area, 1),
        "circularity": round(float(circularity), 3),
        "detection_roi_px": roi_polygon.tolist(),
        "background_sample_patches_px": [list(region)
                                         for region in sample_regions],
        **geometry,
    }
    if corners_px is not None:
        result["corners_px"] = corners_px.tolist()
    mask = None
    if return_mask:
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        mask[top:bottom+1, left:right+1] = roi
    return result, fitted_contour, mask


class DetectorCamera(Camera):
    """Buffer raw messages so each processed color/depth pair is time matched."""

    def __init__(self, *args):
        self.colors = deque(maxlen=8)
        self.depths = deque(maxlen=8)
        self.last_color_ns = self.last_depth_ns = -1
        self.image_header = self.depth_header = None
        super().__init__(*args)

    def _on_image(self, msg):
        self.colors.append((Time.from_msg(msg.header.stamp).nanoseconds, msg))

    def _on_depth(self, msg):
        self.depths.append((Time.from_msg(msg.header.stamp).nanoseconds, msg))

    def take_pair(self, tolerance_ns):
        """Select the newest match and retire both stamps, including duplicates."""
        depths = [(t, msg) for t, msg in self.depths if t > self.last_depth_ns]
        if not depths:
            return False
        for color_ns, color in reversed(self.colors):
            if color_ns <= self.last_color_ns:
                continue
            depth_ns, depth = min(depths, key=lambda item: abs(item[0] - color_ns))
            if abs(depth_ns - color_ns) <= tolerance_ns:
                self.last_color_ns, self.last_depth_ns = color_ns, depth_ns
                self.image_header, self.depth_header = color.header, depth.header
                super()._on_image(color)
                super()._on_depth(depth)
                return True
        return False

    def geometry_transform(self):
        # Reuse the helper's TF listener and the aligned depth acquisition time.
        return self._tf.lookup_transform(
            "base_link", self.info.header.frame_id, Time.from_msg(self._depth_stamp))


def project_pixels(pixels, depth_m, info):
    """Project raw color pixels onto the plane Z=depth_m in the optical frame."""
    k = np.asarray(info.k, dtype=float).reshape(3, 3)
    if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError("Invalid camera intrinsics")
    uv = np.asarray(pixels, dtype=float).reshape(-1, 2)
    d = np.asarray(info.d, dtype=float)
    if not np.any(d):
        xy = (uv - k[:2, 2]) / [k[0, 0], k[1, 1]]
    elif info.distortion_model in ("plumb_bob", "rational_polynomial"):
        xy = cv2.undistortPoints(uv.reshape(-1, 1, 2), k, d).reshape(-1, 2)
    else:
        raise ValueError(f"Unsupported camera distortion model: {info.distortion_model}")
    return np.column_stack((xy, np.ones(len(xy)))) * depth_m


def center_depth(depth, u, v, min_samples, max_spread):
    patch = depth[max(0, v-2):v+3, max(0, u-2):u+3]
    values = patch[np.isfinite(patch) & (patch > 0)]
    if values.size < min_samples:
        raise ValueError(f"Only {values.size} valid center-depth samples")
    # The middle 80% tolerates isolated speckles but rejects mixed surfaces.
    low, high = np.percentile(values, [10, 90])
    if high - low > max_spread:
        raise ValueError("Center-depth readings vary too much")
    return float(np.median(values))


def ordered_corners(points, previous):
    """Counterclockwise in base XY as seen from +Z; retain physical corner IDs."""
    xyz = np.asarray(points)
    xy = xyz[:, :2] - xyz[:, :2].mean(axis=0)
    order = np.argsort(np.arctan2(xy[:, 1], xy[:, 0]))
    xyz, xy = xyz[order], xy[order]
    # Initially choose the corner furthest toward (-X, -Y); break ties by X.
    # On following frames choose the cyclic shift nearest the previous offsets.
    if previous is None:
        start = np.lexsort((xy[:, 0], xy.sum(axis=1)))[0]
    else:
        prior = np.asarray(previous)[:, :2]
        prior = prior - prior.mean(axis=0)
        start = min(range(4), key=lambda i: np.sum((np.roll(xy, -i, axis=0) - prior) ** 2))
    return np.roll(xyz, -start, axis=0).tolist()


def metric_geometry(camera, detection, min_samples, max_spread, previous):
    shape = detection["shape"]
    if shape not in ("rectangle", "circle"):
        raise ValueError("No circle or rectangle fit")
    info = camera.info
    depth = camera.depth
    if info is None or depth is None:
        raise ValueError("Waiting for aligned depth and calibration")
    if depth.shape != camera.image.shape[:2] or depth.shape != (info.height, info.width):
        raise ValueError("Color, aligned depth and calibration dimensions differ")
    if not info.header.frame_id or info.header.frame_id != camera.image_header.frame_id:
        raise ValueError("Color and aligned depth calibration frames differ")
    if camera.depth_header.frame_id != info.header.frame_id:
        raise ValueError("Aligned depth image and calibration frames differ")
    u, v = detection["center_px"]
    depth_m = center_depth(depth, round(u), round(v), min_samples, max_spread)
    if shape == "rectangle":
        pixels = [(u, v), *detection["corners_px"]]
    else:
        r = detection["diameter_px"] / 2
        pixels = [(u, v), (u+r, v), (u-r, v), (u, v+r), (u, v-r)]
    points = project_pixels(pixels, depth_m, info)
    if not np.isfinite(points).all():
        raise ValueError("Invalid optical coordinates")

    transform = camera.geometry_transform()
    def in_base(point):
        msg = PointStamped()
        msg.point.x, msg.point.y, msg.point.z = map(float, point)
        p = do_transform_point(msg, transform).point
        xyz = [p.x, p.y, p.z]
        if not np.isfinite(xyz).all():
            raise ValueError("Invalid transformed point")
        return xyz

    center = in_base(points[0])
    if shape == "rectangle":
        corners = ordered_corners([in_base(p) for p in points[1:]], previous)
        return dict(center_base_m=center, corners_base_m=corners)
    # A rigid TF preserves distance. Average the four center-to-rim distances.
    radius = float(np.linalg.norm(points[1:] - points[0], axis=1).mean())
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError("Invalid circle radius")
    return dict(center_base_m=center, radius_m=radius)


def make_preview(image, detection=None, fitted_contour=None,
                 sample_regions=None):
    """Draw sample patches and, when available, the detected cake."""
    preview = image.copy()

    if sample_regions is None and detection is not None:
        sample_regions = detection.get("background_sample_patches_px", [])
    for index, (x1, y1, x2, y2) in enumerate(sample_regions or []):
        cv2.rectangle(preview, (x1, y1), (x2 - 1, y2 - 1),
                      (255, 0, 255), 2)
        cv2.putText(preview, f"BG{index + 1}", (x1, max(15, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1,
                    cv2.LINE_AA)

    if sample_regions:
        polygon = detection_roi_polygon(sample_regions)
        cv2.polylines(preview, [polygon], True, (0, 255, 255), 2)

    if detection is None:
        cv2.putText(preview, "Background sample patches", (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2,
                    cv2.LINE_AA)
        return preview

    if fitted_contour is not None:
        cv2.drawContours(preview, [fitted_contour], -1, (0, 220, 0), 3)

    center = tuple(int(round(value)) for value in detection["center_px"])
    cv2.drawMarker(preview, center, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)

    label = f"{detection['shape']} | center={detection['center_px']} px"
    cv2.putText(preview, label, (15, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255), 2, cv2.LINE_AA)
    return preview


DEFAULTS = dict(threshold=30.0, min_saturation=30.0, min_area_fraction=0.01,
                smooth_kernel_size=0, min_fit_fill=0.90, min_depth_samples=9,
                max_depth_spread_m=0.010, sync_tolerance_ms=20.0)


def validate(name, value):
    if name not in DEFAULTS:
        return
    if type(value) is not type(DEFAULTS[name]) or not np.isfinite(value):
        raise ValueError(f"Invalid type or non-finite value for {name}")
    valid = {
        "threshold": lambda x: x >= 0,
        "min_saturation": lambda x: 0 <= x <= 255,
        "min_area_fraction": lambda x: 0 < x < 1,
        "smooth_kernel_size": lambda x: x == 0 or (x >= 3 and x % 2 == 1),
        "min_fit_fill": lambda x: 0 < x <= 1,
        "min_depth_samples": lambda x: 1 <= x <= 25,
        "max_depth_spread_m": lambda x: x > 0,
        "sync_tolerance_ms": lambda x: 0 <= x <= 100,
    }
    if not valid[name](value):
        raise ValueError(f"Invalid {name}={value}")


class CakeDetectorNode(Node):
    def __init__(self):
        super().__init__("cake_detector")
        self.camera = DetectorCamera.d435i(self)
        self.warned_no_cake = False

        self.previous_corners = None
        for name, default in DEFAULTS.items():
            validate(name, self.declare_parameter(name, default).value)
        self.add_on_set_parameters_callback(self.validate_parameters)

        self.result_pub = self.create_publisher(
            String, "/cake_detection/result", 10)
        self.preview_pub = self.create_publisher(
            Image, "/cake_detection/preview", 10)

        self.create_timer(0.1, self.process_latest_image)

    def validate_parameters(self, params):
        try:
            for param in params:
                validate(param.name, param.value)
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def process_latest_image(self):
        tolerance_ns = round(self.get_parameter("sync_tolerance_ms").value * 1e6)
        new_pair = self.camera.take_pair(tolerance_ns)
        header = self.camera.image_header
        result = dict(frame_id="base_link", units="m", shape=None,
                      geometry_valid=False, center_base_m=None,
                      corners_base_m=None, radius_m=None)
        if header is None:
            result["reason"] = "Waiting for matching color and aligned depth"
            self.publish_result(result)
            return
        result["stamp"] = dict(sec=header.stamp.sec, nanosec=header.stamp.nanosec)
        now = self.get_clock().now().nanoseconds
        ages = (now - self.camera.last_color_ns, now - self.camera.last_depth_ns)
        if min(ages) < 0 or max(ages) > 1_000_000_000:
            self.previous_corners = None
            result["reason"] = "Matched camera frames are stale or clocks differ"
            self.publish_result(result)
            return
        if not new_pair:
            return
        image = self.camera.image  # RGB from Camera.d435i
        try:
            detection, fitted_contour, _ = find_cake(
                image, rgb=True, return_mask=False,
                min_fit_fill=self.get_parameter("min_fit_fill").value,
                threshold=float(self.get_parameter("threshold").value),
                min_area_fraction=float(
                    self.get_parameter("min_area_fraction").value),
                min_saturation=float(
                    self.get_parameter("min_saturation").value),
                smooth_kernel_size=int(
                    self.get_parameter("smooth_kernel_size").value),
            )
        except (ValueError, cv2.error) as exc:
            result["reason"] = str(exc)
            self.publish_result(result)
            if not self.warned_no_cake:
                self.get_logger().warning(str(exc))
                self.warned_no_cake = True
            self.publish_preview(
                image, sample_regions=background_sample_patches(image))
            return

        self.warned_no_cake = False

        result["shape"] = detection["shape"]
        try:
            result.update(metric_geometry(
                self.camera, detection, self.get_parameter("min_depth_samples").value,
                self.get_parameter("max_depth_spread_m").value, self.previous_corners))
            self.previous_corners = result["corners_base_m"]
            result["geometry_valid"] = True
        except (ValueError, TransformException, cv2.error) as exc:
            result["reason"] = str(exc)
        self.publish_result(result)
        self.publish_preview(image, detection, fitted_contour)

    def publish_result(self, result):
        msg = String()
        msg.data = json.dumps(result, allow_nan=False)
        self.result_pub.publish(msg)

    def publish_preview(self, image, detection=None, fitted_contour=None,
                        sample_regions=None):
        """Publish the BGR preview, including sample regions without a cake."""
        if self.preview_pub.get_subscription_count() == 0:
            return
        bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        preview = make_preview(bgr, detection, fitted_contour, sample_regions)
        preview_msg = Image()
        preview_msg.height, preview_msg.width = preview.shape[:2]
        preview_msg.encoding = "bgr8"
        preview_msg.is_bigendian = 0
        preview_msg.step = preview_msg.width * 3
        preview_msg.data = preview.tobytes()
        preview_msg.header = self.camera.image_header
        self.preview_pub.publish(preview_msg)


def ros_main():
    """Run the detector as a ROS 2 node."""
    rclpy.init()
    node = CakeDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", required=True,
                        help="Path to an image file (JPG, PNG, etc.)")
    parser.add_argument("--threshold", type=float, default=30.0,
                        help="BGR color-distance threshold from the sample patches")
    parser.add_argument("--min-saturation", type=float, default=30.0,
                        help="Minimum HSV saturation to reject gray shadows "
                             "(0 disables this filter; range 0-255)")
    parser.add_argument("--smooth-kernel-size", type=int, default=0,
                        help="Gaussian mask-smoothing width in pixels; use an "
                             "odd value >= 3, or 0 for automatic sizing")
    parser.add_argument("--min-area-fraction", type=float, default=0.01,
                        help="Ignore contours smaller than this image fraction")
    parser.add_argument("--min-fit-fill", type=float, default=DEFAULTS["min_fit_fill"],
                        help="Minimum fraction of the fitted shape covered by the contour")
    parser.add_argument("--output", help="Annotated image output path")
    parser.add_argument("--show", action="store_true",
                        help="Open a window with the annotated image")
    args = parser.parse_args()

    try:
        for name, value in vars(args).items():
            validate(name, value)
    except ValueError as exc:
        parser.error(str(exc))

    image_path = Path(args.image)
    image = cv2.imread(str(image_path))
    if image is None:
        parser.error(f"Could not read image: {image_path}")

    try:
        detection, fitted_contour, mask = find_cake(
            image, threshold=args.threshold,
            min_area_fraction=args.min_area_fraction,
            min_saturation=args.min_saturation,
            smooth_kernel_size=args.smooth_kernel_size, min_fit_fill=args.min_fit_fill,
            return_mask=args.show)
    except ValueError as exc:
        parser.error(str(exc))

    preview = make_preview(image, detection, fitted_contour)

    output_path = (Path(args.output) if args.output else
                   image_path.with_name(image_path.stem + "_detected.png"))
    if not cv2.imwrite(str(output_path), preview):
        parser.error(f"Could not save preview: {output_path}")

    print(json.dumps(detection, indent=2))
    print(f"Annotated preview saved to: {output_path}")
    if args.show:
        cv2.imshow("Cake detection", preview)
        cv2.imshow("Foreground mask", mask)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

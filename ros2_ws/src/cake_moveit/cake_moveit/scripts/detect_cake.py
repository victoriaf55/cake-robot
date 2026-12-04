"""Fit a circle or rectangle to a high-contrast cake in an image.

This is an offline first step: it reports image-pixel measurements only and
does not publish ROS messages or command the robot. It works best when the
cake is fully visible against a plain, contrasting background.

Example:
    python3 detect_cake.py --image cake.jpg
    python3 detect_cake.py --image cake.jpg --threshold 40 --show
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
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



def make_foreground_mask(image, threshold, min_saturation,
                         smooth_kernel_size=0):
    """Segment cake-colored pixels while rejecting gray shadows on white."""
    background, sample_regions = corner_background(image)
    background = background.astype(np.float32)
    difference = image.astype(np.float32) - background
    distance = np.sqrt(np.sum(difference * difference, axis=2))

    # A cast shadow is usually darker than the white background but remains
    # nearly gray. A brown cookie cake is more saturated, so reject low-
    # saturation pixels that would otherwise extend the cake contour.
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    cake_color = ((distance >= threshold) &
                  (hsv[:, :, 1].astype(np.float32) >= min_saturation))
    mask = np.where(cake_color, 255, 0).astype(np.uint8)

    # Remove isolated specks and fill small gaps along the cake boundary.
    kernel_size = max(3, (min(image.shape[:2]) // 150) | 1)
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    # Blur and re-threshold the shared mask to soften small edge irregularities
    # before either the circle or rectangle is classified and fitted.
    blur_size = (smooth_kernel_size or
                 max(3, (min(image.shape[:2]) // 200) | 1))
    smoothed = cv2.GaussianBlur(mask, (blur_size, blur_size), 0)
    _, mask = cv2.threshold(smoothed, 127, 255, cv2.THRESH_BINARY)
    return mask, sample_regions


def find_cake(image, threshold=30.0, min_area_fraction=0.01,
              min_saturation=30.0, smooth_kernel_size=0):
    """Return the cake's fitted shape, pixel geometry, and foreground mask."""
    mask, sample_regions = make_foreground_mask(
        image, threshold, min_saturation, smooth_kernel_size)

    roi_polygon = detection_roi_polygon(sample_regions)
    roi_mask = np.zeros_like(mask)
    cv2.fillPoly(roi_mask, [roi_polygon], 255)
    mask = cv2.bitwise_and(mask, roi_mask)
    
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    image_area = image.shape[0] * image.shape[1]
    contours = [c for c in contours
                if cv2.contourArea(c) >= image_area * min_area_fraction]
    if not contours:
        raise ValueError(
            "No large foreground contour found. Use a contrasting background "
            "or lower --threshold / --min-area-fraction.")

    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    perimeter = float(cv2.arcLength(contour, True))
    circularity = (4.0 * np.pi * area / (perimeter * perimeter)
                   if perimeter > 0 else 0.0)
    approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)

    if len(approx) == 4 and cv2.isContourConvex(approx):
        shape = "rectangle"
        # Assume the cake edges are horizontal/vertical; fit an axis-aligned
        # box to the simplified contour rather than estimating rotation.
        x, y, width, height = cv2.boundingRect(approx)
        center_x = x + width / 2.0
        center_y = y + height / 2.0
        fitted_contour = np.array(
            [[x, y], [x + width, y], [x + width, y + height],
             [x, y + height]], dtype=np.int32).reshape(-1, 1, 2)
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
    return result, fitted_contour, mask


def sample_inset_boundary(mask, inset_px=5, max_points=32):
    """Sample points just inside the segmented cake boundary."""
    size = 2 * inset_px + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    inset_mask = cv2.erode(mask, kernel)
    contours, _ = cv2.findContours(
        inset_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return np.empty((0, 2), dtype=np.int32)

    points = max(contours, key=cv2.contourArea).reshape(-1, 2)
    count = min(max_points, len(points))
    indices = np.linspace(0, len(points), count, endpoint=False, dtype=int)
    return points[indices]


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

    if detection is not None and "detection_roi_px" in detection:
        polygon = np.array(detection["detection_roi_px"], dtype=np.int32)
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


class CakeDetectorNode(Node):
    def __init__(self):
        super().__init__("cake_detector")
        self.camera = Camera.d435i(self)
        self.warned_no_cake = False

        self.declare_parameter("threshold", 30.0)
        self.declare_parameter("min_saturation", 30.0)
        self.declare_parameter("min_area_fraction", 0.01)
        self.declare_parameter("smooth_kernel_size", 0)

        self.result_pub = self.create_publisher(
            String, "/cake_detection/result", 10)
        self.preview_pub = self.create_publisher(
            Image, "/cake_detection/preview", 10)

        self.create_timer(0.1, self.process_latest_image)

    def process_latest_image(self):
        if self.camera.image is None:
            return

        # Camera.d435i provides RGB; find_cake expects BGR.
        image = cv2.cvtColor(self.camera.image, cv2.COLOR_RGB2BGR)

        try:
            detection, fitted_contour, mask = find_cake(
                image,
                threshold=float(self.get_parameter("threshold").value),
                min_area_fraction=float(
                    self.get_parameter("min_area_fraction").value),
                min_saturation=float(
                    self.get_parameter("min_saturation").value),
                smooth_kernel_size=int(
                    self.get_parameter("smooth_kernel_size").value),
            )
        except ValueError as exc:
            if not self.warned_no_cake:
                self.get_logger().warning(str(exc))
                self.warned_no_cake = True
            self.publish_preview(
                image, sample_regions=background_sample_patches(image))
            return

        self.warned_no_cake = False

        u, v = (round(value) for value in detection["center_px"])
        center_base = self.camera.pixel_to_frame(u, v, "base_link")
        if center_base is not None:
            detection["center_base_m"] = list(center_base)

        boundary_pixels = sample_inset_boundary(mask)
        boundary_base = []
        for u, v in boundary_pixels:
            point = self.camera.pixel_to_frame(int(u), int(v), "base_link")
            if point is not None:
                boundary_base.append(list(point))
        detection["boundary_base_m"] = boundary_base
        detection["boundary_sample_count"] = int(len(boundary_pixels))
        detection["boundary_mapped_count"] = len(boundary_base)
        detection["frame_id"] = "base_link"
        detection["units"] = "m"

        result = String()
        result.data = json.dumps(detection)
        self.result_pub.publish(result)

        self.publish_preview(image, detection, fitted_contour)

    def publish_preview(self, image, detection=None, fitted_contour=None,
                        sample_regions=None):
        """Publish the BGR preview, including sample regions without a cake."""
        preview = make_preview(
            image, detection, fitted_contour, sample_regions)
        preview_msg = Image()
        preview_msg.height, preview_msg.width = preview.shape[:2]
        preview_msg.encoding = "bgr8"
        preview_msg.is_bigendian = 0
        preview_msg.step = preview_msg.width * 3
        preview_msg.data = preview.tobytes()
        preview_msg.header.stamp = self.get_clock().now().to_msg()
        preview_msg.header.frame_id = "camera_color_optical_frame"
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
    parser.add_argument("--output", help="Annotated image output path")
    parser.add_argument("--show", action="store_true",
                        help="Open a window with the annotated image")
    args = parser.parse_args()

    if args.threshold < 0:
        parser.error("--threshold must be nonnegative")
    if not 0 <= args.min_saturation <= 255:
        parser.error("--min-saturation must be between 0 and 255")
    if args.smooth_kernel_size != 0 and (
            args.smooth_kernel_size < 3 or args.smooth_kernel_size % 2 == 0):
        parser.error("--smooth-kernel-size must be 0 or an odd integer >= 3")
    if not 0 < args.min_area_fraction < 1:
        parser.error("--min-area-fraction must be between 0 and 1")

    image_path = Path(args.image)
    image = cv2.imread(str(image_path))
    if image is None:
        parser.error(f"Could not read image: {image_path}")

    try:
        detection, fitted_contour, mask = find_cake(
            image, threshold=args.threshold,
            min_area_fraction=args.min_area_fraction,
            min_saturation=args.min_saturation,
            smooth_kernel_size=args.smooth_kernel_size)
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

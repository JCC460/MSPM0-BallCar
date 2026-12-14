from maix import app, camera, display, err, http, image, nn, pinmap, time, uart
import socket
import psutil
from struct import pack


# H-problem ball balance vision, kept separate from the existing steel-ball app.
MODEL_PATH = "/root/models/steel_ball/steel_ball.mud"

# Encode every second annotated frame. This keeps the control/UART loop more
# responsive while still providing a smooth browser preview.
STREAM_EVERY_N_FRAMES = 2
STREAM_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><title>H Ball Vision</title></head>
<body style="margin:0;background:#111;color:#eee;text-align:center;font-family:sans-serif">
<h3>H Ball Balance Vision</h3><img src="/stream" style="max-width:100%;height:auto">
</body></html>"""


def get_ipv4_addresses():
    addresses = []
    for interface, entries in psutil.net_if_addrs().items():
        for entry in entries:
            if entry.family != socket.AF_INET or entry.address == "127.0.0.1":
                continue
            addresses.append((interface, entry.address))
    return addresses


def choose_viewer_address(addresses):
    # Prefer WiFi/LAN over the USB virtual NIC at 10.20.42.1.
    for interface, address in addresses:
        name = interface.lower()
        if ("wlan" in name or "wifi" in name or name.startswith("wl")) and address != "10.20.42.1":
            return address
    for _, address in addresses:
        if address != "10.20.42.1":
            return address
    return addresses[0][1] if addresses else None

UART_DEVICE = "/dev/ttyS2"
UART_BAUD = 115200
UART_TX_PIN = "B0"
UART_RX_PIN = "B1"

# Horizontal ball rod calibration. P0 is the physical left (-12.5 cm) end;
# P1 is the physical right (+12.5 cm) end.
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480

CAMERA_FPS = 60
AXIS_P0 = (70, 240)
AXIS_P1 = (570, 240)
ROD_LENGTH_MM = 250.0
# A detection center must stay inside this narrow corridor around the visible
# pipe centerline. Tune in the range 22..34 if the camera height changes.
PIPE_HALF_WIDTH_PX = 24.0
TICK_POSITIONS_MM = (-125.0, -50.0, 0.0, 50.0, 125.0)
CENTER_TOLERANCE_MM = 10.0

# Only detections whose center is inside the middle third of the image may be
# tracked. For the 640x480 model this is the horizontal band y=160..319.
BALL_ROI_TOP = IMAGE_HEIGHT // 3
BALL_ROI_BOTTOM = IMAGE_HEIGHT * 2 // 3

DETECT_CONFIDENCE = 0.10
ACQUIRE_CONFIDENCE = 0.10
IOU_THRESHOLD = 0.45
MIN_BOX_SIZE = 7
MAX_BOX_SIZE = 170
MIN_ASPECT = 0.45
MAX_ASPECT = 2.20

# Short protection only. A false old position is discarded quickly.
CONFIRM_FRAMES = 2
PREDICT_FRAMES = 2
DROP_FRAMES = 4
MAX_ALONG_JUMP_PX = 120.0
POSITION_ALPHA = 0.62
VELOCITY_ALPHA = 0.32


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def ticks_diff(now, old):
    # ticks_ms is monotonic for the duration of a competition run.
    return now - old


class AxisCalibration:
    def __init__(self, p0, p1, length_mm):
        self.x0 = float(p0[0])
        self.y0 = float(p0[1])
        self.x1 = float(p1[0])
        self.y1 = float(p1[1])
        self.dx = self.x1 - self.x0
        self.dy = self.y1 - self.y0
        self.length2 = self.dx * self.dx + self.dy * self.dy
        if self.length2 < 100.0:
            raise ValueError("AXIS_P0 and AXIS_P1 are too close")
        self.length_px = self.length2 ** 0.5
        self.length_mm = float(length_mm)

    def project(self, x, y):
        qx = float(x) - self.x0
        qy = float(y) - self.y0
        t = (qx * self.dx + qy * self.dy) / self.length2
        perpendicular = abs(qx * self.dy - qy * self.dx) / self.length_px
        along_px = t * self.length_px
        position_mm = (t - 0.5) * self.length_mm
        return t, along_px, perpendicular, position_mm

    def point_at(self, t):
        return int(self.x0 + self.dx * t), int(self.y0 + self.dy * t)

    def point_at_mm(self, position_mm):
        return self.point_at(0.5 + float(position_mm) / self.length_mm)


class Candidate:
    def __init__(self, obj, axis):
        self.obj = obj
        self.cx = obj.x + obj.w * 0.5
        self.cy = obj.y + obj.h * 0.5
        self.t, self.along_px, self.perpendicular, self.position_mm = axis.project(self.cx, self.cy)


def valid_candidates(objects, axis):
    result = []
    for obj in objects:
        if obj.score < DETECT_CONFIDENCE:
            continue
        if obj.w < MIN_BOX_SIZE or obj.h < MIN_BOX_SIZE:
            continue
        if obj.w > MAX_BOX_SIZE or obj.h > MAX_BOX_SIZE:
            continue
        aspect = float(obj.w) / float(obj.h)
        if aspect < MIN_ASPECT or aspect > MAX_ASPECT:
            continue
        candidate = Candidate(obj, axis)
        if candidate.cy < BALL_ROI_TOP or candidate.cy >= BALL_ROI_BOTTOM:
            continue
        # Reject anything beyond the calibrated physical travel endpoints.
        if candidate.t < 0.0 or candidate.t > 1.0:
            continue
        if candidate.perpendicular > PIPE_HALF_WIDTH_PX:
            continue
        result.append(candidate)
    return result


class BallTracker:
    def __init__(self):
        self.active = False
        self.confirmed = False
        self.hits = 0
        self.lost = 0
        self.cx = 0.0
        self.cy = 0.0
        self.w = 0.0
        self.h = 0.0
        self.score = 0.0
        self.along_px = 0.0
        self.position_mm = 0.0
        self.velocity_mm_s = 0.0
        self.last_ms = 0

    def reset(self):
        self.__init__()

    def _acquire(self, candidates, now_ms):
        strong = [c for c in candidates if c.obj.score >= ACQUIRE_CONFIDENCE]
        if not strong:
            return False
        # Prefer confidence and proximity to the calibrated rod axis.
        chosen = max(strong, key=lambda c: c.obj.score * 100.0 - c.perpendicular * 0.18)
        self.active = True
        self.confirmed = False
        self.hits = 1
        self.lost = 0
        self.cx = chosen.cx
        self.cy = chosen.cy
        self.w = float(chosen.obj.w)
        self.h = float(chosen.obj.h)
        self.score = float(chosen.obj.score)
        self.along_px = chosen.along_px
        self.position_mm = chosen.position_mm
        self.velocity_mm_s = 0.0
        self.last_ms = now_ms
        return True

    def update(self, candidates, now_ms):
        if not self.active:
            self._acquire(candidates, now_ms)
            return

        best = None
        best_cost = None
        for candidate in candidates:
            jump = abs(candidate.along_px - self.along_px)
            if jump > MAX_ALONG_JUMP_PX:
                continue
            cost = jump + candidate.perpendicular * 0.25 - candidate.obj.score * 25.0
            if best is None or cost < best_cost:
                best = candidate
                best_cost = cost

        if best is None:
            self.lost += 1
            if self.lost > DROP_FRAMES:
                self.reset()
                self._acquire(candidates, now_ms)
            return

        dt_ms = max(1, ticks_diff(now_ms, self.last_ms))
        raw_velocity = (best.position_mm - self.position_mm) * 1000.0 / dt_ms
        keep = 1.0 - POSITION_ALPHA
        self.cx = self.cx * keep + best.cx * POSITION_ALPHA
        self.cy = self.cy * keep + best.cy * POSITION_ALPHA
        self.w = self.w * keep + float(best.obj.w) * POSITION_ALPHA
        self.h = self.h * keep + float(best.obj.h) * POSITION_ALPHA
        self.along_px = self.along_px * keep + best.along_px * POSITION_ALPHA
        self.position_mm = self.position_mm * keep + best.position_mm * POSITION_ALPHA
        self.velocity_mm_s = self.velocity_mm_s * (1.0 - VELOCITY_ALPHA) + raw_velocity * VELOCITY_ALPHA
        self.score = float(best.obj.score)
        self.last_ms = now_ms
        self.lost = 0
        self.hits += 1
        self.confirmed = self.hits >= CONFIRM_FRAMES

    def state(self):
        if not self.active or not self.confirmed:
            return 0
        return 1 if self.lost == 0 else 2 if self.lost <= PREDICT_FRAMES else 0


class PacketSender:
    """20-byte H-problem frame, protocol version 2."""
    def __init__(self):
        err.check_raise(pinmap.set_pin_function(UART_TX_PIN, "UART2_TX"), "UART2 TX setup failed")
        err.check_raise(pinmap.set_pin_function(UART_RX_PIN, "UART2_RX"), "UART2 RX setup failed")
        self.serial = uart.UART(UART_DEVICE, UART_BAUD)
        self.sequence = 0

    def send(self, tracker, frame_w, frame_h):
        state = tracker.state()
        if state == 0:
            score = lost = cx = cy = box_w = 0
            position_mm = velocity_mm_s = 0
        else:
            score = int(clamp(tracker.score * 100.0, 0, 100))
            lost = int(clamp(tracker.lost, 0, 255))
            cx = int(clamp(tracker.cx, 0, frame_w - 1))
            cy = int(clamp(tracker.cy, 0, frame_h - 1))
            box_w = int(clamp(tracker.w, 0, frame_w))
            position_mm = int(clamp(tracker.position_mm, -32768, 32767))
            velocity_mm_s = int(clamp(tracker.velocity_mm_s, -32768, 32767))

        body = pack(
            "<2sBBBBhhHHHBH",
            b"\xAA\x55", 2, 3, state, score,
            position_mm, velocity_mm_s, cx, cy, box_w, lost, self.sequence,
        )
        checksum = 0
        for value in body[2:]:
            checksum ^= value
        self.serial.write(body + bytes([checksum]))
        self.sequence = (self.sequence + 1) & 0xFFFF


def draw_axis(img, axis):
    # Draw the actual narrow pipe corridor used by valid_candidates().
    normal_x = -axis.dy / axis.length_px
    normal_y = axis.dx / axis.length_px
    ox = normal_x * PIPE_HALF_WIDTH_PX
    oy = normal_y * PIPE_HALF_WIDTH_PX
    p0a = (int(axis.x0 + ox), int(axis.y0 + oy))
    p1a = (int(axis.x1 + ox), int(axis.y1 + oy))
    p0b = (int(axis.x0 - ox), int(axis.y0 - oy))
    p1b = (int(axis.x1 - ox), int(axis.y1 - oy))
    img.draw_line(p0a[0], p0a[1], p1a[0], p1a[1], image.COLOR_GRAY, thickness=1)
    img.draw_line(p0b[0], p0b[1], p1b[0], p1b[1], image.COLOR_GRAY, thickness=1)
    img.draw_line(p0a[0], p0a[1], p0b[0], p0b[1], image.COLOR_GRAY, thickness=1)
    img.draw_line(p1a[0], p1a[1], p1b[0], p1b[1], image.COLOR_GRAY, thickness=1)
    img.draw_string(p0a[0] + 4, p0a[1] + 3, "PIPE DETECT ONLY",
                    color=image.COLOR_GRAY, scale=0.75)

    img.draw_line(int(axis.x0), int(axis.y0), int(axis.x1), int(axis.y1), image.COLOR_YELLOW, thickness=2)

    # Show only the two physical ends, the +/-5 cm targets and midpoint O.
    zone_p0 = axis.point_at_mm(-CENTER_TOLERANCE_MM)
    zone_p1 = axis.point_at_mm(CENTER_TOLERANCE_MM)
    img.draw_line(zone_p0[0], zone_p0[1], zone_p1[0], zone_p1[1], image.COLOR_GREEN, thickness=6)

    label_normal_x = normal_x
    label_normal_y = normal_y
    if label_normal_x < 0.0:
        label_normal_x = -label_normal_x
        label_normal_y = -label_normal_y

    for position_mm in TICK_POSITIONS_MM:
        x, y = axis.point_at_mm(position_mm)
        is_center = abs(position_mm) < 0.1
        is_endpoint = abs(position_mm) > 120.0
        if is_center:
            half = 16
            thickness = 4
            color = image.COLOR_GREEN
            label = "O 0cm"
        elif is_endpoint:
            half = 13
            thickness = 3
            color = image.COLOR_BLUE
            label = "%+.1fcm" % (position_mm / 10.0)
        else:
            half = 10
            thickness = 3
            color = image.COLOR_YELLOW
            label = "%+dcm" % int(position_mm / 10.0)

        x0 = int(x - normal_x * half)
        y0 = int(y - normal_y * half)
        x1 = int(x + normal_x * half)
        y1 = int(y + normal_y * half)
        img.draw_line(x0, y0, x1, y1, color, thickness=thickness)

        if is_center:
            img.draw_circle(x, y, 7, image.COLOR_GREEN, thickness=2)
        elif is_endpoint:
            img.draw_circle(x, y, 5, image.COLOR_BLUE, thickness=2)

        label_distance = half + 10
        img.draw_string(x + int(label_normal_x * label_distance),
                        y + int(label_normal_y * label_distance) - 6,
                        label, color=color, scale=0.75)


def draw_tracker(img, tracker, axis):
    state = tracker.state()
    if state == 0:
        img.draw_string(4, 28, "BALL LOST", color=image.COLOR_RED)
        return

    x = int(tracker.cx - tracker.w * 0.5)
    y = int(tracker.cy - tracker.h * 0.5)
    color = image.COLOR_GREEN if state == 1 else image.COLOR_GRAY
    img.draw_rect(x, y, int(tracker.w), int(tracker.h), color=color, thickness=2)
    img.draw_cross(int(tracker.cx), int(tracker.cy), color=color, size=8, thickness=2)
    center_x, center_y = axis.point_at_mm(0.0)
    center_ok = abs(tracker.position_mm) <= CENTER_TOLERANCE_MM
    center_color = image.COLOR_GREEN if center_ok else image.COLOR_RED
    img.draw_line(center_x, center_y, int(tracker.cx), int(tracker.cy), center_color, thickness=2)
    text = "POS %+.1fcm V %+.0fmm/s S%d" % (
        tracker.position_mm / 10.0, tracker.velocity_mm_s, state,
    )
    img.draw_string(4, 28, text, color=color)
    img.draw_string(4, 50,
                    "CENTER %s ERR %+.1fcm" %
                    ("OK" if center_ok else "OUT", tracker.position_mm / 10.0),
                    color=center_color)


def main():
    print("=== H Ball Vision WiFi V9 HORIZONTAL NO ZOOM ===")
    print("UART2 U2T/B0 -> MSPM0 RX, 115200")
    print("Protocol V2 source=3, sends position_mm and velocity_mm_s")
    print("HTTP JPEG stream enabled; connect MaixCAM2 and viewer to the same LAN")
    print("Axis: left=-12.5cm center=0 right=+12.5cm")
    print("Axis pixels: %s -> %s, pipe half-width=%.1fpx" %
          (AXIS_P0, AXIS_P1, PIPE_HALF_WIDTH_PX))
    print("Ball ROI: y=%d..%d (middle third only)" %
          (BALL_ROI_TOP, BALL_ROI_BOTTOM - 1))

    detector = nn.YOLOv8(model=MODEL_PATH, dual_buff=True)
    cam = camera.Camera(detector.input_width(), detector.input_height(),
                        detector.input_format(), fps=CAMERA_FPS, buff_num=2)
    disp = display.Display()
    axis = AxisCalibration(AXIS_P0, AXIS_P1, ROD_LENGTH_MM)
    tracker = BallTracker()
    sender = PacketSender()

    stream = http.JpegStreamer()
    stream.set_html(STREAM_HTML)
    stream.start()
    addresses = get_ipv4_addresses()
    for interface, address in addresses:
        print("[STREAM] %s -> http://%s:%s" %
              (interface, address, stream.port()))
    viewer_address = choose_viewer_address(addresses)
    viewer_url = ("http://%s:%s" % (viewer_address, stream.port())
                  if viewer_address else "NO LAN - OPEN WIFI SETTINGS")
    print("[STREAM] browser URL: %s" % viewer_url)
    stream_frame_count = 0

    fps_window_start = time.ticks_ms()
    fps_frame_count = 0
    real_fps = 0.0

    while not app.need_exit():
        start_ms = time.ticks_ms()
        img = cam.read()
        objects = detector.detect(img, conf_th=DETECT_CONFIDENCE, iou_th=IOU_THRESHOLD)
        candidates = valid_candidates(objects, axis)
        tracker.update(candidates, start_ms)
        sender.send(tracker, img.width(), img.height())

        draw_axis(img, axis)
        draw_tracker(img, tracker, axis)
        fps_frame_count += 1
        fps_elapsed = ticks_diff(start_ms, fps_window_start)
        if fps_elapsed >= 1000:
            real_fps = fps_frame_count * 1000.0 / max(1, fps_elapsed)
            fps_frame_count = 0
            fps_window_start = start_ms
        img.draw_string(
            4, 4,
            "H-VISION REAL FPS %.1f DET %d CAND %d" %
            (real_fps, len(objects), len(candidates)),
            color=image.COLOR_RED,
        )
        img.draw_string(
            4, img.height() - 20,
            "LAN " + viewer_url,
            color=image.COLOR_BLUE,
            scale=0.8,
        )

        stream_frame_count += 1
        if stream_frame_count >= STREAM_EVERY_N_FRAMES:
            stream.write(img)
            stream_frame_count = 0
        disp.show(img)


if __name__ == "__main__":
    main()

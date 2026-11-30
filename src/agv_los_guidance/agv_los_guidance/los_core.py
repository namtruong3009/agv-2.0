
import math
from dataclasses import dataclass


def wrap(angle):
    """Chuan hoa goc ve khoang -pi den pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


@dataclass
class LOSOutput:
    heading_ref: float
    velocity_ref: float
    cross_track_error: float
    goal_distance: float
    segment_index: int
    goal_reached: bool


class LOSGuidance:

    def __init__(
        self,
        delta_h=0.4,
        r_switch=0.03,
        max_heading_rate=45.0,
        max_speed=0.15,
        goal_tolerance=0.10,
        slowdown_distance=0.5,
        max_cross_track=0.15,
        rotate_threshold=math.pi / 4
    ):

        values = (
            delta_h,
            r_switch,
            max_heading_rate,
            max_speed,
            goal_tolerance,
            slowdown_distance,
            max_cross_track,
            rotate_threshold
        )

        if not all(
            math.isfinite(v) and v > 0
            for v in values
        ):
            raise ValueError(
                'LOS parameters must be finite and positive'
            )

        # Tham so LOS
        self.delta_h = delta_h
        self.r_switch = r_switch

        self.max_heading_rate = math.radians(
            max_heading_rate
        )

        self.max_speed = max_speed
        self.goal_tolerance = goal_tolerance
        self.slowdown_distance = slowdown_distance
        self.max_cross_track = max_cross_track
        self.rotate_threshold = rotate_threshold

        # Trang thai thuat toan
        self.points = []
        self.lengths = []
        self.arc = []

        self.k = 0
        self.prev_heading = 0.0
        self.goal_reached = False

    # ==========================================
    # 1. NHAN DUONG DI TU A*
    # ==========================================

    def set_path(self, points, initial_heading):

        if not math.isfinite(initial_heading):
            raise ValueError('Invalid initial heading')

        clean = []

        # Loai bo waypoint trung nhau
        for x, y in points:

            p = (float(x), float(y))

            if not all(math.isfinite(v) for v in p):
                raise ValueError('Invalid waypoint')

            if not clean or math.dist(clean[-1], p) > 1e-6:
                clean.append(p)

        if len(clean) < 2:
            raise ValueError(
                'At least two distinct waypoints required'
            )

        self.points = clean

        # Chieu dai tung doan duong
        self.lengths = [
            math.dist(a, b)
            for a, b in zip(clean, clean[1:])
        ]

        # Chieu dai tich luy cua duong di
        self.arc = [0.0]

        for length in self.lengths:
            self.arc.append(
                self.arc[-1] + length
            )

        # Reset LOS khi nhan duong moi
        self.k = 0
        self.prev_heading = wrap(initial_heading)
        self.goal_reached = False

    # ==========================================
    # 2. TINH TOAN DOAN DUONG HIEN TAI
    # ==========================================

    def _segment(self, x, y):

        ax, ay = self.points[self.k]
        bx, by = self.points[self.k + 1]

        # Goc phuong tiep tuyen
        pi_h = math.atan2(
            by - ay,
            bx - ax
        )

        dx = x - ax
        dy = y - ay

        # Sai lech doc duong
        xe = (
            dx * math.cos(pi_h)
            + dy * math.sin(pi_h)
        )

        # Sai lech ngang
        ye = (
            -dx * math.sin(pi_h)
            + dy * math.cos(pi_h)
        )

        return pi_h, xe, ye, self.lengths[self.k]

    # ==========================================
    # 3. CAP NHAT THUAT TOAN LOS
    # ==========================================

    def update(self, x, y, yaw, dt):

        if not self.points:
            raise RuntimeError('No path loaded')

        if (
            not all(
                math.isfinite(v)
                for v in (x, y, yaw, dt)
            )
            or dt <= 0
        ):
            raise ValueError('Invalid pose or dt')

        # Waypoint dich
        gx, gy = self.points[-1]

        goal_distance = math.hypot(
            gx - x,
            gy - y
        )

        last = len(self.points) - 2

        # ======================================
        # 4. TU DONG CHUYEN WAYPOINT
        # ======================================

        while True:

            pi_h, xe, ye, length = self._segment(
                x, y
            )

            threshold = min(
                self.r_switch,
                0.5 * length
            )

            if (
                self.k < last
                and length - xe <= threshold
                and abs(ye) <= self.max_cross_track
            ):
                self.k += 1

            else:
                break

        # ======================================
        # 5. KIEM TRA DA DEN DICH
        # ======================================

        if self.goal_reached or (
            self.k == last
            and goal_distance <= self.goal_tolerance
        ):

            self.goal_reached = True

            return LOSOutput(
                heading_ref=wrap(yaw),
                velocity_ref=0.0,
                cross_track_error=ye,
                goal_distance=goal_distance,
                segment_index=self.k,
                goal_reached=True
            )

        # ======================================
        # 6. LUAT DAN DUONG LOS
        # ======================================

        correction = math.atan2(
            -ye,
            self.delta_h
        )

        raw_heading = wrap(
            pi_h + correction
        )

        # Khi gan dich, huong truc tiep ve dich
        if self.k == last and (
            goal_distance <= self.delta_h
            or xe >= length
        ):

            raw_heading = math.atan2(
                gy - y,
                gx - x
            )

        # ======================================
        # 7. GIOI HAN TOC DO THAY DOI HEADING
        # ======================================

        max_step = self.max_heading_rate * dt

        heading_change = wrap(
            raw_heading - self.prev_heading
        )

        heading_change = clamp(
            heading_change,
            -max_step,
            max_step
        )

        heading_ref = wrap(
            self.prev_heading + heading_change
        )

        self.prev_heading = heading_ref

        # ======================================
        # 8. TINH VAN TOC THAM CHIEU
        # ======================================

        # Chieu dai duong con lai
        remaining = (
            self.arc[-1]
            - self.arc[self.k]
            - clamp(xe, 0.0, length)
        )

        # Giam toc khi gan dich
        speed = self.max_speed * clamp(
            max(remaining, goal_distance)
            / self.slowdown_distance,
            0.0,
            1.0
        )

        # Sai so goc huong
        heading_error = max(
            abs(wrap(raw_heading - yaw)),
            abs(wrap(heading_ref - yaw))
        )

        # Giam van toc khi lech huong
        speed *= max(
            0.0,
            math.cos(heading_error)
        )

        # Quay tai cho neu lech huong qua lon
        if heading_error > self.rotate_threshold:
            speed = 0.0

        # ======================================
        # 9. TRA VE KET QUA
        # ======================================

        return LOSOutput(
            heading_ref=heading_ref,
            velocity_ref=speed,
            cross_track_error=ye,
            goal_distance=goal_distance,
            segment_index=self.k,
            goal_reached=False
        )

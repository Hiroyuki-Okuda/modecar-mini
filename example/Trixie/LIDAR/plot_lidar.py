import math
import threading
import time

import pygame
import ydlidar
from lidar_config import MAX_RANGE, PORT, configure_lidar


WINDOW_SIZE = (800, 800)
TARGET_FPS = 30

BACKGROUND = (18, 22, 28)
GRID_COLOR = (55, 63, 72)
AXIS_COLOR = (115, 125, 137)
POINT_COLOR = (65, 210, 255)
TEXT_COLOR = (220, 225, 232)
ERROR_COLOR = (255, 100, 100)


class LidarViewer:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._points: list[tuple[float, float]] = []
        self._scan_error: str | None = None
        self._rotation = math.pi / 2
        self._zoom = 1.0
        self._lr_flip = True
        self._flip_button_rect = pygame.Rect(12, 10, 100, 32)
        self._drag_x: int | None = None
        self._scanner: threading.Thread | None = None

        pygame.init()
        self.screen = pygame.display.set_mode(WINDOW_SIZE, pygame.RESIZABLE)
        pygame.display.set_caption("YDLidar T-mini Plus")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.Font(None, 24)
        self.small_font = pygame.font.Font(None, 20)
        self._background_surface: pygame.Surface | None = None
        self._background_key: tuple[int, int, float] | None = None

        ydlidar.os_init()
        self.laser = ydlidar.CYdLidar()
        try:
            self._configure_lidar()
            if not self.laser.initialize():
                raise RuntimeError(f"Failed to initialize the LIDAR on {PORT}.")
            if not self.laser.turnOn():
                raise RuntimeError("Failed to start the LIDAR.")
        except Exception:
            self.laser.disconnecting()
            pygame.quit()
            raise

        self._scanner = threading.Thread(
            target=self._scan, name="lidar-scanner", daemon=True
        )
        self._scanner.start()

    def _configure_lidar(self) -> None:
        configure_lidar(self.laser, ydlidar)

    def _scan(self) -> None:
        scan = ydlidar.LaserScan()
        try:
            while not self._stop_event.is_set():
                if self.laser.doProcessSimple(scan):
                    points = []
                    for point in scan.points:
                        angle = point.angle
                        distance = point.range
                        if (
                            math.isfinite(angle)
                            and math.isfinite(distance)
                            and 0 < distance <= MAX_RANGE
                        ):
                            points.append(
                                (
                                    distance * math.cos(angle),
                                    distance * math.sin(angle),
                                )
                            )
                    with self._lock:
                        self._points = points
                else:
                    time.sleep(0.05)
        except Exception as error:
            with self._lock:
                self._scan_error = str(error)
            self._stop_event.set()
        finally:
            try:
                self.laser.turnOff()
            finally:
                self.laser.disconnecting()

    def _grid_step(self, view_range: float) -> float:
        target_step = view_range / 5
        exponent = math.floor(math.log10(target_step))
        scale = 10**exponent
        fraction = target_step / scale
        if fraction <= 1:
            multiplier = 1
        elif fraction <= 2:
            multiplier = 2
        elif fraction <= 5:
            multiplier = 5
        else:
            multiplier = 10
        return multiplier * scale

    def _draw_background(self, size: tuple[int, int], view_range: float) -> None:
        width, height = size
        surface = pygame.Surface(size)
        surface.fill(BACKGROUND)
        center = (width // 2, height // 2)
        pixels_per_meter = min(width, height) * 0.46 / view_range
        step = self._grid_step(view_range)

        radius = step
        while radius < view_range:
            radius_pixels = round(radius * pixels_per_meter)
            pygame.draw.circle(surface, GRID_COLOR, center, radius_pixels, 1)
            label = self.small_font.render(f"{radius:g} m", True, AXIS_COLOR)
            surface.blit(
                label,
                (center[0] + radius_pixels + 4, center[1] - label.get_height()),
            )
            radius += step

        half_width = round(view_range * pixels_per_meter)
        half_height = half_width
        pygame.draw.line(
            surface,
            AXIS_COLOR,
            (center[0] - half_width, center[1]),
            (center[0] + half_width, center[1]),
            1,
        )
        pygame.draw.line(
            surface,
            AXIS_COLOR,
            (center[0], center[1] - half_height),
            (center[0], center[1] + half_height),
            1,
        )
        pygame.draw.circle(surface, (245, 190, 70), center, 4)
        self._background_surface = surface
        self._background_key = (width, height, self._zoom)

    def _draw(self) -> None:
        width, height = self.screen.get_size()
        view_range = MAX_RANGE / self._zoom
        background_key = (width, height, self._zoom)
        if self._background_key != background_key:
            self._draw_background((width, height), view_range)
        if self._background_surface is not None:
            self.screen.blit(self._background_surface, (0, 0))

        with self._lock:
            points = self._points
            scan_error = self._scan_error

        center_x, center_y = width // 2, height // 2
        pixels_per_meter = min(width, height) * 0.46 / view_range
        cos_rotation = math.cos(self._rotation)
        sin_rotation = math.sin(self._rotation)
        for x, y in points:
            rotated_x = x * cos_rotation - y * sin_rotation
            rotated_y = x * sin_rotation + y * cos_rotation
            if self._lr_flip:
                rotated_x = -rotated_x
            pixel_x = round(center_x + rotated_x * pixels_per_meter)
            pixel_y = round(center_y - rotated_y * pixels_per_meter)
            if 0 <= pixel_x < width and 0 <= pixel_y < height:
                pygame.draw.circle(self.screen, POINT_COLOR, (pixel_x, pixel_y), 3)

        button_color = (40, 125, 155) if self._lr_flip else (65, 72, 82)
        pygame.draw.rect(
            self.screen, button_color, self._flip_button_rect, border_radius=5
        )
        pygame.draw.rect(
            self.screen, AXIS_COLOR, self._flip_button_rect, width=1, border_radius=5
        )
        flip_label = self.font.render("LR FLIP", True, TEXT_COLOR)
        self.screen.blit(flip_label, flip_label.get_rect(center=self._flip_button_rect.center))

        title = self.font.render("YDLidar T-mini Plus", True, TEXT_COLOR)
        self.screen.blit(title, (self._flip_button_rect.right + 12, 14))
        if scan_error:
            message = f"LIDAR error: {scan_error}"
            color = ERROR_COLOR
        elif points:
            message = (
                f"Points: {len(points)}  |  "
                f"Rotation: {math.degrees(self._rotation):.1f} deg  |  "
                "Wheel: zoom, left-drag: rotate"
            )
            color = TEXT_COLOR
        else:
            message = "Waiting for LIDAR data..."
            color = TEXT_COLOR
        status = self.small_font.render(message, True, color)
        self.screen.blit(status, (12, height - status.get_height() - 10))
        pygame.display.flip()

    def _handle_event(self, event: pygame.event.Event) -> bool:
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.VIDEORESIZE:
            self.screen = pygame.display.set_mode(event.size, pygame.RESIZABLE)
            self._background_key = None
        elif event.type == pygame.MOUSEWHEEL and event.y != 0:
            self._zoom = (
                min(10.0, self._zoom * 1.2)
                if event.y > 0
                else max(0.2, self._zoom / 1.2)
            )
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self._flip_button_rect.collidepoint(event.pos):
                self._lr_flip = not self._lr_flip
            else:
                self._drag_x = event.pos[0]
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self._drag_x = None
        elif event.type == pygame.MOUSEMOTION and self._drag_x is not None:
            self._rotation += (event.pos[0] - self._drag_x) * 0.01
            self._drag_x = event.pos[0]
        elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
            return False
        return True

    def show(self) -> None:
        running = True
        try:
            while running:
                for event in pygame.event.get():
                    running = self._handle_event(event) and running
                self._draw()
                self.clock.tick(TARGET_FPS)
        finally:
            self._stop_event.set()
            if self._scanner is not None and self._scanner.is_alive():
                self._scanner.join()
            pygame.quit()


def main() -> None:
    viewer = LidarViewer()
    viewer.show()


if __name__ == "__main__":
    main()

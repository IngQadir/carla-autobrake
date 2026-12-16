#!/usr/bin/env python
"""
Manual CARLA driving with Forward Collision Warning (FCW) and
Automatic Emergency Braking (AEB) based on Time-to-Collision (TTC).

Controls:
    W            - throttle
    S            - brake (hold while stopped to reverse)
    A / D        - steer left / right
    SPACE        - handbrake
    ESC or Q     - quit

Behavior (decision logic lives in aeb_logic.py):
    TTC < 2.6 s  -> FCW: flashing warning on the HUD (message only)
    TTC < 1.6 s  -> partial braking (40 %), throttle cut, message + low beep
    TTC < 0.8 s  -> full braking, held until the car is at standstill, message + high beep
    Standstill hold: while the obstacle is still close, the brake stays on and W is blocked;
    pressing W then shows "ACCELERATOR BLOCKED" and beeps. Reverse (S) is still allowed.
TTC = distance / closing speed, using the speed of the object ahead.
"""

import array
import glob
import math
import os
import sys
import threading
import time

try:
    import winsound            # Windows only: fallback for the warning beeps
except ImportError:
    winsound = None

# --- Make sure the carla .egg is importable if needed (safe to leave even with pip install) ---
try:
    sys.path.append(glob.glob('../carla/dist/carla-*%d.%d-%s.egg' % (
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

import carla

try:
    import pygame
    from pygame.locals import K_w, K_s, K_a, K_d, K_SPACE, K_ESCAPE, K_q
except ImportError:
    raise RuntimeError('cannot import pygame, make sure the pygame package is installed')

from aeb_logic import AebController, AebState

# --------------------------------------------------------------------------------------
# Tunable parameters
# --------------------------------------------------------------------------------------
SENSOR_RANGE = 80.0          # meters - obstacle sensor range (long enough for oncoming traffic:
                             # 2.6 s warning at 30 m/s closing speed needs ~78 m)
SENSOR_HIT_RADIUS = 0.6      # m - half width of the sensor sweep (stays inside the own lane)
MIN_VALID_DISTANCE = 0.2     # m - readings below this are treated as sensor artefacts
DETECTION_TIMEOUT = 0.3      # s - forget a detection if no new event arrives within this time
WINDOW_WIDTH = 960
WINDOW_HEIGHT = 540
VEHICLE_BLUEPRINT = 'vehicle.tesla.model3'
DEBUG = False                 # print every detected obstacle to the console
SOUND = True                  # warning beeps (set False to mute)
SOUND_VERSION = 3             # shown at start-up, to check the right file is running
LOW_BEEP_HZ = 600             # partial braking
HIGH_BEEP_HZ = 1800           # full braking / accelerator blocked

STATE_COLORS = {
    AebState.NORMAL: (60, 255, 60),
    AebState.FCW: (255, 200, 0),
    AebState.PARTIAL_BRAKE: (255, 120, 0),
    AebState.FULL_BRAKE: (255, 40, 40),
}
STATE_TEXT = {
    AebState.NORMAL: 'OK - drive normally',
    AebState.FCW: 'COLLISION WARNING!',
    AebState.PARTIAL_BRAKE: 'AEB: PARTIAL BRAKING',
    AebState.FULL_BRAKE: 'AEB: FULL BRAKING',
}
HOLD_TEXT = 'AEB: HOLD - OBSTACLE AHEAD'
BLOCKED_TEXT = 'ACCELERATOR BLOCKED BY AEB!'


class Beeper:
    """Warning tones: winsound on Windows, pygame.mixer elsewhere, otherwise silent."""

    def __init__(self):
        print('FCW/AEB script, sound version %d' % SOUND_VERSION)
        self.backend = None
        self.next_beep = 0.0
        if not SOUND:
            print('sound: muted (SOUND = False)')
            return
        if winsound is not None:
            # Windows: the built-in beep works reliably, no audio setup needed
            self.backend = 'winsound'
            print('sound: winsound (Windows beep)')
        else:
            try:
                if not pygame.mixer.get_init():
                    pygame.mixer.init(44100, -16, 1, 512)
                self.rate, _, self.channels = pygame.mixer.get_init()
                self.low = self._tone(LOW_BEEP_HZ, 0.18)
                self.high = self._tone(HIGH_BEEP_HZ, 0.10)
                self.backend = 'pygame'
                print('sound: pygame.mixer (%d Hz, %d channel(s))' % (self.rate, self.channels))
            except Exception as exc:
                print('sound disabled:', exc)
        self.test()

    def _tone(self, freq, duration, volume=0.6):
        n = int(self.rate * duration)
        fade = max(1, int(self.rate * 0.005))     # 5 ms fade in/out, avoids clicks
        samples = array.array('h')
        for i in range(n):
            env = min(1.0, i / fade, (n - i) / fade)
            value = int(32767 * volume * env * math.sin(2 * math.pi * freq * i / self.rate))
            samples.extend([value] * self.channels)
        return pygame.mixer.Sound(buffer=samples.tobytes())

    def _play(self, high):
        if self.backend == 'pygame':
            (self.high if high else self.low).play()
        elif self.backend == 'winsound':
            freq, ms = (HIGH_BEEP_HZ, 100) if high else (LOW_BEEP_HZ, 180)
            # winsound.Beep blocks, so run it in a thread to keep the simulation smooth
            threading.Thread(target=winsound.Beep, args=(freq, ms), daemon=True).start()

    def test(self):
        """Short low + high beep at start-up, so you can hear that sound works."""
        if self.backend:
            self._play(False)
            time.sleep(0.3)
            self._play(True)

    def update(self, state, moving, throttle_blocked):
        """Call once per frame; plays a beep pattern that matches the situation."""
        if not self.backend:
            return
        if throttle_blocked:
            high, interval = True, 0.2        # driver presses W while AEB holds the car
        elif state == AebState.FULL_BRAKE and moving:
            high, interval = True, 0.25       # full emergency braking
        elif state == AebState.PARTIAL_BRAKE:
            high, interval = False, 0.5       # partial braking
        else:
            return                            # NORMAL, FCW (message only), silent hold
        now = time.time()
        if now >= self.next_beep:
            self._play(high)
            self.next_beep = now + interval


def speed_along(velocity, forward):
    """Component of a velocity vector along a (unit) forward vector, in m/s."""
    return velocity.x * forward.x + velocity.y * forward.y + velocity.z * forward.z


class AutoBrakeVehicle:
    def __init__(self, world):
        self.world = world
        self.blueprint_library = world.get_blueprint_library()

        # --- FCW / AEB ---
        self.aeb = AebController()
        self.ego_speed = 0.0
        self.object_speed = 0.0
        self.throttle_blocked = False   # driver presses W while AEB holds the car

        # --- Spawn the vehicle ---
        vehicle_bp = self.blueprint_library.filter(VEHICLE_BLUEPRINT)[0]
        spawn_points = world.get_map().get_spawn_points()
        self.vehicle = world.spawn_actor(vehicle_bp, spawn_points[0])

        # --- Chase camera ---
        camera_bp = self.blueprint_library.find('sensor.camera.rgb')
        camera_bp.set_attribute('image_size_x', str(WINDOW_WIDTH))
        camera_bp.set_attribute('image_size_y', str(WINDOW_HEIGHT))
        camera_transform = carla.Transform(carla.Location(x=-5.5, z=2.8), carla.Rotation(pitch=-15))
        self.camera = world.spawn_actor(camera_bp, camera_transform, attach_to=self.vehicle)
        self.surface = None
        self.camera.listen(self._on_camera_image)

        # --- Forward obstacle detector ---
        obstacle_bp = self.blueprint_library.find('sensor.other.obstacle')
        obstacle_bp.set_attribute('distance', str(SENSOR_RANGE))
        obstacle_bp.set_attribute('hit_radius', str(SENSOR_HIT_RADIUS))
        obstacle_bp.set_attribute('only_dynamics', 'false')  # also static objects (walls, buildings)
        # Sensor just in front of the bumper and high enough that the sweep does not touch
        # the car's own body or the road surface (otherwise it reports an obstacle at 0 m).
        obstacle_transform = carla.Transform(carla.Location(x=2.6, z=1.0))
        self.obstacle_sensor = world.spawn_actor(obstacle_bp, obstacle_transform, attach_to=self.vehicle)

        self.obstacle_distance = None
        self.obstacle_actor = None
        self.obstacle_type = ''
        self._last_debug = 0.0
        self.last_detection_time = 0.0
        self.obstacle_sensor.listen(self._on_obstacle)


    # ----------------------------------------------------------------- sensor callbacks
    def _on_camera_image(self, image):
        array = bytearray(image.raw_data)
        self.surface = pygame.image.frombuffer(array, (image.width, image.height), 'BGRA')

    def _on_obstacle(self, event):
        # Ignore hits on our own car and implausible zero-distance readings
        if event.other_actor is not None and event.other_actor.id == self.vehicle.id:
            return
        if event.distance < MIN_VALID_DISTANCE:
            return
        self.obstacle_distance = event.distance
        self.obstacle_actor = event.other_actor
        self.last_detection_time = time.time()
        try:
            self.obstacle_type = event.other_actor.type_id
        except Exception:
            self.obstacle_type = '?'
        if DEBUG and time.time() - self._last_debug > 0.5:
            self._last_debug = time.time()
            print('[obstacle] %-35s dist=%5.1f m  ego=%5.1f km/h  TTC=%s' % (
                self.obstacle_type, event.distance, self.ego_speed * 3.6,
                '--' if math.isinf(self.aeb.ttc) else '%.2f s' % self.aeb.ttc))

    def _obstacle_is_fresh(self):
        return (time.time() - self.last_detection_time) < DETECTION_TIMEOUT

    # ----------------------------------------------------------------- perception
    def _measure(self):
        """Return (distance or None, ego speed, object speed) along the ego heading."""
        forward = self.vehicle.get_transform().get_forward_vector()
        self.ego_speed = speed_along(self.vehicle.get_velocity(), forward)

        if not self._obstacle_is_fresh() or self.obstacle_distance is None:
            self.object_speed = 0.0
            return None, self.ego_speed, 0.0

        actor = self.obstacle_actor
        try:
            self.object_speed = speed_along(actor.get_velocity(), forward) if actor else 0.0
        except RuntimeError:
            self.object_speed = 0.0   # actor was destroyed meanwhile
        return self.obstacle_distance, self.ego_speed, self.object_speed

    # ----------------------------------------------------------------- control
    def get_control(self, keys):
        control = carla.VehicleControl()

        # --- Driver request ---
        steer = 0.0
        if keys[K_a]:
            steer -= 0.5
        if keys[K_d]:
            steer += 0.5
        control.steer = steer
        control.hand_brake = keys[K_SPACE]

        throttle, brake, reverse = 0.0, 0.0, False
        if keys[K_s]:
            if self.ego_speed > 0.5:
                brake = 1.0                    # moving forward -> S brakes
            else:
                reverse, throttle = True, 0.6  # stopped -> S reverses
        elif keys[K_w]:
            throttle = 0.7
        else:
            brake = 0.3                        # gentle coast-to-stop

        # --- FCW / AEB arbitration ---
        distance, ego_speed, object_speed = self._measure()
        state, aeb_brake = self.aeb.update(distance, max(ego_speed, 0.0), object_speed)

        self.throttle_blocked = keys[K_w] and state == AebState.FULL_BRAKE

        if aeb_brake > 0.0 and not reverse:
            throttle = 0.0                     # AEB overrides the driver's throttle
            brake = max(brake, aeb_brake)      # driver may always brake harder

        control.throttle = throttle
        control.brake = brake
        control.reverse = reverse
        return control

    def destroy(self):
        for actor in (self.camera, self.obstacle_sensor, self.vehicle):
            if actor is not None:
                actor.destroy()


def draw_banner(display, big_font, message, color, y):
    banner = pygame.Surface((WINDOW_WIDTH, 50), pygame.SRCALPHA)
    banner.fill((*color, 170))
    display.blit(banner, (0, y - 25))
    text = big_font.render(message, True, (255, 255, 255))
    display.blit(text, text.get_rect(center=(WINDOW_WIDTH // 2, y)))


def draw_hud(display, font, big_font, car):
    state = car.aeb.state
    color = STATE_COLORS[state]
    message = HOLD_TEXT if car.aeb.holding else STATE_TEXT[state]

    # Flashing banner for warning / braking (steady while the car is held)
    if state != AebState.NORMAL and (car.aeb.holding or int(time.time() * 4) % 2 == 0):
        draw_banner(display, big_font, message, color, WINDOW_HEIGHT // 2)

    # Driver presses W while AEB holds the car
    if car.throttle_blocked and int(time.time() * 6) % 2 == 0:
        draw_banner(display, big_font, BLOCKED_TEXT, STATE_COLORS[AebState.FULL_BRAKE],
                    WINDOW_HEIGHT // 2 + 60)

    ttc = car.aeb.ttc
    lines = [
        (message, color),
        ('Speed: %5.1f km/h' % (car.ego_speed * 3.6), (255, 255, 255)),
        ('Obstacle: ' + ('%.1f m' % car.obstacle_distance
                         if car._obstacle_is_fresh() and car.obstacle_distance is not None else '--'),
         (255, 255, 255)),
        ('Object: ' + (car.obstacle_type if car._obstacle_is_fresh() else '--'), (255, 255, 255)),
        ('Object speed: %5.1f km/h' % (car.object_speed * 3.6), (255, 255, 255)),
        ('TTC: ' + ('--' if math.isinf(ttc) else '%.2f s' % ttc), color),
    ]
    for i, (txt, col) in enumerate(lines):
        display.blit(font.render(txt, True, col), (10, 10 + 25 * i))


def main():
    pygame.mixer.pre_init(44100, -16, 1, 512)   # mono 16-bit for the warning beeps
    pygame.init()
    display = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption('CARLA - FCW / AEB (Time-to-Collision)')
    clock = pygame.time.Clock()

    client = carla.Client('localhost', 2000)
    client.set_timeout(15.0)
    world = client.get_world()

    car = None
    try:
        car = AutoBrakeVehicle(world)
        font = pygame.font.SysFont('Arial', 20)
        big_font = pygame.font.SysFont('Arial', 32, bold=True)
        beeper = Beeper()

        running = True
        while running:
            clock.tick(30)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                if event.type == pygame.KEYDOWN and event.key in (K_ESCAPE, K_q):
                    running = False

            keys = pygame.key.get_pressed()
            car.vehicle.apply_control(car.get_control(keys))
            beeper.update(car.aeb.state, car.ego_speed > car.aeb.cfg.standstill_speed,
                          car.throttle_blocked)

            if car.surface is not None:
                display.blit(car.surface, (0, 0))
            draw_hud(display, font, big_font, car)
            pygame.display.flip()

    finally:
        if car is not None:
            car.destroy()
        pygame.quit()
        print('done.')


if __name__ == '__main__':
    main()

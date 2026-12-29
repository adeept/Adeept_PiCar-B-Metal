#!/usr/bin/env python3
# File name   : Robot.py
# Website     : www.Adeept.com
# Author      : Adeept
"""
Behavior layer for Adeept PiCar-B-Metal (ADR012-Metal).

Hardware map (same Robot HAT as the rest of the Adeept Raspberry Pi line):

* PCA9685 @ 0x5F, 50 Hz  -> ch0 steering, ch1 camera pan, ch2 camera tilt
* MotorBank              -> M1 + M2 (rear drive)
* Ultrasonic             -> trigger 23 / echo 24
* LineTracking           -> left 22, middle 27, right 17 (0 = black line)
* LightTracking          -> ADS7830 channel 1
* BatteryMonitor         -> ADS7830 channel 0, 3k/1k divider, 8.4 V pack
* Buzzer 18, OnBoardLED 9/25/11 (V3.4) or 16/25/26 (V3.5+), WS2812 x16
* OLED 128x64 @ 0x3C

Everything above is a driver from Adeept_RaspberryPi_Hardware_Vision
(``Server/Hardware``, ``Server/Motion``, ``Server/Vision``); this file only
composes them and implements the car behavior.  The legacy ``Server/functions.py``
algorithms (automatic, trackLine, keepDistance, trackLight, radarScan) are
reimplemented here on top of that API, keeping their thresholds and angles.
"""
import logging
import os
import subprocess
import threading
import time

import numpy as np
import sherpa_onnx
import yaml

from Hardware import LineTracking, LightTracking, Ultrasonic
from Hardware.BatteryMonitor import BatteryMonitor
from Hardware.Buzzer import Buzzer
from Hardware.LED import OnBoardLED
from Hardware.Motor import MotorBank
from Hardware.OLED import OLED
from Hardware.pca9685 import PCA9685
from Hardware.SystemInfo import SystemInfo
from Hardware.WS2812 import WS2812
from Motion.calibration import ServoCalibration
from Motion.servo_bank import ServoBank

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(_SERVER_DIR, "runtime.yml"), encoding="utf-8") as _f:
    _RUNTIME_CFG = yaml.safe_load(_f) or {}
_SPEECH_CFG = _RUNTIME_CFG.get("speech") or {}
_MOTOR_CFG = _RUNTIME_CFG.get("motor") or {}
_JOG_CFG = _RUNTIME_CFG.get("jog") or {}
_BATTERY_CFG = _RUNTIME_CFG.get("battery") or {}
_CHANNEL_CFG = _RUNTIME_CFG.get("channels") or {}


def _motor_number(value):
    """Accept 1, "1", "M1" and return the integer motor number."""
    text = str(value).strip().upper()
    if text.startswith("M"):
        text = text[1:]
    return int(text)


def _speech_path(path):
    """Speech paths may be absolute, start with ~, or be relative to the repo root."""
    path = os.path.expanduser(str(path))
    return path if os.path.isabs(path) else os.path.join(_ROOT, path)


logger = logging.getLogger(__name__)
__all__ = ["Robot"]


class Robot:
    # PCA9685
    PCA_BUS, PCA_ADDRESS, PWM_FREQ = 1, 0x5F, 50
    # Drive motors: enabled list and direction fix come from runtime.yml
    MOTOR_NUMBERS = tuple(_motor_number(n) for n in (_MOTOR_CFG.get("enabled") or (1, 2)))
    MOTOR_DIRECTION = {_motor_number(k): int(v) for k, v in (_MOTOR_CFG.get("direction") or {}).items()}

    # Servo channels
    STEER_CHANNEL = int(_CHANNEL_CFG.get("steer", 0))
    PAN_CHANNEL = int(_CHANNEL_CFG.get("pan", 1))
    TILT_CHANNEL = int(_CHANNEL_CFG.get("tilt", 2))
    HEAD_CHANNELS = (PAN_CHANNEL, TILT_CHANNEL)

    # Steering
    STEER_DURATION, STEER_SETTLE = 0.12, 0.05
    STEER_LIMIT = 55.0
    STEER_MAX_VEL, STEER_MAX_ACC = 600.0, 15000.0
    # Turn angles from the legacy RPIservo constants (left -50, right +35)
    TURN_LEFT, TURN_RIGHT = -50.0, 35.0

    # Head joints
    HEAD_MAX_VEL, HEAD_MAX_ACC = 300.0, 2000.0
    HEAD_LIMIT = 85.0
    # Press-and-hold jog: degrees per step and step period
    JOG_STEP = float(_JOG_CFG.get("step", 4.0))
    JOG_PERIOD = float(_JOG_CFG.get("period", 0.05))

    # Driving
    DEFAULT_SPEED = 50

    # Buzzer startup chime / WS2812 startup breathing
    STARTUP_BEEP = [["C4", 0.5]]
    WS2812_BREATH = (70, 70, 255)
    WS2812_COUNT, WS2812_BRIGHT = 16, 25

    # Servo ticker
    TICK = 0.01

    # Obstacle avoidance (legacy automaticProcessing: >40 clear, 20..40 scan, <20 back)
    AVOID_SPEED = 30
    AVOID_CLEAR_CM, AVOID_NEAR_CM = 40.0, 20.0
    AVOID_SCAN_OFFSET = 60.0
    AVOID_TURN_LEFT, AVOID_TURN_RIGHT = -50.0, 35.0

    # Keep distance (legacy keepDisProcessing: >30 forward, <20 backward)
    FOLLOW_SPEED, FOLLOW_MIN_CM, FOLLOW_MAX_CM = 30, 20.0, 30.0

    # Line tracking (0 = line seen): left line -> -50, right line -> +35
    LINE_SPEED, LINE_TURN_LEFT, LINE_TURN_RIGHT = 20, -50.0, 35.0

    # Light tracking (legacy lightADC/lightThreshold)
    LIGHT_CENTER, LIGHT_THRESHOLD, LIGHT_SPEED = 127, 15, 30
    LIGHT_TURN_LEFT, LIGHT_TURN_RIGHT = -50.0, 35.0

    # Background mode tick (legacy loops sleep 0.2..0.3 s)
    MODE_TICK = 0.15

    # Speech recognition
    SPEECH_RATE, SPEECH_CHUNK = 16000, 0.2
    SPEECH_DEVICE = _SPEECH_CFG.get("device", "plughw:2,0")
    SPEECH_MODEL = _speech_path(_SPEECH_CFG.get("model", ""))
    SPEECH_TOKENS = _SPEECH_CFG.get("tokens", "")
    SPEECH_ENCODER = _SPEECH_CFG.get("encoder", "")
    SPEECH_DECODER = _SPEECH_CFG.get("decoder", "")
    SPEECH_JOINER = _SPEECH_CFG.get("joiner", "")
    SPEECH_MAP = _SPEECH_CFG.get("commands") or {}
    VOICE_TURN_STEP = 45.0

    # Vision tracking
    VISION_TICK, VISION_TIMEOUT = 0.1, 0.2
    VISION_SPEED, VISION_TURN, VISION_DEADBAND = 22, 30.0, 0.06

    # Radar scan (legacy radarScan: +90 .. -90 offset, theta = 90 - offset)
    SCAN_STEP = 1.0
    SCAN_POINT_DELAY = 0.02
    SCAN_MAX_CM = 50.0

    # OLED status
    OLED_TITLE = "Adeept PiCar-B-Metal"
    STATUS_TICK, NETWORK_TICK = 1.0, 60.0
    MODE_LABELS = {"drive": "DRIVE", "avoid": "AVOID", "line": "LINE",
                   "follow": "FOLLOW", "light": "LIGHT", "speech": "VOICE",
                   "vision_line": "VIS LINE", "vision_color": "VIS COLOR",
                   "vision_motion": "VIS MOTION"}

    # Mode names
    VISION_MODES = ("vision_line", "vision_color", "vision_motion")
    AUTO_MODES = ("avoid", "line", "follow", "light", "speech") + VISION_MODES

    def __init__(self, cal_path=None, vision=None, profile=None):
        # Runtime state
        self._profile = str(profile or "").lower()
        self._lock = threading.RLock()
        self._oled_lock = threading.Lock()
        self._oled_lines = None
        self._network = ("Offline", "-")
        self._network_at = 0.0
        self._status_stop = self._status_thread = None
        self._closed = False
        self._speed = float(self.DEFAULT_SPEED)
        self._direction = 0
        self._steer_offset = 0.0
        self._mode = "drive"
        self._mode_stop = self._mode_thread = None
        # Press-and-hold jog
        self._jog_stop = self._jog_thread = None
        self._jog_channel = None
        # Speech
        self._speech_model = self.SPEECH_MODEL
        self._speech_device = self.SPEECH_DEVICE
        self._recognizer = self._speech_stream = self._speech_proc = None
        # Vision
        self._vision = vision
        self._vision_seq = self._vision_width = 0

        # PCA9685, motors and servo bank
        self._pca = PCA9685(bus_num=self.PCA_BUS, address=self.PCA_ADDRESS, freq=self.PWM_FREQ)
        self._motors = MotorBank(self._pca, motors=self.MOTOR_NUMBERS,
                                 directions=self.MOTOR_DIRECTION)

        count = max(self.STEER_CHANNEL, self.PAN_CHANNEL, self.TILT_CHANNEL) + 1
        self._cal = ServoCalibration.load(path=cal_path, count=count)
        if self._cal.error and "count mismatch" in self._cal.error:
            # A table written for the 16-channel arm robot must not be reused here.
            logger.warning("Ignoring servo calibration: %s", self._cal.error)
            self._cal = ServoCalibration(count=count)
        self._cal_path = cal_path
        config = self._cal.to_config()
        config[self.STEER_CHANNEL].update(max_vel=self.STEER_MAX_VEL, max_acc=self.STEER_MAX_ACC)
        for channel in self.HEAD_CHANNELS:
            config[channel].update(max_vel=self.HEAD_MAX_VEL, max_acc=self.HEAD_MAX_ACC)
        self._bank = ServoBank(pca=self._pca, count=count, config=config)

        joint = self._bank.joints[self.STEER_CHANNEL]
        self._steer_center, self._steer_dir = joint.neutral, joint.direction
        self._steer_limit = min(self.STEER_LIMIT,
                                joint.neutral - joint.min_angle, joint.max_angle - joint.neutral)
        head = self._bank.joints[self.PAN_CHANNEL]
        self._scan_limit = min(self.HEAD_LIMIT, head.neutral - head.min_angle, head.max_angle - head.neutral)
        self._bank.jump_all({ch: j.neutral for ch, j in enumerate(self._bank.joints)})

        # Servo ticker
        self._ticker_stop = threading.Event()
        self._ticker = threading.Thread(target=self._tick_loop, name="robot-servo-tick", daemon=True)
        self._ticker.start()

        # Switches, sensors and peripherals
        self._leds = OnBoardLED()
        self._ultra = Ultrasonic()
        self._line = LineTracking()
        self._light = LightTracking()
        self._battery = BatteryMonitor(
            channel=int(_BATTERY_CFG.get("channel", 0)),
            r_upper=float(_BATTERY_CFG.get("r_upper", 3)),
            r_lower=float(_BATTERY_CFG.get("r_lower", 1)),
            adc_vref=float(_BATTERY_CFG.get("adc_vref", 5.2)),
            full_voltage=float(_BATTERY_CFG.get("full_voltage", 8.4)),
            warning_threshold=float(_BATTERY_CFG.get("warning_threshold", 6.3)),
            ocv_table=_BATTERY_CFG.get("ocv_table"),
        )
        self._buzzer = Buzzer()
        self._system_info = SystemInfo()
        self._ws2812 = WS2812(count=self.WS2812_COUNT, bright=self.WS2812_BRIGHT)

        self._ws2812.start()
        self._ws2812.start_breath(*self.WS2812_BREATH)
        self._buzzer.play(self.STARTUP_BEEP)

        self._oled = None
        try:
            self._oled = OLED()
        except Exception as exc:
            logger.warning("Failed to initialize OLED: %s", exc)

        if self._oled is not None:
            self._oled_status()
            self._status_stop = threading.Event()
            self._status_thread = threading.Thread(target=self._status_loop,
                                                   args=(self._status_stop,),
                                                   name="robot-status", daemon=True)
            self._status_thread.start()

    # ------------------------------------------------------------------
    # status display
    # ------------------------------------------------------------------
    def _network_status(self):
        try:
            config = subprocess.run(["ifconfig", "wlan0"], capture_output=True, text=True, timeout=0.5)
            ip = next((line.split()[1] for line in config.stdout.splitlines()
                       if line.strip().startswith("inet ") and len(line.split()) > 1), "")
            link = subprocess.run(["iw", "dev", "wlan0", "link"],
                                  capture_output=True, text=True, timeout=0.5)
            mode = "Station Mode" if "Connected" in link.stdout else "AP Mode"
        except Exception:
            mode, ip = "", ""
        return mode, ip

    def _battery_text(self):
        try:
            return "%.0f%%" % self._battery.read().percent
        except Exception:
            return "--"

    def _oled_status(self):
        if self._oled is None:
            return
        now = time.monotonic()
        if now - self._network_at >= self.NETWORK_TICK:
            self._network = self._network_status()
            self._network_at = now
        net, ip = self._network
        mode = self.MODE_LABELS.get(self._mode, self._mode)
        profile = "Profile: " + (self._profile if self._profile else "-")
        lines = [self.OLED_TITLE, profile, "Net: " + net, "IP: " + ip,
                 "Bat:  " + self._battery_text(), "Mode: " + mode]
        if lines != self._oled_lines:
            with self._oled_lock:
                try:
                    self._oled.show_lines(lines, font_size=10, line_height=10)
                    self._oled_lines = lines
                except Exception as exc:
                    logger.warning("OLED status failed: %s", exc)

    def _status_loop(self, stop):
        while not stop.wait(self.STATUS_TICK):
            self._oled_status()

    def _tick_loop(self):
        stop, period, last = self._ticker_stop, self.TICK, time.monotonic()
        while not stop.is_set():
            now = time.monotonic()
            with self._lock:
                try:
                    self._bank.update(now - last)
                except Exception as exc:
                    logger.error("servo tick failed: %s", exc)
                    return
            last = now
            stop.wait(max(0.0, period - (time.monotonic() - now)))

    def _stop_ticker(self):
        stop, self._ticker_stop = self._ticker_stop, None
        if stop is not None:
            stop.set()
        thread, self._ticker = self._ticker, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.5)

    def _stop_status(self):
        stop, self._status_stop = self._status_stop, None
        if stop is not None:
            stop.set()
        thread, self._status_thread = self._status_thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def _ensure_open(self):
        if self._closed:
            raise RuntimeError("Robot is closed")

    @property
    def battery(self):
        return self._battery

    @property
    def buzzer(self):
        return self._buzzer

    @property
    def oled(self):
        return self._oled

    @property
    def system_info(self):
        return self._system_info

    @property
    def ws2812(self):
        return self._ws2812

    @property
    def speed(self):
        return self._speed

    @property
    def steering(self):
        """Current steering offset in degrees (negative = left)."""
        return self._steer_offset

    @property
    def head(self):
        """(pan, tilt) offsets in degrees, relative to the calibrated neutral."""
        return tuple(self._bank.joints[ch].to_relative() for ch in self.HEAD_CHANNELS)

    @property
    def mode(self):
        return self._mode

    # ------------------------------------------------------------------
    # drive / steering
    # ------------------------------------------------------------------
    def drive(self, speed=None, direction=1, motor_no=None):
        """Drive motors: speed 0..100 (None = set_speed), direction, motor_no (None = all)."""
        self._ensure_open()
        auto = self._mode in self.AUTO_MODES
        self._stop_mode()
        if auto:
            with self._lock:
                self._center_all()
        with self._lock:
            self._direction = -1 if direction < 0 else 1
            self._apply_throttle(speed, motor_no)

    def _apply_throttle(self, speed=None, motor_no=None):
        speed = self._speed if speed is None else speed
        self._motors.drive(speed, self._direction, motor_no)

    def _drive_at(self, speed, direction):
        """Drive at a mode speed without touching the user's set_speed()."""
        with self._lock:
            self._direction = -1 if direction < 0 else 1
            self._apply_throttle(speed)

    def _coast(self):
        with self._lock:
            self._direction = 0
            self._apply_throttle()

    def forward(self):
        self.drive(self._speed, 1)

    def backward(self):
        self.drive(self._speed, -1)

    def stop(self):
        """Motors off; leaves the steering angle alone."""
        auto = self._mode in self.AUTO_MODES
        self._stop_mode()
        with self._lock:
            self._direction = 0
            self._apply_throttle()
            if auto:
                self._center_all()

    def halt(self):
        """stop() plus steering and head back to their calibrated neutral."""
        auto = self._mode in self.AUTO_MODES
        self.stop()
        if not auto:
            with self._lock:
                self._center_all()

    def set_speed(self, speed):
        speed = max(0.0, min(100.0, float(speed)))
        with self._lock:
            self._speed = speed
            self._apply_throttle()

    def _center_all(self):
        for channel, joint in enumerate(self._bank.joints):
            self._bank.move_to(channel, joint.neutral)
        self._steer_offset = 0.0

    def steer(self, offset, settle=True, duration=None):
        """Steering offset in degrees, negative = left (clamped to the mechanical limits)."""
        self._ensure_open()
        offset = max(-self._steer_limit, min(self._steer_limit, float(offset)))
        if abs(offset - self._steer_offset) < 0.5:
            return offset
        duration = self.STEER_DURATION if duration is None else max(0.0, float(duration))
        with self._lock:
            self._steer_offset = offset
            self._bank.move_to(self.STEER_CHANNEL,
                               self._steer_center + offset * self._steer_dir,
                               duration=duration)
        if settle:
            time.sleep(self.STEER_SETTLE)
        return offset

    def turn(self, offset, speed=None, direction=1):
        """Legacy left/right: leave any running mode, swing the steering, drive off."""
        self.stop()
        self.steer(offset)
        self.drive(speed, direction)

    def turn_left(self):
        self.turn(self.TURN_LEFT)

    def turn_right(self):
        self.turn(self.TURN_RIGHT)

    # ------------------------------------------------------------------
    # camera head (pan / tilt)
    # ------------------------------------------------------------------
    def move_joint(self, channel, offset, duration=None):
        """Move one head joint to a relative offset (0 = calibrated neutral)."""
        if channel not in self.HEAD_CHANNELS:
            raise ValueError("head channel must be one of %s" % (self.HEAD_CHANNELS,))
        self._ensure_open()
        if self._mode != "drive":
            self.stop()
        joint = self._bank.joints[channel]
        with self._lock:
            self._bank.move_to(channel, joint.to_absolute(offset), duration=duration)

    def pan(self, offset, duration=None):
        self.move_joint(self.PAN_CHANNEL, max(-self.HEAD_LIMIT, min(self.HEAD_LIMIT, offset)), duration)

    def tilt(self, offset, duration=None):
        self.move_joint(self.TILT_CHANNEL, max(-self.HEAD_LIMIT, min(self.HEAD_LIMIT, offset)), duration)

    def home(self):
        """Everything back to neutral: steering and camera head."""
        self.stop()
        with self._lock:
            self._center_all()

    def jog_joint(self, channel, direction):
        """Press-and-hold continuous movement of one head joint."""
        if channel not in self.HEAD_CHANNELS:
            raise ValueError("head channel must be one of %s" % (self.HEAD_CHANNELS,))
        self._ensure_open()
        self.jog_stop()
        direction = 1.0 if direction >= 0 else -1.0
        if self._mode != "drive":
            self.stop()
        self._jog_channel = channel
        self._jog_stop = threading.Event()
        self._jog_thread = threading.Thread(
            target=self._jog_loop, args=(channel, direction),
            name="robot-jog-ch%d" % channel, daemon=True)
        self._jog_thread.start()

    def _jog_loop(self, channel, direction):
        stop, period, step = self._jog_stop, self.JOG_PERIOD, self.JOG_STEP
        while not stop.wait(period):
            with self._lock:
                joint = self._bank.joints[channel]
                target = joint.angle if joint.target is None else joint.target
                # Stay inside the calibrated travel: neutral +/- HEAD_LIMIT.
                limit = min(self.HEAD_LIMIT, joint.neutral - joint.min_angle, joint.max_angle - joint.neutral)
                centre = joint.to_absolute(0.0)
                wanted = target + direction * step
                wanted = max(centre - limit, min(centre + limit, wanted))
                self._bank.move_to(channel, wanted)

    def jog_stop(self):
        """Hold every jogging joint at its current angle."""
        stop, self._jog_stop = self._jog_stop, None
        thread, self._jog_thread = self._jog_thread, None
        if stop is not None:
            stop.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.3)
        if self._jog_channel is not None:
            with self._lock:
                self._bank.joints[self._jog_channel].stop()
            self._jog_channel = None

    # ------------------------------------------------------------------
    # switches, lights, buzzer, calibration
    # ------------------------------------------------------------------
    def set_switch(self, port, status):
        """Auxiliary output switch 1/2/3: status 1 = ON, 0 = OFF."""
        with self._lock:
            if self._leds is not None:
                self._leds.set_led(int(port), int(status))

    def light_effect(self, effect, color=None):
        """WS2812 effect: police / breath / flowing / rainbow / off."""
        effect = str(effect or "breath").lower()
        rgb = tuple(int(v) for v in (color or self.WS2812_BREATH))
        with self._lock:
            if effect == "police":
                self._ws2812.start_police()
            elif effect == "flowing":
                self._ws2812.start_flowing(*rgb)
            elif effect == "rainbow":
                self._ws2812.start_rainbow()
            elif effect == "off":
                self._ws2812.stop_animation()
            else:
                self._ws2812.start_breath(*rgb)

    def buzzer_music(self):
        self._buzzer.play_happy_birthday()

    def buzzer_stop(self):
        self._buzzer.stop()

    def calibrate_nudge(self, channel, delta):
        """Shift one servo's neutral by ``delta`` degrees and persist it."""
        joint = self._bank.joints[int(channel)]
        new_neutral = max(joint.min_angle, min(joint.max_angle, joint.neutral + float(delta)))
        with self._lock:
            joint.set_neutral(new_neutral)
            joint.jump(new_neutral)
            if joint is self._bank.joints[self.STEER_CHANNEL]:
                self._steer_center = joint.neutral
                self._steer_limit = min(self.STEER_LIMIT,
                                        joint.neutral - joint.min_angle,
                                        joint.max_angle - joint.neutral)
            self._cal.set(int(channel), neutral=new_neutral)
        self.calibrate_save()
        logger.info("Servo %d neutral -> %.1f", channel, new_neutral)
        return new_neutral

    def calibrate_reset(self, channel):
        """Put the servo back on 90 degrees and persist it."""
        joint = self._bank.joints[int(channel)]
        with self._lock:
            joint.set_neutral(90.0, direction=1)
            joint.jump(90.0)
            if joint is self._bank.joints[self.STEER_CHANNEL]:
                self._steer_center = 90.0
                self._steer_limit = min(self.STEER_LIMIT,
                                        joint.neutral - joint.min_angle,
                                        joint.max_angle - joint.neutral)
            self._cal.set(int(channel), neutral=90.0, direction=1)
        self.calibrate_save()
        logger.info("Servo %d reset to 90 deg", channel)
        return 90.0

    def calibrate_save(self):
        try:
            self._cal.save(self._cal_path)
        except Exception as exc:
            logger.warning("Saving servo calibration failed: %s", exc)

    # ------------------------------------------------------------------
    # automatic modes
    # ------------------------------------------------------------------
    def automatic(self):
        self._start_mode("avoid", self._avoid_step)

    def track_line(self):
        self._start_mode("line", self._line_step)

    def keep_distance(self):
        self._start_mode("follow", self._follow_step)

    def track_light(self):
        self._start_mode("light", self._light_step)

    def vision_line(self):
        self._start_mode("vision_line", self._vision_line_step, self.VISION_TICK, vision_mode="findline")

    def vision_color(self):
        self._start_mode("vision_color", self._vision_color_step, self.VISION_TICK, vision_mode="findColor")

    def vision_motion(self):
        self._start_mode("vision_motion", self._vision_motion_step, self.VISION_TICK, vision_mode="watchDog")

    def speech(self):
        self._start_mode("speech", self._speech_step, 0.0)

    def stop_cv(self):
        """Legacy stopCV: drop any mode, stop the motors, re-centre everything."""
        self._stop_mode()
        with self._lock:
            self._direction = 0
            self._apply_throttle()
            self._center_all()

    def radar_scan(self):
        """Sweep the camera pan servo and record [distance, theta] for <= 50 cm."""
        self._ensure_open()
        self._stop_mode()
        joint = self._bank.joints[self.PAN_CHANNEL]
        lo, hi = -self._scan_limit, self._scan_limit
        result = []
        try:
            self.pan(0, duration=0.3)
            time.sleep(0.3)
            offset = hi
            while offset > lo:
                offset -= self.SCAN_STEP
                with self._lock:
                    joint.jump(joint.to_absolute(offset))
                dist = 0.0
                try:
                    dist = self._ultra.get_distance()
                except Exception:
                    pass
                if dist <= self.SCAN_MAX_CM:
                    result.append([round(dist, 2), round(90.0 - offset, 1)])
                time.sleep(self.SCAN_POINT_DELAY)
        finally:
            with self._lock:
                joint.jump(joint.neutral)
        return result

    # ------------------------------------------------------------------
    # mode plumbing
    # ------------------------------------------------------------------
    def _start_mode(self, mode, step, period=None, vision_mode=None):
        self._ensure_open()
        self._stop_mode()
        if vision_mode is not None and self._vision is not None:
            self._vision.start()
            self._vision.set_mode(vision_mode)
            self._vision_width = self._vision.system().width
            self._vision_seq = self._vision.result_seq()
        with self._lock:
            self._direction = 0
            self._apply_throttle()
            self._center_all()
        self._mode = mode
        self._mode_stop = threading.Event()
        self._mode_thread = threading.Thread(target=self._mode_loop,
                                             args=(step, self._mode_stop, period),
                                             name="robot-" + mode, daemon=True)
        self._mode_thread.start()
        self._oled_status()

    def _stop_mode(self):
        previous = self._mode
        was_vision = self._mode in self.VISION_MODES
        stop, thread = self._mode_stop, self._mode_thread
        self._mode_stop = self._mode_thread = None
        self._mode = "drive"
        if stop is not None:
            stop.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        if was_vision and self._vision is not None and self._vision.is_running():
            self._vision.set_mode("none")
        self._speech_close()
        if previous != "drive":
            self._oled_status()

    def _mode_loop(self, step, stop, period):
        while not stop.is_set():
            try:
                step()
            except Exception as exc:
                if not stop.is_set():
                    logger.error("%s failed: %s", step.__name__, exc)
                return
            stop.wait(self.MODE_TICK if period is None else period)

    # ------------------------------------------------------------------
    # mode steps (legacy algorithms)
    # ------------------------------------------------------------------
    def _scan_distance(self, offset):
        """Park the head at ``offset`` and read the distance.

        Called from inside the avoid loop, so it must not go through
        ``pan()``: that method leaves a running mode, which would tear down
        the very thread calling it.
        """
        joint = self._bank.joints[self.PAN_CHANNEL]
        with self._lock:
            joint.jump(joint.to_absolute(offset))
        time.sleep(0.3)
        return self._ultra.get_distance()

    def _avoid_step(self):
        dist = self._ultra.get_distance()
        if dist > self.AVOID_CLEAR_CM:
            self.steer(0.0, settle=False)
            self._drive_at(self.AVOID_SPEED, 1)
            time.sleep(0.2)
        elif dist >= self.AVOID_NEAR_CM:
            # Too close for a straight line: probe left and right, then back off
            # and swing round the side that has more room (legacy sequence).
            self._coast()
            left = self._scan_distance(+self.AVOID_SCAN_OFFSET)
            right = self._scan_distance(-self.AVOID_SCAN_OFFSET)
            with self._lock:
                head = self._bank.joints[self.PAN_CHANNEL]
                head.jump(head.neutral)
            time.sleep(0.1)
            if left >= right:
                first, second = self.AVOID_TURN_RIGHT, self.AVOID_TURN_LEFT
            else:
                first, second = self.AVOID_TURN_LEFT, self.AVOID_TURN_RIGHT
            self.steer(first, settle=False)
            self._drive_at(self.AVOID_SPEED, -1)
            time.sleep(0.6)
            self.steer(second, settle=False)
            self._drive_at(self.AVOID_SPEED, 1)
            time.sleep(1.2)
            self.steer(0.0, settle=False)
        else:
            self.steer(0.0, settle=False)
            self._drive_at(self.AVOID_SPEED, -1)
            time.sleep(0.3)

    def _line_step(self):
        """0 = black line seen under that sensor, 1 = white (legacy convention)."""
        left, _middle, right = self._line.read()
        if left == 0 and right == 1:
            self.steer(self.LINE_TURN_RIGHT, settle=False)
        elif left == 1 and right == 0:
            self.steer(self.LINE_TURN_LEFT, settle=False)
        else:
            self.steer(0.0, settle=False)
        self._drive_at(self.LINE_SPEED, 1)
        time.sleep(0.1)

    def _follow_step(self):
        """Keep 20..30 cm behind the object in front (legacy hysteresis)."""
        dist = self._ultra.get_distance()
        if dist > self.FOLLOW_MAX_CM:
            self._drive_at(self.FOLLOW_SPEED, 1)
        elif dist < self.FOLLOW_MIN_CM:
            self._drive_at(self.FOLLOW_SPEED, -1)
        else:
            self._coast()
        time.sleep(0.1)

    def _light_step(self):
        """ADC channel 1: darker than 127-15 -> left, brighter than 127+15 -> right."""
        value = self._light.read()
        if value < self.LIGHT_CENTER - self.LIGHT_THRESHOLD:
            self.steer(self.LIGHT_TURN_LEFT, settle=False)
        elif value > self.LIGHT_CENTER + self.LIGHT_THRESHOLD:
            self.steer(self.LIGHT_TURN_RIGHT, settle=False)
        else:
            self.steer(0.0, settle=False)
        self._drive_at(self.LIGHT_SPEED, 1)
        time.sleep(0.2)

    # Vision stepping
    def _vision_result(self):
        seq, result = self._vision.wait_result(self._vision_seq, self.VISION_TIMEOUT)
        if result is None:
            return None
        self._vision_seq = seq
        return result

    def _vision_drive(self, error):
        offset = 0.0 if abs(error) < self.VISION_DEADBAND else error * self.VISION_TURN
        self.steer(offset, settle=False)
        self._drive_at(self.VISION_SPEED, 1)

    def _vision_line_step(self):
        result = self._vision_result()
        if result is None:
            self._coast()
        elif result.line_found:
            self._vision_drive(result.line_error)
        else:
            self._coast()

    def _vision_color_step(self):
        result = self._vision_result()
        if result is None:
            self._coast()
        elif result.color_detected:
            self._vision_drive(result.color_error_x)
        else:
            self._coast()

    def _vision_motion_step(self):
        self._vision_result()

    # ------------------------------------------------------------------
    # speech
    # ------------------------------------------------------------------
    def _speech_open(self):
        model = self._speech_model
        self._recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
            tokens=_speech_path(os.path.join(model, self.SPEECH_TOKENS)),
            encoder=_speech_path(os.path.join(model, self.SPEECH_ENCODER)),
            decoder=_speech_path(os.path.join(model, self.SPEECH_DECODER)),
            joiner=_speech_path(os.path.join(model, self.SPEECH_JOINER)),
            num_threads=1, sample_rate=self.SPEECH_RATE, feature_dim=80,
            enable_endpoint_detection=True, rule1_min_trailing_silence=2.4,
            rule2_min_trailing_silence=1.2, rule3_min_utterance_length=300, provider="cpu")
        self._speech_stream = self._recognizer.create_stream()
        self._speech_proc = subprocess.Popen(
            ["arecord", "-D", self._speech_device, "-f", "S16_LE", "-r", str(self.SPEECH_RATE),
             "-c", "1", "-t", "raw", "-q", "-"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            bufsize=int(self.SPEECH_RATE * self.SPEECH_CHUNK) * 2)

    def _speech_step(self):
        if self._recognizer is None:
            self._speech_open()
        chunk = int(self.SPEECH_RATE * self.SPEECH_CHUNK)
        data = self._speech_proc.stdout.read(chunk * 2)
        if not data:
            raise RuntimeError("microphone stream ended")
        samples = np.frombuffer(data, dtype=np.int16).astype(np.float32) / 32768.0
        self._speech_stream.accept_waveform(self.SPEECH_RATE, samples)
        while self._recognizer.is_ready(self._speech_stream):
            self._recognizer.decode_stream(self._speech_stream)
        if not self._recognizer.is_endpoint(self._speech_stream):
            return
        text = self._recognizer.get_result(self._speech_stream)
        text = (text or "").strip()
        self._recognizer.reset(self._speech_stream)
        command = self.SPEECH_MAP.get(text.upper()) or self.SPEECH_MAP.get(text)
        logger.info("Voice command: %s -> %s", text, command)
        if command:
            self._voice_command(command)

    def _voice_command(self, command):
        if command == "stop":
            self._coast()
        elif command == "forward":
            self._drive_at(self._speed, 1)
        elif command == "backward":
            self._drive_at(self._speed, -1)
        elif command == "left":
            self.steer(-self.VOICE_TURN_STEP)
        elif command == "right":
            self.steer(self.VOICE_TURN_STEP)
        elif command == "lookleft":
            self.pan(+self.VOICE_TURN_STEP)
        elif command == "lookright":
            self.pan(-self.VOICE_TURN_STEP)
        elif command == "up":
            self.tilt(-self.VOICE_TURN_STEP)
        elif command == "down":
            self.tilt(+self.VOICE_TURN_STEP)
        elif command == "home":
            self._coast()
            with self._lock:
                self._center_all()

    def _speech_close(self):
        proc, self._speech_proc = self._speech_proc, None
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=1)
            except Exception:
                pass
        self._recognizer = self._speech_stream = None

    # ------------------------------------------------------------------
    # shutdown
    # ------------------------------------------------------------------
    def close(self):
        if self._closed:
            return
        self._stop_status()
        self._stop_mode()
        self.jog_stop()
        self._closed = True
        self._stop_ticker()
        with self._lock:
            self._motors.close()
            self._bank.close()
            if self._leds is not None:
                self._leds.close()
                self._leds = None
            if self._ultra is not None:
                self._ultra.close()
            if self._line is not None:
                self._line.close()
            if self._light is not None:
                self._light.close()
            self._ultra = self._line = self._light = None
            for device in (self._battery, self._buzzer, self._oled, self._ws2812):
                if device is not None:
                    device.close()
            self._battery = self._buzzer = self._oled = None
            self._system_info = self._ws2812 = None
            self._pca.deinit()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
        return False


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    with Robot() as robot:
        try:
            robot.set_speed(35)
            robot.forward(); time.sleep(1.5)
            robot.stop(); time.sleep(0.5)
            robot.turn_left(); time.sleep(1.2)
            robot.stop(); time.sleep(0.5)
            robot.turn_right(); time.sleep(1.2)
            robot.stop(); time.sleep(0.5)

            robot.pan(+40); time.sleep(0.8)
            robot.tilt(-30); time.sleep(0.8)
            robot.jog_joint(robot.PAN_CHANNEL, -1); time.sleep(1.0)
            robot.jog_stop()
            robot.home(); time.sleep(0.5)

            robot.calibrate_nudge(robot.PAN_CHANNEL, 2)
            robot.calibrate_reset(robot.PAN_CHANNEL)

            robot.automatic(); time.sleep(4)
            robot.stop(); time.sleep(0.5)
            robot.track_line(); time.sleep(3)
            robot.stop(); time.sleep(0.5)
            robot.keep_distance(); time.sleep(3)
            robot.halt()
        except KeyboardInterrupt:
            pass
        finally:
            robot.halt()

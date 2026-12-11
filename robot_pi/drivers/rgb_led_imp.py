# robot_pi/drivers/rgb_led_imp.py
"""Thread-safe, Servo-Noise-Resilient WS281x 8-LED RGB Strip driver (GPIO 10 / SPI0).

Protects against LED lockups when the 8 quadruped leg servos are under load:
1. Lower peak transient draw (`LED_BRIGHTNESS = 42`) to reduce 5V rail brownout spikes
   that can latch up WS2812B internal controllers when 8 servos are holding standing torque.
2. Multi-packet latching (`repeat=3` spaced 4 ms apart on `turn_off_strip` and blink endings)
   so 50 Hz (20 ms) servo PWM ground bounce cannot swallow a single 240 us WS2812B off-packet.
3. Thread-safe `_strip_lock` + `_cmd_generation` preemption so overlapping threads never
   corrupt the SPI/DMA buffer.
"""

import threading
import time
from rpi_ws281x import PixelStrip, Color

# Hardware configuration
LED_COUNT = 8
LED_PIN = 10          # GPIO 10 (SPI0 MOSI)
LED_FREQ_HZ = 800000
LED_DMA = 10
LED_BRIGHTNESS = 42   # Moderated from 64 to prevent 5V rail droop during 8-servo load
LED_INVERT = False
LED_CHANNEL = 0

_strip_lock = threading.RLock()
_last_show_time = 0.0
_cmd_generation = 0

strip = PixelStrip(
    LED_COUNT,
    LED_PIN,
    LED_FREQ_HZ,
    LED_DMA,
    LED_INVERT,
    LED_BRIGHTNESS,
    LED_CHANNEL,
)
strip.begin()


def _safe_show(repeat: int = 1):
    """Calls `strip.show()` under `_strip_lock` with WS2812B reset spacing and optional multi-latch retry."""
    global _last_show_time
    with _strip_lock:
        for i in range(max(1, int(repeat))):
            elapsed = time.time() - _last_show_time
            if elapsed < 0.003:
                time.sleep(0.003 - elapsed)
            strip.show()
            _last_show_time = time.time()
            if i + 1 < repeat:
                time.sleep(0.004)


def _next_generation() -> int:
    global _cmd_generation
    with _strip_lock:
        _cmd_generation += 1
        return _cmd_generation


def _set_all_pixels_unlocked(red: int, green: int, blue: int):
    c = Color(max(0, min(255, int(red))), max(0, min(255, int(green))), max(0, min(255, int(blue))))
    for i in range(LED_COUNT):
        strip.setPixelColor(i, c)


def turn_on_strip_with_color(red, green, blue):
    print(
        "Running function to turn on the whole led strip/plate with values > "
        f"red : {red}, green : {green}, blue : {blue}..."
    )
    with _strip_lock:
        _next_generation()
        _set_all_pixels_unlocked(red, green, blue)
        _safe_show(repeat=2)


def turn_off_strip():
    print("Running function to turn off the whole led strip/plate...")
    with _strip_lock:
        _next_generation()
        _set_all_pixels_unlocked(0, 0, 0)
        # Send 3 off-frames spaced 4 ms apart to cut through any 50 Hz servo ground bounce
        _safe_show(repeat=3)


def turn_on_led_at_index(index, red, green, blue):
    idx = int(index)
    print("Turning on led at index : " + str(idx))
    if idx < 0 or idx >= LED_COUNT:
        print("Index out of range")
        return
    with _strip_lock:
        _next_generation()
        c = Color(max(0, min(255, int(red))), max(0, min(255, int(green))), max(0, min(255, int(blue))))
        strip.setPixelColor(idx, c)
        _safe_show(repeat=2)


def turn_off_led_at_index(index):
    idx = int(index)
    print("Turning off led at index : " + str(idx))
    if idx < 0 or idx >= LED_COUNT:
        return
    with _strip_lock:
        _next_generation()
        strip.setPixelColor(idx, Color(0, 0, 0))
        _safe_show(repeat=2)


def move_pixel_from_left_to_right(red, green, blue):
    gen = _next_generation()
    c_on = Color(max(0, min(255, int(red))), max(0, min(255, int(green))), max(0, min(255, int(blue))))
    c_off = Color(0, 0, 0)

    for i in range(LED_COUNT):
        with _strip_lock:
            if _cmd_generation != gen:
                return
            for j in range(LED_COUNT):
                strip.setPixelColor(j, c_on if j == i else c_off)
            _safe_show(repeat=1)
        time.sleep(0.5)

    with _strip_lock:
        if _cmd_generation == gen:
            _set_all_pixels_unlocked(0, 0, 0)
            _safe_show(repeat=3)
    print("Finished animate!!")


def move_pixel_from_right_to_left(red, green, blue):
    gen = _next_generation()
    c_on = Color(max(0, min(255, int(red))), max(0, min(255, int(green))), max(0, min(255, int(blue))))
    c_off = Color(0, 0, 0)

    for i in range(LED_COUNT - 1, -1, -1):
        with _strip_lock:
            if _cmd_generation != gen:
                return
            for j in range(LED_COUNT):
                strip.setPixelColor(j, c_on if j == i else c_off)
            _safe_show(repeat=1)
        time.sleep(0.5)

    with _strip_lock:
        if _cmd_generation == gen:
            _set_all_pixels_unlocked(0, 0, 0)
            _safe_show(repeat=3)
    print("Finished animate!!")


def animate_running_process(red=0, green=105, blue=105):
    print(f"Playing animation for a process in progress with color ({red}, {green}, {blue})...")
    move_pixel_from_left_to_right(int(red), int(green), int(blue))


def animate_with_color(red=0, green=105, blue=105):
    print(f"Playing animation with custom color ({red}, {green}, {blue})...")
    move_pixel_from_left_to_right(int(red), int(green), int(blue))


def flash_alert():
    print("Flash alert...")
    gen = _next_generation()
    with _strip_lock:
        _set_all_pixels_unlocked(255, 0, 0)
        _safe_show(repeat=2)
    time.sleep(0.8)
    with _strip_lock:
        if _cmd_generation == gen:
            _set_all_pixels_unlocked(0, 0, 0)
            _safe_show(repeat=3)


def blink_oke():
    print("Show confirmation...")
    gen = _next_generation()
    with _strip_lock:
        _set_all_pixels_unlocked(0, 200, 0)
        _safe_show(repeat=2)
    time.sleep(0.45)
    with _strip_lock:
        if _cmd_generation == gen:
            _set_all_pixels_unlocked(0, 0, 0)
            _safe_show(repeat=3)


def blink_warning():
    print("Blink warining...")
    gen = _next_generation()
    with _strip_lock:
        _set_all_pixels_unlocked(255, 255, 0)
        _safe_show(repeat=2)
    time.sleep(0.25)
    with _strip_lock:
        if _cmd_generation == gen:
            _set_all_pixels_unlocked(0, 0, 0)
            _safe_show(repeat=3)

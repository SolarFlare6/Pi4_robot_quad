# robot_pi/init_hooks.py
"""One-time startup initialization hook for the Quadruped Robot.

This script executes exactly once when the robot application initializes:
1. Centers camera Pan/Tilt servos to (90°, 52°).
2. Runs the WS281x RGB LED animation `animate_with_color(255, 0, 255)`.
3. Plays the startup chime `play_list_of_notes(['C4', 'E4', 'G4', 'C5'])`.
4. Uses Piper TTS (`voice_synth.speak`) to announce its local network IP address.
"""

import logging
import socket
from typing import Any, Dict

logger = logging.getLogger("robot.init_hooks")


def get_local_ip() -> str:
    """Determines the robot's active LAN IPv4 address."""
    for target in ("8.8.8.8", "192.168.1.1", "10.0.0.1"):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.settimeout(0.5)
            s.connect((target, 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith("127."):
                return ip
        except Exception:
            pass
        finally:
            try:
                s.close()
            except Exception:
                pass

    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127."):
                return ip
    except Exception:
        pass
    return "127.0.0.1"


def initialize_robot(context: Dict[str, Any] = None) -> bool:
    """Executes one-time startup sequence for the robot.

    Args:
        context: Optional dictionary containing references to active drivers,
                 pan_tilt controller, voice module, etc.

    Returns:
        bool: True if initialization completed successfully.
    """
    logger.info("==========================================")
    logger.info(">>> Initializing Quadruped Robot Hardware <<<")
    logger.info("==========================================")

    try:
        # 0. Center Camera Pan/Tilt Servos (X=90, Y=52)
        if context and "pan_tilt" in context and context["pan_tilt"] is not None:
            pan_tilt = context["pan_tilt"]
            pan_tilt.center()
            logger.info("Camera pan/tilt servos centered to (90, 52).")

        # 1. RGB LED Strip Animation: animate_with_color(R:255, G:0, B:255)
        try:
            from drivers import rgb_led_imp
            logger.info("Running startup LED animation animate_with_color(255, 0, 255)...")
            rgb_led_imp.animate_with_color(255, 0, 255)
        except Exception as e:
            logger.warning("Startup RGB LED animation skipped: %s", e)

        # 2. Tonal Buzzer Startup Melody: play_list_of_notes(['C4', 'E4', 'G4', 'C5'])
        try:
            from drivers import mini_speaker_imp
            notes = ["C4", "E4", "G4", "C5"]
            logger.info("play_list_of_notes() called with notes=%s", notes)
            mini_speaker_imp.play_list_of_notes(notes)
        except Exception as e:
            logger.warning("Startup buzzer melody skipped: %s", e)

        # 3. Voice Synthesizer Greeting with Local IP Address
        local_ip = get_local_ip()
        greeting_text = (
            f"Hello World, I am running on the local network now. "
            f"My IP address is : {local_ip}. "
            f"You can connect through SSH or the Machine Make app"
        )
        logger.info("Speaking startup greeting: '%s'", greeting_text)

        voice_mod = context.get("voice") if isinstance(context, dict) else None
        if voice_mod is not None and hasattr(voice_mod, "speak"):
            voice_mod.speak(greeting_text)
        else:
            try:
                from voice import voice_synth
                voice_synth.speak(greeting_text)
            except Exception as e:
                logger.warning("Startup voice greeting skipped: %s", e)

        print(f"[INIT] Robot initialization hook executed successfully (IP: {local_ip}).")
        return True

    except Exception as exc:
        logger.error("Error during robot startup initialization: %s", exc, exc_info=True)
        return False

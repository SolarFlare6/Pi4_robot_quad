# robot_pi/navigation/autonomy_controller.py
"""Autonomous Mode State Machine, Target-Tracking Body Assist & Stop-Scan-Decide-Move Manager.

Operates in two automatic sub-modes when Autonomous Mode is enabled:
1. **Target Tracking + Body-Turn Assist Mode** (when a target is selected / tracked):
   - The robot stands still and follows the target smoothly using the camera's PID Pan/Tilt servos.
   - If the target approaches or exceeds the camera's horizontal range of motion
     (Left: `cam_pan >= 145°`, Right: `cam_pan <= 35°`, or lost off the left/right edge),
     the robot uses its body legs (`turn_left` / `turn_right`) to rotate toward that direction
     until the target is back within the camera's comfortable range, then returns to standing mode.
2. **Exploration Mode (Stop -> Scan -> Decide -> Move)** (when no target is being tracked):
   - Stands still, scans Left / Center / Right with pauses at each angle, decides on the next move,
     and walks for one gait cycle with 10 Hz mid-stride obstacle interruption.
"""

import asyncio
import logging
import time
from typing import Any, Dict, Optional, Tuple

logger = logging.getLogger("robot.autonomy")


class AutonomyController:
    def __init__(
        self,
        scanner,
        local_mapper,
        network_client,
        locomotion_placeholders,
        voice_synth=None,
        pan_tilt=None,
        tracker=None,
        move_burst_s: float = 2.2,
        settle_before_scan_s: float = 0.45,
        # Camera pan thresholds (deg) where the body turns to assist the camera:
        # Remember: X=90 is center, ->180 is Left, ->0 is Right
        pan_left_body_trigger: float = 145.0,
        pan_left_body_settle: float = 115.0,
        pan_right_body_trigger: float = 35.0,
        pan_right_body_settle: float = 65.0,
    ):
        self.scanner = scanner
        self.local_mapper = local_mapper
        self.net_client = network_client
        self.loco = locomotion_placeholders
        self.voice = voice_synth
        self.pan_tilt = pan_tilt or getattr(scanner, "pt", None)
        self.tracker = tracker
        self.move_burst_s = move_burst_s
        self.settle_before_scan_s = settle_before_scan_s

        self.pan_left_body_trigger = pan_left_body_trigger
        self.pan_left_body_settle = pan_left_body_settle
        self.pan_right_body_trigger = pan_right_body_trigger
        self.pan_right_body_settle = pan_right_body_settle

        self.is_autonomous: bool = False
        self._loop_task: Optional[asyncio.Task] = None

        self.latest_server_command: Optional[Dict[str, Any]] = None
        self.latest_server_command_time: float = 0.0

        # Live camera tracker state updated at 30 Hz from main_robot.py
        self.tracking_active: bool = False
        self.tracking_err_x: float = 0.0
        self.tracking_err_y: float = 0.0
        self.cam_pan: float = 90.0
        self.cam_tilt: float = 52.0
        self._last_active_track_time: float = 0.0
        self._last_active_err_x: float = 0.0
        self._last_active_cam_pan: float = 90.0
        self._body_turn_dir: Optional[str] = None  # None, "left", "right"

    def update_tracking_state(self, tracking_info: Dict[str, Any], cam_angles: Tuple[float, float]):
        """Updated at 30 Hz by `main_robot.py` with the current tracker lock, pixel error, and camera angles."""
        self.cam_pan, self.cam_tilt = float(cam_angles[0]), float(cam_angles[1])
        is_act = bool(tracking_info and tracking_info.get("active"))
        self.tracking_active = is_act
        if is_act:
            self.tracking_err_x = float(tracking_info.get("err_x", 0.0))
            self.tracking_err_y = float(tracking_info.get("err_y", 0.0))
            self._last_active_track_time = time.time()
            self._last_active_err_x = self.tracking_err_x
            self._last_active_cam_pan = self.cam_pan
        else:
            self.tracking_err_x = 0.0
            self.tracking_err_y = 0.0

    def _is_target_tracking_mode(self) -> bool:
        """Returns True if a target is currently locked OR was just lost at the edge of the camera's range (<2.0s ago)."""
        if self.tracking_active or getattr(self.scanner, "paused_by_tracker", False):
            return True
        if (time.time() - self._last_active_track_time) < 2.0:
            if (
                self._last_active_cam_pan >= (self.pan_left_body_trigger - 15.0)
                or self._last_active_cam_pan <= (self.pan_right_body_trigger + 15.0)
                or abs(self._last_active_err_x) >= 110.0
            ):
                return True
        return False

    def set_autonomy(self, enabled: bool):
        """Enables or disables autonomous mode."""
        if self.is_autonomous == enabled:
            return

        self.is_autonomous = enabled
        self._body_turn_dir = None
        logger.info("Autonomous mode changed -> %s", "ENABLED" if enabled else "DISABLED")

        if self.is_autonomous:
            if self.voice and hasattr(self.voice, "speak"):
                self.voice.speak("Autonomous mode activated. Scanning environment.", volume=1.7)

            self.scanner.start()
            self._loop_task = asyncio.create_task(self._autonomy_navigation_loop(), name="AutonomyNavLoop")
        else:
            if self.voice and hasattr(self.voice, "speak"):
                self.voice.speak("Autonomous mode paused. Awaiting manual control.", volume=1.7)

            self.scanner.stop()
            if self._loop_task and not self._loop_task.done():
                self._loop_task.cancel()
            self.loco.stop()

    def receive_server_command(self, cmd_data: Dict[str, Any]):
        """Receives high-level directives from the Performance Server."""
        self.latest_server_command = cmd_data
        self.latest_server_command_time = time.time()

    async def _handle_tracking_body_assist_step(self):
        """Follows the tracked target with the camera while standing still, and turns the robot's body
        only when the target reaches or exceeds the camera's horizontal range of motion.
        """
        pan = self.cam_pan
        err_x = self.tracking_err_x

        if self.tracking_active:
            # Check if target is pushing past the camera's LEFT range of motion (pan -> 180, err_x < 0)
            need_turn_left = (
                (pan >= self.pan_left_body_trigger and err_x <= -15.0)
                or (pan >= 158.0)
                or (pan >= 125.0 and err_x <= -165.0)
            )
            # Check if target is pushing past the camera's RIGHT range of motion (pan -> 0, err_x > 0)
            need_turn_right = (
                (pan <= self.pan_right_body_trigger and err_x >= 15.0)
                or (pan <= 22.0)
                or (pan <= 55.0 and err_x >= 165.0)
            )

            if self._body_turn_dir == "left":
                # Keep turning left until camera comes back inside the left settle threshold or target moves right
                if pan <= self.pan_left_body_settle or err_x > 40.0:
                    logger.info("[Autonomy Track] Target back within camera range (pan=%.1f) -> Stopping body turn.", pan)
                    self._body_turn_dir = None
                    self.loco.stop()
                else:
                    # Gently ease camera pan slightly back toward center as the body rotates left
                    if self.pan_tilt is not None:
                        self.pan_tilt.set_pan(max(self.pan_left_body_settle, pan - 1.2))

            elif self._body_turn_dir == "right":
                # Keep turning right until camera comes back inside the right settle threshold or target moves left
                if pan >= self.pan_right_body_settle or err_x < -40.0:
                    logger.info("[Autonomy Track] Target back within camera range (pan=%.1f) -> Stopping body turn.", pan)
                    self._body_turn_dir = None
                    self.loco.stop()
                else:
                    # Gently ease camera pan slightly back toward center as the body rotates right
                    if self.pan_tilt is not None:
                        self.pan_tilt.set_pan(min(self.pan_right_body_settle, pan + 1.2))

            else:
                # Currently standing still while camera tracks target
                if need_turn_left:
                    logger.info(
                        "[Autonomy Track] Target at camera LEFT limit (pan=%.1f, err_x=%.1f) -> Turning body LEFT",
                        pan, err_x,
                    )
                    self._body_turn_dir = "left"
                    self.loco.turn_left(angle=30.0)
                elif need_turn_right:
                    logger.info(
                        "[Autonomy Track] Target at camera RIGHT limit (pan=%.1f, err_x=%.1f) -> Turning body RIGHT",
                        pan, err_x,
                    )
                    self._body_turn_dir = "right"
                    self.loco.turn_right(angle=30.0)
                else:
                    self.loco.stop()

        else:
            # Target was just lost at the edge of the camera view (<2.0s ago) -> turn body toward where it exited!
            if (
                self._last_active_cam_pan >= (self.pan_left_body_trigger - 15.0)
                or self._last_active_err_x <= -110.0
            ):
                if self._body_turn_dir != "left":
                    logger.info("[Autonomy Track] Target exited camera LEFT view -> Turning body LEFT to re-acquire")
                    self._body_turn_dir = "left"
                    self.loco.turn_left(angle=30.0)
            elif (
                self._last_active_cam_pan <= (self.pan_right_body_trigger + 15.0)
                or self._last_active_err_x >= 110.0
            ):
                if self._body_turn_dir != "right":
                    logger.info("[Autonomy Track] Target exited camera RIGHT view -> Turning body RIGHT to re-acquire")
                    self._body_turn_dir = "right"
                    self.loco.turn_right(angle=30.0)
            else:
                if self._body_turn_dir is not None:
                    self._body_turn_dir = None
                    self.loco.stop()

        await asyncio.sleep(0.10)

    async def _autonomy_navigation_loop(self):
        """Main autonomous loop switching between Target-Tracking Body Assist and Stop-Scan-Decide-Move exploration."""
        logger.info("Autonomy navigation loop entered.")
        try:
            # Ensure the robot starts in standing posture
            self.loco.stand()
            await asyncio.sleep(1.0)

            while self.is_autonomous:
                # =====================================================================
                # MODE A: TARGET TRACKING + BODY-TURN ASSIST
                # =====================================================================
                if self._is_target_tracking_mode():
                    await self._handle_tracking_body_assist_step()
                    continue

                if self._body_turn_dir is not None:
                    self._body_turn_dir = None
                    self.loco.stop()

                # =====================================================================
                # MODE B: EXPLORATION (STAND STILL -> SCAN -> DECIDE -> MOVE)
                # =====================================================================
                # PHASE 1: Stand completely still and scan environment (Left / Center / Right)
                self.loco.stop()
                await asyncio.sleep(self.settle_before_scan_s)
                if not self.is_autonomous:
                    break
                if self._is_target_tracking_mode():
                    continue

                logger.info("[Autonomy] Standing still -> Scanning Left / Center / Right sectors...")
                scan_completed = await self.scanner.perform_standing_scan()
                if not self.is_autonomous:
                    break
                if not scan_completed or self._is_target_tracking_mode():
                    # Interrupted because user selected a target to track!
                    continue

                # PHASE 2: Evaluate fresh perception & make movement decision
                now = time.time()
                server_available = (
                    self.latest_server_command is not None
                    and (now - self.latest_server_command_time) < 1.8
                )

                if server_available and self.latest_server_command:
                    directive = self.latest_server_command.get("command", "stop")
                    speed = float(self.latest_server_command.get("speed", 1.0))
                else:
                    directive = getattr(self.local_mapper, "current_directive", "walk_forward")
                    speed = 0.8

                logger.info("[Autonomy] Scan complete -> Decision: %s (speed=%.2f)", directive, speed)

                # PHASE 3: Execute chosen movement burst with 10 Hz obstacle & tracker interruption
                cmd_clean = directive.lower().strip()
                if cmd_clean == "stop":
                    self.loco.stop()
                    await asyncio.sleep(0.6)
                else:
                    self._dispatch_directive(cmd_clean, speed=speed)
                    move_start = time.time()
                    check_dt = 0.10
                    while self.is_autonomous and (time.time() - move_start) < self.move_burst_s:
                        await asyncio.sleep(check_dt)
                        if self._is_target_tracking_mode():
                            logger.info("[Autonomy] Target selected during walk -> Switching to camera tracking mode.")
                            break
                        if cmd_clean == "walk_forward" and self._is_front_blocked():
                            logger.warning("[Autonomy] Obstacle detected ahead while walking! Stopping immediately.")
                            break
                    self.loco.stop()

        except asyncio.CancelledError:
            pass
        except Exception as e:
            logger.error("Error in autonomy navigation loop: %s", e, exc_info=True)
        finally:
            self._body_turn_dir = None
            self.loco.stop()

    def _is_front_blocked(self) -> bool:
        """Checks at 10 Hz during forward walking whether an obstacle has entered the safety zone ahead."""
        now = time.time()
        server_available = (
            self.latest_server_command is not None
            and (now - self.latest_server_command_time) < 1.8
        )
        if server_available and self.latest_server_command:
            latest_cmd = str(self.latest_server_command.get("command", "walk_forward")).lower().strip()
            front_clear_m = float(self.latest_server_command.get("front_clear_m", 5.0))
            if front_clear_m < 0.55 or latest_cmd != "walk_forward":
                return True
            return False

        local_dir = str(getattr(self.local_mapper, "current_directive", "walk_forward")).lower().strip()
        return local_dir != "walk_forward"

    def _dispatch_directive(self, directive: str, speed: float = 1.0):
        """Calls the corresponding locomotion function."""
        d = directive.lower().strip()
        if d == "walk_forward":
            self.loco.walk_forward(distance=0.5, speed=speed)
        elif d == "walk_backward":
            self.loco.walk_backward(distance=0.5, speed=speed)
        elif d == "turn_left":
            self.loco.turn_left(angle=30.0)
        elif d == "turn_right":
            self.loco.turn_right(angle=30.0)
        elif d == "walk_left":
            self.loco.walk_left(distance=0.5, speed=speed)
        elif d == "walk_right":
            self.loco.walk_right(distance=0.5, speed=speed)
        elif d == "stop":
            self.loco.stop()
        else:
            self.loco.stop()

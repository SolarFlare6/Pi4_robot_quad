# robot_pi/vision/scan_routine.py
"""Deliberate Standing Environment Scan Routine for Autonomous Mode.

Instead of whipping the camera rapidly left and right while the robot is walking,
this scanner executes a structured **Stand-Still Scan** (`perform_standing_scan()`):
- Moves the camera smoothly between Center (90°), Left (125°), Center (90°), and Right (55°).
- Pauses completely still at each viewing angle (~0.5–0.7s) so YOLO26 / LocalMapper can
  capture sharp, blur-free frames of all three sectors before the robot decides where to move.
"""

import asyncio
import logging
from typing import Optional

logger = logging.getLogger("robot.scan")


class LookAroundScanner:
    def __init__(self, pan_tilt_controller):
        self.pt = pan_tilt_controller
        self.is_scanning: bool = False
        self.paused_by_tracker: bool = False
        self._task: Optional[asyncio.Task] = None

        # Scan waypoints & gentle motion parameters
        self.pan_center: float = 90.0
        self.pan_left: float = 125.0   # >90 is left
        self.pan_right: float = 55.0   # <90 is right
        self.tilt_nominal: float = 58.0  # slightly below 52 deg horizontal center to see floor obstacles
        self.step_deg: float = 3.5       # gentle 3.5 deg interpolation step
        self.step_delay: float = 0.06    # ~58 deg/sec smooth slew
        self.dwell_side_s: float = 0.65  # hold still at Left & Right so camera captures multiple sharp frames
        self.dwell_center_s: float = 0.45

    def start(self):
        """Marks scanner as active (actual scan sweeps are coordinated by AutonomyController)."""
        self.is_scanning = True

    def stop(self):
        """Stops any active scan sweep and re-centers camera."""
        self.is_scanning = False
        if self._task and not self._task.done():
            self._task.cancel()
        if not self.paused_by_tracker:
            self.pt.center()
        logger.info("Look-Around scanner stopped.")

    async def _slew_pan_to(self, target_pan: float):
        """Smoothly slews camera pan to `target_pan` in small steps."""
        curr_pan, _ = self.pt.get_angles()
        while self.is_scanning and not self.paused_by_tracker:
            diff = target_pan - curr_pan
            if abs(diff) <= self.step_deg:
                self.pt.set_pan(target_pan)
                break
            curr_pan += self.step_deg if diff > 0 else -self.step_deg
            self.pt.set_pan(curr_pan)
            await asyncio.sleep(self.step_delay)

    async def perform_standing_scan(self) -> bool:
        """Executes one complete stationary scan cycle: Center -> Left (pause) -> Center (pause) -> Right (pause) -> Center.

        Returns True if scan completed, False if interrupted by object tracker or autonomy disable.
        """
        if self.paused_by_tracker:
            return False

        self.is_scanning = True
        try:
            self.pt.set_tilt(self.tilt_nominal)

            # 1. Look Center & pause for front observation
            await self._slew_pan_to(self.pan_center)
            if not self.is_scanning or self.paused_by_tracker:
                return False
            await asyncio.sleep(self.dwell_center_s)

            # 2. Slew Left (125 deg) & hold still to capture left sector
            await self._slew_pan_to(self.pan_left)
            if not self.is_scanning or self.paused_by_tracker:
                return False
            await asyncio.sleep(self.dwell_side_s)

            # 3. Return through Center & pause
            await self._slew_pan_to(self.pan_center)
            if not self.is_scanning or self.paused_by_tracker:
                return False
            await asyncio.sleep(self.dwell_center_s * 0.7)

            # 4. Slew Right (55 deg) & hold still to capture right sector
            await self._slew_pan_to(self.pan_right)
            if not self.is_scanning or self.paused_by_tracker:
                return False
            await asyncio.sleep(self.dwell_side_s)

            # 5. Return to Center (90 deg) before moving
            await self._slew_pan_to(self.pan_center)
            if not self.is_scanning or self.paused_by_tracker:
                return False
            await asyncio.sleep(self.dwell_center_s)
            return True

        except asyncio.CancelledError:
            return False
        except Exception as e:
            logger.error("Error in perform_standing_scan: %s", e)
            return False

# robot_pi/voice/groq_assistant.py
"""Groq Cloud LLM Voice Q&A Assistant for the Quadruped Robot.

Reads `GROQ_API_KEY` from the Raspberry Pi's environment variables (or `robot_pi/.env`)
and answers natural-language questions spoken from the MachineMake mobile app.
Uses Python's built-in `urllib.request` so zero extra packages need to be installed.
"""

from collections import deque
import json
import logging
import os
import re
from typing import Any, Deque, Dict, List, Optional
import urllib.error
import urllib.request

logger = logging.getLogger("robot.groq")

GROQ_API_URL = "https://api.groq.com/openai/v1/chat/completions"
DEFAULT_GROQ_MODEL = "llama-3.3-70b-versatile"
FALLBACK_GROQ_MODEL = "llama-3.1-8b-instant"

# Rolling short-term memory (last 6 user/assistant messages) for natural follow-up questions
_conversation_history: Deque[Dict[str, str]] = deque(maxlen=6)


def get_groq_api_key() -> str:
    """Fetches `GROQ_API_KEY` dynamically from environment variables (or `config_robot`)."""
    key = os.getenv("GROQ_API_KEY", "").strip()
    if key:
        return key
    try:
        import config_robot
        return getattr(config_robot, "GROQ_API_KEY", "").strip()
    except Exception:
        return ""


def get_groq_model() -> str:
    model = os.getenv("GROQ_MODEL", "").strip()
    if model:
        return model
    try:
        import config_robot
        return getattr(config_robot, "GROQ_MODEL", DEFAULT_GROQ_MODEL).strip() or DEFAULT_GROQ_MODEL
    except Exception:
        return DEFAULT_GROQ_MODEL


def _clean_for_speech(text: str) -> str:
    """Strips markdown formatting (*, #, `, bullets) so Piper TTS speaks naturally."""
    cleaned = re.sub(r"```[\s\S]*?```", " ", text)
    cleaned = re.sub(r"`([^`]+)`", r"\1", cleaned)
    cleaned = re.sub(r"\*\*([^*]+)\*\*", r"\1", cleaned)
    cleaned = re.sub(r"\*([^*]+)\*", r"\1", cleaned)
    cleaned = re.sub(r"^#{1,6}\s*", "", cleaned, flags=re.MULTILINE)
    cleaned = re.sub(r"^\s*[-*•]\s+", "", cleaned, flags=re.MULTILINE)
    cleaned = re.sub(r"\s+", " ", cleaned).strip()
    return cleaned


def _build_system_prompt(robot_context: Optional[Dict[str, Any]] = None) -> str:
    base = (
        "You are the friendly onboard AI voice of a 4-legged quadruped robot dog built with a "
        "Raspberry Pi, 16-channel PCA9685 servo controller, MPU-6050 IMU, WS281x RGB LEDs, "
        "USB camera vision, and MachineMake app control. "
        "Your response will be spoken out loud through a text-to-speech voice synthesizer. "
        "Keep your answer concise, helpful, and natural to listen to (1 to 3 short sentences, "
        "plain spoken English, no markdown symbols, asterisks, or bullet lists)."
    )
    if robot_context:
        ctx_parts: List[str] = []
        if "visible_objects" in robot_context:
            objs = robot_context["visible_objects"]
            if objs:
                ctx_parts.append(f"Objects currently visible in your camera: {', '.join(objs)}.")
            else:
                ctx_parts.append("No specific objects are currently detected in your camera view.")
        if "tracking_target" in robot_context and robot_context["tracking_target"]:
            ctx_parts.append(f"Currently tracking target: {robot_context['tracking_target']}.")
        if "posture" in robot_context:
            ctx_parts.append(f"Current posture: {robot_context['posture']}.")
        if "autonomy_enabled" in robot_context:
            ctx_parts.append(f"Autonomous mode: {'ON' if robot_context['autonomy_enabled'] else 'OFF'}.")
        if "imu" in robot_context and isinstance(robot_context["imu"], dict):
            imu = robot_context["imu"]
            ctx_parts.append(
                f"IMU orientation: pitch {imu.get('pitch', 0.0)} deg, roll {imu.get('roll', 0.0)} deg."
            )
        if ctx_parts:
            base += " Live robot state (use only if relevant to the user's question): " + " ".join(ctx_parts)
    return base


def _post_groq_chat(api_key: str, model: str, messages: List[Dict[str, str]], timeout_s: float = 10.0) -> str:
    payload = json.dumps({
        "model": model,
        "messages": messages,
        "temperature": 0.5,
        "max_tokens": 180,
    }).encode("utf-8")

    req = urllib.request.Request(
        GROQ_API_URL,
        data=payload,
        method="POST",
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": "application/json",
            "Accept": "application/json",
            # Explicit User-Agent prevents Cloudflare 403 (error 1010) on Python urllib
            "User-Agent": "MachineMake-Quadruped-Robot/1.0",
        },
    )

    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        body = json.loads(resp.read().decode("utf-8"))
        choices = body.get("choices") or []
        if not choices:
            raise RuntimeError("Groq returned empty choices")
        content = choices[0].get("message", {}).get("content", "")
        return _clean_for_speech(content)


def ask_groq(question: str, robot_context: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Queries Groq with `question` and returns `{"ok": bool, "answer": str, "model": str, "error": Optional[str]}`."""
    clean_q = (question or "").strip()
    if not clean_q:
        return {"ok": False, "answer": "", "model": "", "error": "Empty question"}

    api_key = get_groq_api_key()
    if not api_key:
        msg = (
            "My Groq API key is not configured yet. "
            "Please set the GROQ API KEY environment variable on the Raspberry Pi."
        )
        logger.warning("GROQ_API_KEY environment variable is not set.")
        return {"ok": False, "answer": msg, "model": "", "error": "MISSING_GROQ_API_KEY"}

    primary_model = get_groq_model()
    messages: List[Dict[str, str]] = [{"role": "system", "content": _build_system_prompt(robot_context)}]
    messages.extend(list(_conversation_history))
    messages.append({"role": "user", "content": clean_q})

    models_to_try = [primary_model]
    if FALLBACK_GROQ_MODEL not in models_to_try:
        models_to_try.append(FALLBACK_GROQ_MODEL)

    last_err = ""
    for mdl in models_to_try:
        try:
            answer = _post_groq_chat(api_key=api_key, model=mdl, messages=messages)
            if answer:
                _conversation_history.append({"role": "user", "content": clean_q})
                _conversation_history.append({"role": "assistant", "content": answer})
                logger.info("[Groq (%s)] Q: '%s' -> A: '%s'", mdl, clean_q, answer)
                return {"ok": True, "answer": answer, "model": mdl, "error": None}
        except urllib.error.HTTPError as http_exc:
            try:
                err_body = http_exc.read().decode("utf-8", errors="ignore")
            except Exception:
                err_body = str(http_exc)
            last_err = f"HTTP {http_exc.code}: {err_body[:180]}"
            logger.warning("Groq HTTP error with model '%s': %s", mdl, last_err)
            if http_exc.code == 401:
                return {
                    "ok": False,
                    "answer": "My Groq API key was rejected as invalid. Please check the GROQ API KEY environment variable.",
                    "model": mdl,
                    "error": last_err,
                }
        except Exception as exc:
            last_err = str(exc)
            logger.warning("Groq request failed with model '%s': %s", mdl, last_err)

    return {
        "ok": False,
        "answer": "Sorry, I could not reach Groq right now. Please check my internet connection.",
        "model": primary_model,
        "error": last_err,
    }

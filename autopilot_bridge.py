#!/usr/bin/env python3
"""
MSFS 2024 <-> Airbus A330 FCU bridge.

Dependencies:
  pip install pyserial SimConnect

This script:
1. Connects to two Arduino UNOs over serial (encoder/LCD panel + button panel).
2. Connects to MSFS via SimConnect.
3. Maps hardware actions to simulator events.
4. Polls simulator autopilot state and pushes formatted text to two 16x2 LCDs.
"""

from __future__ import annotations

import logging
import os
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import serial
from serial.tools import list_ports

try:
  from SimConnect import AircraftEvents, AircraftRequests, SimConnect
except ImportError:
  AircraftEvents = None
  AircraftRequests = None
  SimConnect = None


BAUDRATE = 115200
SERIAL_TIMEOUT_S = 0.02
DISCOVERY_TIMEOUT_S = 4.0
SIM_POLL_INTERVAL_S = 0.20
LCD_UPDATE_INTERVAL_S = 0.15
LOOP_SLEEP_S = 0.01

# Optional manual port pinning. Leave as None for auto-detection by HELLO message.
ENCODER_PANEL_PORT: Optional[str] = None
BUTTON_PANEL_PORT: Optional[str] = None


def clamp_text_16(text: str) -> str:
  return text[:16].ljust(16)


@dataclass
class FCUState:
  selected_speed_kts: float = 250.0
  selected_mach: float = 0.78
  selected_hdg_deg: float = 0.0
  selected_alt_ft: float = 10000.0
  selected_vs_fpm: float = 0.0
  ap_master: bool = False
  athr_armed: bool = False

  # Airbus-like modes tracked by this bridge.
  speed_managed: bool = False
  heading_managed: bool = False
  altitude_managed: bool = False
  mach_mode: bool = False
  trk_fpa_mode: bool = False
  metric_alt_mode: bool = False


class PanelSerial:
  def __init__(self, port: str, handle: serial.Serial, role: Optional[str] = None) -> None:
    self.port = port
    self.handle = handle
    self.role = role
    self._rx_buffer = ""

  def send_line(self, line: str) -> None:
    payload = (line + "\n").encode("ascii", errors="ignore")
    self.handle.write(payload)

  def read_lines(self) -> List[str]:
    lines: List[str] = []
    try:
      chunk = self.handle.read(self.handle.in_waiting or 1)
    except serial.SerialException:
      return lines

    if not chunk:
      return lines

    self._rx_buffer += chunk.decode("utf-8", errors="ignore")
    while "\n" in self._rx_buffer:
      line, self._rx_buffer = self._rx_buffer.split("\n", 1)
      line = line.strip()
      if line:
        lines.append(line)
    return lines

  def close(self) -> None:
    try:
      self.handle.close()
    except serial.SerialException:
      pass


def open_serial_port(port: str) -> PanelSerial:
  handle = serial.Serial(port=port, baudrate=BAUDRATE, timeout=SERIAL_TIMEOUT_S, write_timeout=SERIAL_TIMEOUT_S)
  return PanelSerial(port=port, handle=handle)


def parse_hello_role(line: str) -> Optional[str]:
  if not line.startswith("HELLO,"):
    return None
  parts = line.split(",")
  if len(parts) < 2:
    return None
  role = parts[1].strip()
  if role in ("ENCODER_PANEL", "BUTTON_PANEL"):
    return role
  return None


def identify_panel(panel: PanelSerial, timeout_s: float) -> Optional[str]:
  started = time.monotonic()
  ping_sent = False
  while (time.monotonic() - started) < timeout_s:
    for line in panel.read_lines():
      role = parse_hello_role(line)
      if role:
        panel.role = role
        return role
    if not ping_sent and (time.monotonic() - started) > 1.0:
      panel.send_line("PING")
      ping_sent = True
    time.sleep(0.02)
  return None


def discover_panels() -> Dict[str, PanelSerial]:
  by_role: Dict[str, PanelSerial] = {}

  candidate_ports: List[str] = []
  if ENCODER_PANEL_PORT:
    candidate_ports.append(ENCODER_PANEL_PORT)
  if BUTTON_PANEL_PORT and BUTTON_PANEL_PORT not in candidate_ports:
    candidate_ports.append(BUTTON_PANEL_PORT)
  if not candidate_ports:
    candidate_ports = [port.device for port in list_ports.comports()]

  logging.info("Probing serial ports: %s", ", ".join(candidate_ports) if candidate_ports else "(none)")

  for port in candidate_ports:
    if "ENCODER_PANEL" in by_role and "BUTTON_PANEL" in by_role:
      break

    try:
      panel = open_serial_port(port)
    except serial.SerialException as exc:
      logging.debug("Skipping port %s (%s)", port, exc)
      continue

    try:
      role = identify_panel(panel, DISCOVERY_TIMEOUT_S)
      if role and role not in by_role:
        by_role[role] = panel
        logging.info("Detected %s on %s", role, port)
      else:
        panel.close()
    except Exception:
      panel.close()

  return by_role


class MSFSClient:
  def __init__(self) -> None:
    if SimConnect is None or AircraftEvents is None or AircraftRequests is None:
      raise RuntimeError("SimConnect package not available. Install with: pip install SimConnect")

    self._sm = SimConnect()
    self._events = AircraftEvents(self._sm)
    self._requests = AircraftRequests(self._sm, _time=200)
    self._event_cache: Dict[str, object] = {}

  def _get_event(self, event_name: str):
    if event_name in self._event_cache:
      return self._event_cache[event_name]
    try:
      ev = self._events.find(event_name)
    except Exception:
      return None
    if ev:
      self._event_cache[event_name] = ev
    return ev

  def fire_any(self, event_candidates: List[str], value: Optional[int] = None) -> bool:
    for name in event_candidates:
      ev = self._get_event(name)
      if ev is None:
        continue
      try:
        if value is None:
          ev()
        else:
          ev(int(value))
        return True
      except Exception:
        continue
    logging.debug("No usable event in candidates: %s", event_candidates)
    return False

  def read_simvar(self, candidates: List[str], fallback: float) -> float:
    for name in candidates:
      try:
        value = self._requests.get(name)
      except Exception:
        value = None
      if value is None:
        continue
      try:
        return float(value)
      except (TypeError, ValueError):
        continue
    return fallback


class FCUController:
  def __init__(self, msfs: MSFSClient, encoder_panel: PanelSerial, button_panel: PanelSerial) -> None:
    self.msfs = msfs
    self.encoder_panel = encoder_panel
    self.button_panel = button_panel
    self.state = FCUState()
    self.last_lcd_payload = ("", "", "", "")

  def poll_sim_state(self) -> None:
    s = self.state
    s.selected_speed_kts = self.msfs.read_simvar(
      ["AUTOPILOT_AIRSPEED_HOLD_VAR", "AUTOPILOT AIRSPEED HOLD VAR"],
      s.selected_speed_kts,
    )
    s.selected_mach = self.msfs.read_simvar(
      ["AUTOPILOT_MACH_HOLD_VAR", "AUTOPILOT MACH HOLD VAR"],
      s.selected_mach,
    )
    s.selected_hdg_deg = self.msfs.read_simvar(
      ["AUTOPILOT_HEADING_LOCK_DIR", "AUTOPILOT HEADING LOCK DIR"],
      s.selected_hdg_deg,
    ) % 360.0
    s.selected_alt_ft = self.msfs.read_simvar(
      ["AUTOPILOT_ALTITUDE_LOCK_VAR", "AUTOPILOT ALTITUDE LOCK VAR"],
      s.selected_alt_ft,
    )
    s.selected_vs_fpm = self.msfs.read_simvar(
      ["AUTOPILOT_VERTICAL_HOLD_VAR", "AUTOPILOT VERTICAL HOLD VAR"],
      s.selected_vs_fpm,
    )
    s.ap_master = self.msfs.read_simvar(["AUTOPILOT_MASTER", "AUTOPILOT MASTER"], 1.0 if s.ap_master else 0.0) > 0.5
    s.athr_armed = self.msfs.read_simvar(["AUTOTHROTTLE_ARM", "AUTOTHROTTLE ARM"], 1.0 if s.athr_armed else 0.0) > 0.5

  def handle_encoder_event(self, knob: str, action: str) -> None:
    knob = knob.upper()
    action = action.upper()
    s = self.state

    if knob == "SPD":
      if action == "INC":
        if s.mach_mode:
          self.msfs.fire_any(["AP_MACH_VAR_INC", "AP MACH VAR INC"])
        else:
          self.msfs.fire_any(["AP_SPD_VAR_INC", "AP SPD VAR INC"])
      elif action == "DEC":
        if s.mach_mode:
          self.msfs.fire_any(["AP_MACH_VAR_DEC", "AP MACH VAR DEC"])
        else:
          self.msfs.fire_any(["AP_SPD_VAR_DEC", "AP SPD VAR DEC"])
      elif action == "PUSH":
        s.speed_managed = True
        self.msfs.fire_any(["AP_PANEL_SPEED_HOLD", "AP PANEL SPEED HOLD"])
      elif action == "PULL":
        s.speed_managed = False
        self.msfs.fire_any(["AP_PANEL_SPEED_HOLD", "AP PANEL SPEED HOLD"])
      return

    if knob == "HDG":
      if action == "INC":
        self.msfs.fire_any(["HEADING_BUG_INC", "HEADING BUG INC"])
      elif action == "DEC":
        self.msfs.fire_any(["HEADING_BUG_DEC", "HEADING BUG DEC"])
      elif action == "PUSH":
        s.heading_managed = True
        self.msfs.fire_any(["AP_NAV1_HOLD", "AP NAV1 HOLD"])
      elif action == "PULL":
        s.heading_managed = False
        self.msfs.fire_any(["AP_PANEL_HEADING_HOLD", "AP PANEL HEADING HOLD"])
      return

    if knob == "ALT":
      if action == "INC":
        self.msfs.fire_any(["AP_ALT_VAR_INC", "AP ALT VAR INC"])
      elif action == "DEC":
        self.msfs.fire_any(["AP_ALT_VAR_DEC", "AP ALT VAR DEC"])
      elif action == "PUSH":
        s.altitude_managed = True
        self.msfs.fire_any(["AP_PANEL_ALTITUDE_HOLD", "AP PANEL ALTITUDE HOLD"])
      elif action == "PULL":
        s.altitude_managed = False
        self.msfs.fire_any(["AP_PANEL_ALTITUDE_HOLD", "AP PANEL ALTITUDE HOLD"])
      return

    if knob == "VS":
      if action == "INC":
        self.msfs.fire_any(["AP_VS_VAR_INC", "AP VS VAR INC"])
      elif action == "DEC":
        self.msfs.fire_any(["AP_VS_VAR_DEC", "AP VS VAR DEC"])
      elif action == "PUSH":
        self.msfs.fire_any(["AP_VS_VAR_SET_ENGLISH", "AP VS VAR SET ENGLISH"], value=0)
      elif action == "PULL":
        self.msfs.fire_any(["AP_PANEL_VS_HOLD", "AP PANEL VS HOLD"])
      return

  def handle_button_event(self, button: str, action: str) -> None:
    if action.upper() != "PRESS":
      return

    button = button.upper()
    s = self.state

    if button == "AP1":
      self.msfs.fire_any(["AP_MASTER", "AP MASTER"])
      return
    if button == "AP2":
      self.msfs.fire_any(["AP_MASTER_ALT", "AP MASTER ALT", "AP_MASTER", "AP MASTER"])
      return
    if button == "ATHR":
      self.msfs.fire_any(["AUTO_THROTTLE_ARM", "AUTO THROTTLE ARM"])
      return
    if button == "LOC":
      self.msfs.fire_any(["AP_LOC_HOLD", "AP LOC HOLD", "AP_NAV1_HOLD", "AP NAV1 HOLD"])
      return
    if button == "APPR":
      self.msfs.fire_any(["AP_APR_HOLD", "AP APR HOLD"])
      return
    if button == "EXPED":
      self.msfs.fire_any(["FLIGHT_LEVEL_CHANGE", "FLIGHT LEVEL CHANGE"])
      return
    if button == "SPD_MACH":
      s.mach_mode = not s.mach_mode
      # Generic sim event availability varies by aircraft/add-on.
      self.msfs.fire_any(["AP_MANAGED_SPEED_IN_MACH_TOGGLE", "AP MANAGED SPEED IN MACH TOGGLE"])
      return
    if button == "HDG_TRK":
      s.trk_fpa_mode = not s.trk_fpa_mode
      return
    if button == "METRIC_ALT":
      s.metric_alt_mode = not s.metric_alt_mode
      return

  def parse_event_line(self, line: str) -> None:
    parts = [p.strip() for p in line.split(",")]
    if len(parts) < 4 or parts[0] != "EVT":
      return
    source = parts[1].upper()
    control = parts[2].upper()
    action = parts[3].upper()

    if source == "ENC":
      self.handle_encoder_event(control, action)
    elif source == "BTN":
      self.handle_button_event(control, action)

  def build_lcd_lines(self) -> tuple[str, str, str, str]:
    s = self.state

    if s.mach_mode:
      speed_value = "-.--" if s.speed_managed else f"{s.selected_mach:.2f}"
      lcd1_l1 = clamp_text_16(f"SPD{'*' if s.speed_managed else ' '} M{speed_value}")
    else:
      speed_value = "---" if s.speed_managed else f"{int(round(s.selected_speed_kts)):03d}"
      lcd1_l1 = clamp_text_16(f"SPD{'*' if s.speed_managed else ' '} {speed_value}KT")

    hdg_value = "---" if s.heading_managed else f"{int(round(s.selected_hdg_deg)) % 360:03d}"
    mode_hdg = "TRK" if s.trk_fpa_mode else "HDG"
    lcd1_l2 = clamp_text_16(f"{mode_hdg}{'*' if s.heading_managed else ' '} {hdg_value}")

    if s.metric_alt_mode:
      alt_m = int(round(s.selected_alt_ft * 0.3048))
      alt_text = f"{alt_m:05d}M"
    else:
      alt_text = f"{int(round(s.selected_alt_ft)):05d}"
    lcd2_l1 = clamp_text_16(f"ALT{'*' if s.altitude_managed else ' '} {alt_text}")

    if s.trk_fpa_mode:
      vs_text = f"FPA {s.selected_vs_fpm:+05.0f}"
    else:
      vs_text = f"VS  {s.selected_vs_fpm:+05.0f}"
    ap_text = "AP ON" if s.ap_master else "AP OFF"
    athr_text = "A/THR" if s.athr_armed else "-----"
    lcd2_l2 = clamp_text_16(f"{vs_text} {ap_text[3:]}{athr_text[0]}")

    return (lcd1_l1, lcd1_l2, lcd2_l1, lcd2_l2)

  def push_lcd_if_changed(self) -> None:
    payload = self.build_lcd_lines()
    if payload == self.last_lcd_payload:
      return
    self.last_lcd_payload = payload

    lcd1_l1, lcd1_l2, lcd2_l1, lcd2_l2 = payload
    self.encoder_panel.send_line(f"LCD1|{lcd1_l1}|{lcd1_l2}")
    self.encoder_panel.send_line(f"LCD2|{lcd2_l1}|{lcd2_l2}")

  def run(self) -> None:
    next_poll = 0.0
    next_lcd = 0.0

    while True:
      now = time.monotonic()

      for line in self.encoder_panel.read_lines():
        self.parse_event_line(line)

      for line in self.button_panel.read_lines():
        self.parse_event_line(line)

      if now >= next_poll:
        self.poll_sim_state()
        next_poll = now + SIM_POLL_INTERVAL_S

      if now >= next_lcd:
        self.push_lcd_if_changed()
        next_lcd = now + LCD_UPDATE_INTERVAL_S

      time.sleep(LOOP_SLEEP_S)


def main() -> int:
  logging.basicConfig(
    level=os.environ.get("FCU_LOG_LEVEL", "INFO").upper(),
    format="%(asctime)s %(levelname)s %(message)s",
  )

  panels = discover_panels()
  encoder_panel = panels.get("ENCODER_PANEL")
  button_panel = panels.get("BUTTON_PANEL")
  if encoder_panel is None or button_panel is None:
    logging.error("Could not find both panels. Found roles: %s", ", ".join(sorted(panels.keys())) or "(none)")
    logging.error("Set ENCODER_PANEL_PORT and BUTTON_PANEL_PORT in autopilot_bridge.py if auto-discovery fails.")
    return 1

  try:
    msfs = MSFSClient()
  except Exception as exc:
    logging.error("Failed to connect SimConnect: %s", exc)
    return 1

  controller = FCUController(msfs, encoder_panel, button_panel)
  logging.info("Bridge running. Encoder panel=%s, Button panel=%s", encoder_panel.port, button_panel.port)
  try:
    controller.run()
  except KeyboardInterrupt:
    logging.info("Stopping bridge.")
  finally:
    encoder_panel.close()
    button_panel.close()
  return 0


if __name__ == "__main__":
  sys.exit(main())

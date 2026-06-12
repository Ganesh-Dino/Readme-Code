"""
Autonomous Delivery Robot ECU Prototype
Python side for Arduino UNO Q by Qualcomm

Responsibilities:
- Camera processing
- YOLO object detection
- GPS route processing with Google Maps route data
- Socket communication
- Sending high-level driving commands to Arduino

Install useful packages when available:
  pip install pyserial opencv-python ultralytics requests

Environment variables:
  ROBOT_ARDUINO_PORT=COM5
  ROBOT_GPS_PORT=COM6
  GOOGLE_MAPS_API_KEY=your_key
  ROBOT_ORIGIN="12.9716,77.5946"
  ROBOT_DESTINATION="12.9352,77.6245"
  ROUTE_JSON_PATH=route.json
  YOLO_MODEL_PATH=yolov8n.pt
"""

import json
import math
import os
import queue
import socket
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

try:
    import cv2
except ImportError:
    cv2 = None

try:
    import requests
except ImportError:
    requests = None

try:
    import serial
except ImportError:
    serial = None

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None

STOP = "STOP"
GO = "GO"
SLOW = "SLOW"
LEFT = "LEFT"
RIGHT = "RIGHT"
SHARP_LEFT = "SHARP_LEFT"
SHARP_RIGHT = "SHARP_RIGHT"
GPS_LEFT = "GPS_LEFT"
GPS_RIGHT = "GPS_RIGHT"
GPS_STRAIGHT = "GPS_STRAIGHT"
PEDESTRIAN = "PEDESTRIAN"
ANIMAL = "ANIMAL"
TRAFFIC = "TRAFFIC"
EMERGENCY = "EMERGENCY"

VALID_COMMANDS = {
    STOP, GO, SLOW, LEFT, RIGHT, SHARP_LEFT, SHARP_RIGHT,
    GPS_LEFT, GPS_RIGHT, GPS_STRAIGHT, PEDESTRIAN, ANIMAL, TRAFFIC, EMERGENCY,
}

ARDUINO_SERIAL_PORT = os.getenv("ROBOT_ARDUINO_PORT", "")
GPS_SERIAL_PORT = os.getenv("ROBOT_GPS_PORT", "")
SERIAL_BAUD_RATE = int(os.getenv("ROBOT_SERIAL_BAUD", "115200"))
SOCKET_HOST = os.getenv("ROBOT_SOCKET_HOST", "0.0.0.0")
SOCKET_PORT = int(os.getenv("ROBOT_SOCKET_PORT", "5050"))
CAMERA_INDEX = int(os.getenv("ROBOT_CAMERA_INDEX", "0"))
YOLO_MODEL_PATH = os.getenv("YOLO_MODEL_PATH", "yolov8n.pt")
YOLO_CONFIDENCE = float(os.getenv("YOLO_CONFIDENCE", "0.45"))
GOOGLE_MAPS_API_KEY = os.getenv("GOOGLE_MAPS_API_KEY", "")
ROBOT_ORIGIN = os.getenv("ROBOT_ORIGIN", "")
ROBOT_DESTINATION = os.getenv("ROBOT_DESTINATION", "")
ROUTE_JSON_PATH = os.getenv("ROUTE_JSON_PATH", "")

COMMAND_SEND_INTERVAL_SECONDS = 0.20
CAMERA_FAILURE_SLOW_SECONDS = 1.0
CAMERA_FAILURE_EMERGENCY_SECONDS = 4.0
GPS_LOSS_SLOW_SECONDS = 3.0
MANUAL_OVERRIDE_SECONDS = 2.0
STOP_GO_CLEAR_WAIT_SECONDS = 1.2
TURN_PREPARE_DISTANCE_METERS = 28.0
TURN_ACTION_DISTANCE_METERS = 12.0


@dataclass
class Detection:
    name: str
    confidence: float
    x1: int
    y1: int
    x2: int
    y2: int
    frame_width: int
    frame_height: int

    @property
    def center_x_ratio(self) -> float:
        return ((self.x1 + self.x2) / 2.0) / max(1, self.frame_width)

    @property
    def bottom_y_ratio(self) -> float:
        return self.y2 / max(1, self.frame_height)

    @property
    def area_ratio(self) -> float:
        box_area = max(0, self.x2 - self.x1) * max(0, self.y2 - self.y1)
        frame_area = max(1, self.frame_width * self.frame_height)
        return box_area / frame_area

    @property
    def is_centered(self) -> bool:
        return 0.34 <= self.center_x_ratio <= 0.66

    @property
    def looks_near(self) -> bool:
        return self.area_ratio > 0.09 or self.bottom_y_ratio > 0.82


@dataclass
class GpsPoint:
    latitude: float
    longitude: float


@dataclass
class RouteStep:
    start: GpsPoint
    end: GpsPoint
    maneuver: str
    distance_meters: float
    points: List[GpsPoint]


class ArduinoBridge:
    """Send command lines to the Arduino sketch."""

    def __init__(self, port_name: str, baud_rate: int) -> None:
        self.port_name = port_name
        self.baud_rate = baud_rate
        self.serial_port = None
        self.last_command_sent = ""
        self.last_send_time = 0.0
        self.telemetry_queue: "queue.Queue[str]" = queue.Queue()
        self.lock = threading.Lock()

    def open(self) -> None:
        if not self.port_name:
            print("Arduino serial port is not set. Commands will be printed only.")
            return
        if serial is None:
            print("pyserial is not installed. Commands will be printed only.")
            return
        try:
            self.serial_port = serial.Serial(self.port_name, self.baud_rate, timeout=0.05)
            time.sleep(2.0)
            threading.Thread(target=self._read_telemetry_loop, daemon=True).start()
            print(f"Arduino serial connected on {self.port_name}.")
        except Exception as error:
            print(f"Could not open Arduino serial port {self.port_name}: {error}")
            self.serial_port = None

    def send_command(self, command: str, force: bool = False) -> None:
        if command not in VALID_COMMANDS:
            return

        now = time.time()
        should_send = (
            force
            or command != self.last_command_sent
            or now - self.last_send_time >= COMMAND_SEND_INTERVAL_SECONDS
        )
        if not should_send:
            return

        line = f"{command}\n".encode("ascii")
        with self.lock:
            if self.serial_port is not None:
                try:
                    self.serial_port.write(line)
                except Exception as error:
                    print(f"Serial write failed: {error}")
            else:
                print(f"ARDUINO_COMMAND {command}")

        self.last_command_sent = command
        self.last_send_time = now

    def _read_telemetry_loop(self) -> None:
        while True:
            try:
                if self.serial_port is not None:
                    line = self.serial_port.readline().decode("utf-8", errors="ignore").strip()
                    if line:
                        self.telemetry_queue.put(line)
                else:
                    time.sleep(0.2)
            except Exception as error:
                self.telemetry_queue.put(f"SERIAL_ERROR {error}")
                time.sleep(0.5)


class CommandSocketServer:
    """Accept dashboard commands and broadcast robot state."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.clients: List[socket.socket] = []
        self.manual_command = ""
        self.manual_command_time = 0.0
        self.lock = threading.Lock()

    def start(self) -> None:
        threading.Thread(target=self._server_loop, daemon=True).start()

    def _server_loop(self) -> None:
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind((self.host, self.port))
        server_socket.listen(5)
        print(f"Socket server listening on {self.host}:{self.port}")

        while True:
            client_socket, address = server_socket.accept()
            client_socket.settimeout(0.1)
            with self.lock:
                self.clients.append(client_socket)
            print(f"Socket client connected: {address}")
            threading.Thread(target=self._client_loop, args=(client_socket,), daemon=True).start()

    def _client_loop(self, client_socket: socket.socket) -> None:
        buffer = b""
        while True:
            try:
                data = client_socket.recv(1024)
                if not data:
                    break
                buffer += data
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    command = line.decode("utf-8", errors="ignore").strip().upper()
                    if command in VALID_COMMANDS:
                        with self.lock:
                            self.manual_command = command
                            self.manual_command_time = time.time()
            except socket.timeout:
                continue
            except Exception:
                break

        with self.lock:
            if client_socket in self.clients:
                self.clients.remove(client_socket)
        try:
            client_socket.close()
        except Exception:
            pass

    def get_manual_command(self) -> str:
        with self.lock:
            if time.time() - self.manual_command_time <= MANUAL_OVERRIDE_SECONDS:
                return self.manual_command
            return ""

    def broadcast(self, message: Dict[str, object]) -> None:
        line = (json.dumps(message) + "\n").encode("utf-8")
        dead_clients: List[socket.socket] = []

        with self.lock:
            for client_socket in self.clients:
                try:
                    client_socket.sendall(line)
                except Exception:
                    dead_clients.append(client_socket)
            for client_socket in dead_clients:
                if client_socket in self.clients:
                    self.clients.remove(client_socket)


def decode_google_polyline(polyline_text: str) -> List[GpsPoint]:
    """Decode a Google encoded polyline."""
    points: List[GpsPoint] = []
    index = 0
    latitude = 0
    longitude = 0

    while index < len(polyline_text):
        result = 0
        shift = 0
        while True:
            byte = ord(polyline_text[index]) - 63
            index += 1
            result |= (byte & 0x1F) << shift
            shift += 5
            if byte < 0x20:
                break
        latitude += ~(result >> 1) if result & 1 else result >> 1

        result = 0
        shift = 0
        while True:
            byte = ord(polyline_text[index]) - 63
            index += 1
            result |= (byte & 0x1F) << shift
            shift += 5
            if byte < 0x20:
                break
        longitude += ~(result >> 1) if result & 1 else result >> 1

        points.append(GpsPoint(latitude / 1e5, longitude / 1e5))
    return points


def distance_meters(point_a: GpsPoint, point_b: GpsPoint) -> float:
    """Calculate distance between two GPS points."""
    earth_radius = 6371000.0
    lat1 = math.radians(point_a.latitude)
    lat2 = math.radians(point_b.latitude)
    delta_lat = math.radians(point_b.latitude - point_a.latitude)
    delta_lon = math.radians(point_b.longitude - point_a.longitude)
    haversine = (
        math.sin(delta_lat / 2) ** 2
        + math.cos(lat1) * math.cos(lat2) * math.sin(delta_lon / 2) ** 2
    )
    return 2 * earth_radius * math.atan2(math.sqrt(haversine), math.sqrt(1 - haversine))


def bearing_degrees(point_a: GpsPoint, point_b: GpsPoint) -> float:
    """Calculate bearing from point A to point B."""
    lat1 = math.radians(point_a.latitude)
    lat2 = math.radians(point_b.latitude)
    delta_lon = math.radians(point_b.longitude - point_a.longitude)
    x = math.sin(delta_lon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(delta_lon)
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0


def parse_nmea_lat_lon(value: str, direction: str) -> Optional[float]:
    """Parse NMEA latitude or longitude."""
    if not value or not direction:
        return None
    dot_index = value.find(".")
    if dot_index < 0:
        return None
    degree_digits = dot_index - 2
    degrees = float(value[:degree_digits])
    minutes = float(value[degree_digits:])
    result = degrees + minutes / 60.0
    if direction in ("S", "W"):
        result *= -1
    return result


class GpsReader:
    """Read GPS NMEA from a serial GPS module."""

    def __init__(self, port_name: str, baud_rate: int = 9600) -> None:
        self.port_name = port_name
        self.baud_rate = baud_rate
        self.latest_point: Optional[GpsPoint] = None
        self.latest_bearing: Optional[float] = None
        self.last_fix_time = 0.0
        self.lock = threading.Lock()

    def start(self) -> None:
        if not self.port_name:
            print("GPS serial port is not set. GPS route logic will wait for a fix.")
            return
        if serial is None:
            print("pyserial is not installed. GPS route logic will wait for a fix.")
            return
        threading.Thread(target=self._gps_loop, daemon=True).start()

    def _gps_loop(self) -> None:
        try:
            gps_serial = serial.Serial(self.port_name, self.baud_rate, timeout=0.5)
            print(f"GPS serial connected on {self.port_name}.")
        except Exception as error:
            print(f"Could not open GPS serial port {self.port_name}: {error}")
            return

        previous_point: Optional[GpsPoint] = None
        while True:
            try:
                line = gps_serial.readline().decode("ascii", errors="ignore").strip()
                new_point = self._parse_nmea_line(line)
                if new_point is None:
                    continue
                with self.lock:
                    if previous_point is not None and distance_meters(previous_point, new_point) > 1.5:
                        self.latest_bearing = bearing_degrees(previous_point, new_point)
                    self.latest_point = new_point
                    self.last_fix_time = time.time()
                previous_point = new_point
            except Exception:
                time.sleep(0.2)

    def _parse_nmea_line(self, line: str) -> Optional[GpsPoint]:
        parts = line.split(",")
        if line.startswith("$GPRMC") or line.startswith("$GNRMC"):
            if len(parts) > 6 and parts[2] == "A":
                lat = parse_nmea_lat_lon(parts[3], parts[4])
                lon = parse_nmea_lat_lon(parts[5], parts[6])
                if lat is not None and lon is not None:
                    return GpsPoint(lat, lon)
        if line.startswith("$GPGGA") or line.startswith("$GNGGA"):
            if len(parts) > 5 and parts[6] != "0":
                lat = parse_nmea_lat_lon(parts[2], parts[3])
                lon = parse_nmea_lat_lon(parts[4], parts[5])
                if lat is not None and lon is not None:
                    return GpsPoint(lat, lon)
        return None

    def get_fix(self) -> Tuple[Optional[GpsPoint], Optional[float], float]:
        with self.lock:
            return self.latest_point, self.latest_bearing, self.last_fix_time


class RouteNavigator:
    """Turn Google Maps route steps into GPS commands."""

    def __init__(self) -> None:
        self.steps: List[RouteStep] = []
        self.current_step_index = 0

    def load_route(self) -> None:
        route_data = self._load_route_json()
        if not route_data:
            print("No Google Maps route data loaded.")
            return
        self.steps = self._steps_from_google_route(route_data)
        print(f"Loaded {len(self.steps)} Google Maps route steps.")

    def _load_route_json(self) -> Dict[str, object]:
        if ROUTE_JSON_PATH:
            try:
                with open(ROUTE_JSON_PATH, "r", encoding="utf-8") as route_file:
                    return json.load(route_file)
            except Exception as error:
                print(f"Could not read route JSON file: {error}")

        if GOOGLE_MAPS_API_KEY and ROBOT_ORIGIN and ROBOT_DESTINATION and requests is not None:
            url = "https://maps.googleapis.com/maps/api/directions/json"
            params = {
                "origin": ROBOT_ORIGIN,
                "destination": ROBOT_DESTINATION,
                "mode": "driving",
                "key": GOOGLE_MAPS_API_KEY,
            }
            try:
                response = requests.get(url, params=params, timeout=10)
                response.raise_for_status()
                return response.json()
            except Exception as error:
                print(f"Google Maps route request failed: {error}")
        return {}

    def _steps_from_google_route(self, route_data: Dict[str, object]) -> List[RouteStep]:
        steps: List[RouteStep] = []
        routes = route_data.get("routes", [])
        if not routes:
            return steps

        for leg in routes[0].get("legs", []):
            for raw_step in leg.get("steps", []):
                start = raw_step.get("start_location", {})
                end = raw_step.get("end_location", {})
                polyline = raw_step.get("polyline", {}).get("points", "")
                steps.append(RouteStep(
                    start=GpsPoint(float(start.get("lat", 0.0)), float(start.get("lng", 0.0))),
                    end=GpsPoint(float(end.get("lat", 0.0)), float(end.get("lng", 0.0))),
                    maneuver=str(raw_step.get("maneuver", "straight")),
                    distance_meters=float(raw_step.get("distance", {}).get("value", 0.0)),
                    points=decode_google_polyline(polyline) if polyline else [],
                ))
        return steps

    def get_command(self, current_point: Optional[GpsPoint], current_bearing: Optional[float]) -> str:
        if current_point is None or not self.steps:
            return GPS_STRAIGHT

        current_step = self.steps[min(self.current_step_index, len(self.steps) - 1)]
        distance_to_step_end = distance_meters(current_point, current_step.end)
        if distance_to_step_end < 7.0 and self.current_step_index < len(self.steps) - 1:
            self.current_step_index += 1
            current_step = self.steps[self.current_step_index]
            distance_to_step_end = distance_meters(current_point, current_step.end)

        maneuver = current_step.maneuver.lower()
        if distance_to_step_end <= TURN_ACTION_DISTANCE_METERS:
            if "left" in maneuver:
                return GPS_LEFT
            if "right" in maneuver:
                return GPS_RIGHT
        if distance_to_step_end <= TURN_PREPARE_DISTANCE_METERS:
            return SLOW

        if current_bearing is None:
            return GPS_STRAIGHT

        desired_bearing = bearing_degrees(current_point, current_step.end)
        bearing_error = ((desired_bearing - current_bearing + 540.0) % 360.0) - 180.0
        if bearing_error < -35.0:
            return GPS_LEFT
        if bearing_error > 35.0:
            return GPS_RIGHT
        return GPS_STRAIGHT


class YoloCamera:
    """Run YOLO detections from the camera."""

    def __init__(self, camera_index: int, model_path: str) -> None:
        self.camera_index = camera_index
        self.model_path = model_path
        self.model = None
        self.camera = None
        self.last_good_frame_time = 0.0

    def open(self) -> None:
        if cv2 is None:
            print("OpenCV is not installed. Camera logic will report failure.")
            return

        self.camera = cv2.VideoCapture(self.camera_index)
        if not self.camera.isOpened():
            print(f"Could not open camera index {self.camera_index}.")
            self.camera = None
            return

        if YOLO is not None:
            try:
                self.model = YOLO(self.model_path)
                print(f"YOLO model loaded: {self.model_path}")
            except Exception as error:
                print(f"Could not load YOLO model {self.model_path}: {error}")
                self.model = None
        else:
            print("ultralytics is not installed. Camera frames will run without YOLO detections.")

    def get_detections(self) -> Tuple[List[Detection], bool]:
        if self.camera is None:
            return [], False
        ok, frame = self.camera.read()
        if not ok or frame is None:
            return [], False

        self.last_good_frame_time = time.time()
        if self.model is None:
            return [], True

        frame_height, frame_width = frame.shape[:2]
        detections: List[Detection] = []

        try:
            results = self.model(frame, verbose=False, conf=YOLO_CONFIDENCE)
            for result in results:
                names = result.names
                for box in result.boxes:
                    confidence = float(box.conf[0])
                    class_id = int(box.cls[0])
                    name = str(names.get(class_id, class_id)).lower()
                    x1, y1, x2, y2 = [int(value) for value in box.xyxy[0].tolist()]
                    detections.append(Detection(name, confidence, x1, y1, x2, y2, frame_width, frame_height))
        except Exception as error:
            print(f"YOLO inference failed: {error}")
            return [], False
        return detections, True


class DrivingDecisionMaker:
    """Combine camera and GPS into one command for Arduino."""

    def __init__(self) -> None:
        self.last_near_traffic_time = 0.0

    def choose_command(
        self,
        detections: List[Detection],
        camera_ok: bool,
        camera_last_good_time: float,
        gps_command: str,
        gps_last_fix_time: float,
        manual_command: str,
    ) -> Tuple[str, Dict[str, object]]:
        now = time.time()
        explanation: Dict[str, object] = {
            "gps_command": gps_command,
            "manual_command": manual_command,
            "camera_ok": camera_ok,
            "detections": [d.name for d in detections[:8]],
        }

        if manual_command:
            explanation["reason"] = "manual socket override"
            return manual_command, explanation

        camera_age = now - camera_last_good_time if camera_last_good_time else 999.0
        gps_age = now - gps_last_fix_time if gps_last_fix_time else 999.0

        if camera_age > CAMERA_FAILURE_EMERGENCY_SECONDS:
            explanation["reason"] = "camera failure emergency"
            return EMERGENCY, explanation
        if camera_age > CAMERA_FAILURE_SLOW_SECONDS:
            explanation["reason"] = "camera failure slow"
            return SLOW, explanation
        if gps_age > GPS_LOSS_SLOW_SECONDS and gps_last_fix_time > 0:
            explanation["gps_warning"] = "gps fix is old"

        camera_command = self._camera_command(detections, explanation)
        if camera_command != GO:
            return camera_command, explanation

        if gps_command in VALID_COMMANDS:
            explanation["reason"] = "gps route"
            return gps_command, explanation

        explanation["reason"] = "normal clear path"
        return GO, explanation

    def _camera_command(self, detections: List[Detection], explanation: Dict[str, object]) -> str:
        people = [d for d in detections if d.name in {"person", "pedestrian"}]
        animals = [d for d in detections if d.name in {"dog", "cow", "animal"}]
        vehicles = [
            d for d in detections
            if d.name in {"car", "motorcycle", "bike", "bicycle", "truck", "bus", "auto", "rickshaw"}
        ]
        traffic_lights = [d for d in detections if d.name in {"traffic light", "traffic_light"}]
        road_signs = [d for d in detections if d.name in {"stop sign", "road sign", "road_sign", "sign"}]
        potholes = [d for d in detections if d.name in {"pothole", "hole"}]
        flooded = [d for d in detections if d.name in {"flood", "flooded road", "waterlogging", "water"}]

        if [d for d in people if d.looks_near or d.is_centered]:
            explanation["reason"] = "pedestrian detected"
            return PEDESTRIAN
        if [d for d in animals if d.looks_near or d.is_centered]:
            explanation["reason"] = "animal detected"
            return ANIMAL
        if [d for d in vehicles if d.looks_near and d.is_centered]:
            self.last_near_traffic_time = time.time()
            explanation["reason"] = "crowded stop-go traffic"
            return TRAFFIC
        if vehicles:
            explanation["reason"] = "nearby traffic, keep efficient slow roll"
            return SLOW
        if time.time() - self.last_near_traffic_time < STOP_GO_CLEAR_WAIT_SECONDS:
            explanation["reason"] = "traffic just cleared, avoid wasteful creeping"
            return STOP
        if potholes:
            explanation["reason"] = "pothole avoidance"
            return self._avoid_low_road_hazard(potholes)
        if flooded:
            explanation["reason"] = "flooded road avoidance"
            return self._avoid_low_road_hazard(flooded)
        if traffic_lights or road_signs:
            explanation["reason"] = "traffic light or sign, slow and verify"
            return SLOW
        return GO

    def _avoid_low_road_hazard(self, hazards: List[Detection]) -> str:
        centered_hazards = [d for d in hazards if d.is_centered or d.looks_near]
        if not centered_hazards:
            return SLOW

        average_x = sum(d.center_x_ratio for d in centered_hazards) / len(centered_hazards)
        if average_x < 0.45:
            return RIGHT
        if average_x > 0.55:
            return LEFT
        return SLOW


def drain_arduino_telemetry(arduino: ArduinoBridge, socket_server: CommandSocketServer) -> None:
    """Forward Arduino status lines to socket clients."""
    while True:
        try:
            line = arduino.telemetry_queue.get_nowait()
        except queue.Empty:
            break
        socket_server.broadcast({"type": "arduino", "line": line, "time": time.time()})


def main() -> None:
    arduino = ArduinoBridge(ARDUINO_SERIAL_PORT, SERIAL_BAUD_RATE)
    arduino.open()

    socket_server = CommandSocketServer(SOCKET_HOST, SOCKET_PORT)
    socket_server.start()

    gps_reader = GpsReader(GPS_SERIAL_PORT)
    gps_reader.start()

    navigator = RouteNavigator()
    navigator.load_route()

    camera = YoloCamera(CAMERA_INDEX, YOLO_MODEL_PATH)
    camera.open()

    decision_maker = DrivingDecisionMaker()
    arduino.send_command(STOP, force=True)
    print("Robot ECU Python side is running.")

    while True:
        detections, camera_ok = camera.get_detections()
        gps_point, gps_bearing, gps_last_fix_time = gps_reader.get_fix()
        gps_command = navigator.get_command(gps_point, gps_bearing)
        manual_command = socket_server.get_manual_command()

        command, explanation = decision_maker.choose_command(
            detections=detections,
            camera_ok=camera_ok,
            camera_last_good_time=camera.last_good_frame_time,
            gps_command=gps_command,
            gps_last_fix_time=gps_last_fix_time,
            manual_command=manual_command,
        )

        arduino.send_command(command)
        drain_arduino_telemetry(arduino, socket_server)
        socket_server.broadcast({
            "type": "decision",
            "command": command,
            "explanation": explanation,
            "gps": {
                "lat": gps_point.latitude if gps_point else None,
                "lon": gps_point.longitude if gps_point else None,
                "bearing": gps_bearing,
                "fix_age": time.time() - gps_last_fix_time if gps_last_fix_time else None,
            },
            "time": time.time(),
        })
        time.sleep(0.08)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Safe shutdown requested.")

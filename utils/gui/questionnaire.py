"""Open the pre-study questionnaire and save responses locally without a file picker."""

import csv
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Lock, Thread
import webbrowser

from utils.paths import PROJECT_ROOT, STUDY_DATA_DIR


DOCS = PROJECT_ROOT / "docs"
HEADER = [
    "User Number", "Biological Sex", "Robotics Familiarity (0-10)",
    "Haptics Familiarity (0-10)", "Hand Length (mm)", "Hand Width (mm)",
]
LEGACY_HEADER = ["USER_Number", "Length (mm)", "Width (mm)"]
NUMBERS = tuple(f"{i:02d}" for i in range(10))


def response_row(answers):
    """Accept only values that the questionnaire can produce."""
    if not isinstance(answers, dict):
        raise ValueError("Missing answers.")
    number, sex = answers.get("number"), answers.get("sex")
    ratings = [answers.get("robotics"), answers.get("haptics")]
    sizes = [answers.get("length"), answers.get("width")]
    if number not in NUMBERS or sex not in ("Male", "Female", "Prefer not to answer"):
        raise ValueError("Check the participant number and biological sex response.")
    if not all(type(v) is int and 0 <= v <= 10 for v in ratings):
        raise ValueError("Familiarity ratings must be whole numbers from 0 to 10.")
    if not all(type(v) in (int, float) and 0 < v < float("inf") for v in sizes):
        raise ValueError("Hand measurements must be positive numbers.")
    return [number, sex, *map(str, ratings), *map(str, sizes)]


def save_row(path: Path, answers, version=None):
    """Return a version for confirmation, or None after a successful write."""
    row = response_row(answers)
    number = row[0]
    try:
        with path.open(encoding="utf-8", newline="") as source:
            info = os.fstat(source.fileno())
            current = f"{number}-{info.st_ino}-{info.st_mtime_ns}"
            text = source.read()
    except FileNotFoundError:
        text = ""
        current = None
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines() if text else [",".join(HEADER), *(n + "," * (len(HEADER) - 1) for n in NUMBERS)]
    columns = [c.strip() for c in next(csv.reader([lines[0].lstrip("\ufeff")], skipinitialspace=True))]
    if columns not in (HEADER, LEGACY_HEADER):
        raise ValueError("Check the column names in user_information.csv. The file was left unchanged.")
    legacy = columns == LEGACY_HEADER
    if legacy:
        lines[0] = ("\ufeff" if text.startswith("\ufeff") else "") + ",".join(HEADER)

    # Preserve unrelated rows, including their ordering and number formatting.
    seen = set()
    target = None
    occupied = False
    for i, line in enumerate(lines[1:], 1):
        if not line.strip():
            continue
        cells = next(csv.reader([line], skipinitialspace=True, strict=True))
        key = cells[0].strip()
        if len(cells) > len(columns) or not key.isdecimal() or int(key) in seen:
            raise ValueError(f"Check the column count and unique user number on line {i + 1}.")
        seen.add(int(key))
        if int(key) == int(number):
            target = i
            occupied = any(cell.strip() for cell in cells[1:])
        if legacy:
            # Insert the new columns without changing the original measurements.
            old_cells = line.split(",")
            if len(old_cells) != len(cells):
                raise ValueError(f"Check the hand measurements on line {i + 1}.")
            old_cells.extend([""] * (len(columns) - len(cells)))
            lines[i] = ",".join([old_cells[0], "", "", "", *old_cells[1:]])

    # A confirmation applies only to the file revision shown to this operator.
    if occupied and version != current:
        return current
    if target is None:
        lines.append(",".join(row))
    else:
        lines[target] = ",".join(row)
    content = newline.join(lines)
    if not text or text.endswith("\n"):
        content += newline

    path.parent.mkdir(parents=True, exist_ok=True)
    stream = NamedTemporaryFile(dir=path.parent, delete=False)
    temporary = Path(stream.name)
    try:
        with stream:
            stream.write(content.encode("utf-8"))
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return None


class QuestionnaireHandler(BaseHTTPRequestHandler):
    """Serve just the questionnaire and its illustrations, never the study data."""

    def reply(self, status, body=b"", content_type="application/json"):
        if isinstance(body, dict):
            body = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_GET(self):
        if self.headers.get("Host") != self.server.host:
            return self.reply(403)
        if self.path == "/":
            html = (DOCS / "user_study_docs/questionnaire.html").read_bytes()
            html = html.replace(b'<html lang="en">', b'<html lang="en" data-direct-save>', 1)
            self.reply(200, html, "text/html; charset=utf-8")
        elif self.path in ("/images/roll_pitch_yaw.png", "/images/hand_measurements_demo.png"):
            self.reply(200, (DOCS / self.path.lstrip("/")).read_bytes(), "image/png")
        else:
            self.reply(404)

    def do_POST(self):
        if self.path != "/save":
            return self.reply(404)
        if (self.headers.get("Host") != self.server.host
                or self.headers.get("Origin") != "http://" + self.server.host
                or self.headers.get_content_type() != "application/json"):
            return self.reply(403)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 2048:
                return self.reply(400)
            request = json.loads(self.rfile.read(size))
            if not isinstance(request, dict):
                return self.reply(400)
            with self.server.write_lock:
                conflict = save_row(self.server.csv_path, request.get("answers"), request.get("version"))
        except (csv.Error, UnicodeError, json.JSONDecodeError):
            return self.reply(400, {"error": "Check the questionnaire data and CSV format."})
        except ValueError as error:
            return self.reply(400, {"error": str(error)})
        except OSError:
            return self.reply(500, {"error": "Could not write user_information.csv. Check file permissions."})
        if conflict:
            return self.reply(409, {"version": conflict})
        self.reply(204)


def create_server(data_dir=STUDY_DATA_DIR):
    server = ThreadingHTTPServer(("127.0.0.1", 0), QuestionnaireHandler)
    server.host = f"127.0.0.1:{server.server_port}"
    server.csv_path = data_dir / "user_information.csv"
    server.write_lock = Lock()
    return server


def main():
    with create_server() as server:
        url = f"http://{server.host}/"
        print(f"Open {url} to fill out the questionnaire. Press Ctrl+C to stop.", flush=True)
        Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

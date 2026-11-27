# This server hosts the raytracer UI and stores uploaded models in Amazon S3.

import os
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import boto3

BUCKET = os.environ["S3_BUCKET"]
PREFIX = "models/"
MAX_MODELS = 32
MAX_BODY = 16 * 1024 * 1024
HTML_PATH = Path(__file__).resolve().parent / "whitted_viewer.html"
S3 = boto3.client("s3")


# Filters a model name to safe characters and rejects traversal paths.
def sanitize_name(raw: str) -> str:
    if not raw or raw.startswith(".") or ".." in raw:
        return ""
    cleaned = re.sub(r"[^A-Za-z0-9._-]", "", raw)[:64]
    return cleaned if cleaned and not cleaned.startswith(".") else ""


# Builds the scrollable model library HTML from keys in the S3 bucket.
def library_html() -> str:
    resp = S3.list_objects_v2(Bucket=BUCKET, Prefix=PREFIX, MaxKeys=MAX_MODELS)
    names = sorted(
        sanitize_name(obj["Key"][len(PREFIX):])
        for obj in resp.get("Contents", [])
        if obj["Key"] != PREFIX
    )
    names = [n for n in names if n]
    if not names:
        return "<div class='lib-empty'>No stored models</div>"
    return "".join(
        f"<button type='button' class='lib-item' onclick=\"loadLibraryModel('{n}')\">{n}</button>"
        for n in names
    )


class Handler(BaseHTTPRequestHandler):
    # Suppresses default per-request stderr logging.
    def log_message(self, format: str, *args) -> None:
        return

    # Sends an HTTP response with CORS headers and its body.
    def _send(self, code: int, ctype: str, body: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, HX-Request, HX-Target, HX-Current-URL, HX-Trigger")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    # Handles CORS preflight requests.
    def do_OPTIONS(self) -> None:
        self._send(204, "text/plain", b"")

    # Serves the UI HTML, S3 library list, and stored model bytes.
    def do_GET(self) -> None:
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path in ("/", "/index.html"):
            self._send(200, "text/html; charset=utf-8", HTML_PATH.read_bytes())
        elif u.path == "/api/library":
            self._send(200, "text/html; charset=utf-8", library_html().encode("utf-8"))
        elif u.path == "/api/library/get":
            name = sanitize_name(q.get("name", [""])[0])
            if not name:
                self._send(400, "text/plain", b"Invalid name")
                return
            try:
                data = S3.get_object(Bucket=BUCKET, Key=PREFIX + name)["Body"].read()
                self._send(200, "application/octet-stream", data)
            except Exception:
                self._send(404, "text/plain", b"Not found")
        else:
            self._send(404, "text/plain", b"Not found")

    # Validates and uploads a triangle buffer to the S3 bucket.
    def do_POST(self) -> None:
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path != "/api/library/save":
            self._send(404, "text/plain", b"Not found")
            return
        name = sanitize_name(q.get("name", [""])[0])
        length = int(self.headers.get("Content-Length", "0"))
        if not name or length < 36 or length > MAX_BODY or length % 36 != 0:
            self._send(400, "text/plain", b"Invalid upload")
            return
        body = self.rfile.read(length)
        S3.put_object(Bucket=BUCKET, Key=PREFIX + name, Body=body)
        self._send(200, "text/html; charset=utf-8", library_html().encode("utf-8"))


# Starts the S3-backed UI and library server on port 5000.
def main() -> None:
    port = int(os.environ.get("PORT", "5000"))
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print(f"EC2 S3 server listening on port {port} (bucket={BUCKET})", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()

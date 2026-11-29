# Cloud Whitted CPU Raytracer

A pure C++17 multi-threaded Whitted raytracer and HTTP/1.1 keep-alive server with per-user authentication, isolated Amazon S3 model storage, and gzip-compressed frame streaming.

## Architecture

```mermaid
flowchart LR
    Browser["Browser (Brave / Chrome / Edge)"]
    CPP["EC2 Pure C++ Server (:5000)\nwhitted_cpp + aws_s3_auth.hpp\n(HTTP/1.1 keep-alive + gzip + auth)"]
    S3["Amazon S3 Bucket\nusers/* & models/<user>/*"]

    Browser -- "GET / & POST /api/login, /api/register" --> CPP
    Browser -- "1-RTT POST /api/camera?frame=1 (gzip)" --> CPP
    Browser -- "GET/POST /api/library*" --> CPP
    CPP -- "IMDSv2 IAM Role + SigV4 (libcurl)" --> S3
```

---

## Key Components

### 1. Pure C++ Server ([whitted_cpp.cpp](whitted_cpp.cpp) + [aws_s3_auth.hpp](aws_s3_auth.hpp))
- **Cross-Platform Sockets:** Supports Winsock2 (`_WIN32`) for local standalone runs (`127.0.0.1:8766`) and POSIX sockets + `TCP_NODELAY` on Linux (`0.0.0.0:PORT`).
- **HTTP/1.1 Keep-Alive & 1-RTT Streaming:** Preserves pipelined `rx_buf` across requests on persistent connections. `POST /api/camera?frame=1` renders and returns the `480×270` RGBA frame directly in one round-trip, compressed with `zlib` (`Content-Encoding: gzip`, level 1).
- **Per-User Auth & Scene Isolation:**
  - `POST /api/register`, `POST /api/login`, `POST /api/logout`, `GET /api/me` using `PKCS5_PBKDF2_HMAC` (SHA-256, 120k iterations, 16-byte random salt) and HMAC-SHA256 signed `HttpOnly` cookie (`whitted_session`).
  - User records stored in S3 at `users/<username>.json`; models isolated under `models/<username>/<name>`.
  - Per-user `Engine` LRU cache (`MAX_CACHED_ENGINES = 16`) so each user keeps an independent mesh, BVH, camera, bounce count, and material.
- **S3 SigV4 via IMDSv2:** Uses `libcurl` + OpenSSL with EC2 IAM role credentials (`WhittedEC2S3Role`) when `S3_BUCKET` is set, or local `models/` fallback when unset.

### 2. Browser Client ([whitted_viewer.html](whitted_viewer.html))
- **Same-Origin Routing:** Uses `COMPUTE_BASE = ""` and `STORAGE_BASE = ""` on port `5000`.
- **Floating Login & Account Panel:** Centered flat `<fieldset>` login/register overlay when unauthenticated; `<fieldset><legend>Account</legend>` with `Logout` at the bottom of the left panel when signed in.
- **`camDirty` Coalescing:** Ensures the final camera angle after mouse drag/wheel is never dropped while a frame request is in flight.

---

## Repository Files

| File | Role |
|---|---|
| [whitted_cpp.cpp](whitted_cpp.cpp) | Multi-threaded C++17 Whitted raytracer, HTTP/1.1 keep-alive server, per-user engine cache |
| [aws_s3_auth.hpp](aws_s3_auth.hpp) | `zlib` gzip, OpenSSL PBKDF2/HMAC auth, IMDSv2 + `libcurl` S3 SigV4 client |
| [whitted_viewer.html](whitted_viewer.html) | Minimal htmx + Canvas frontend with floating login box and `camDirty` coalescing |
| [ec2_s3_server.py](ec2_s3_server.py) | Legacy Python S3 UI relay (superseded by pure C++ server) |
| [deploy_aws.sh](deploy_aws.sh) | AWS CLI provisioning script (S3 bucket, IAM role `WhittedEC2S3Role`, Security Group) |
| [.gitignore](.gitignore) | Excludes compiled binaries and local `models/` directory |

---

## Building & Running

### Local (Windows)
```powershell
zig c++ -O3 -std=c++17 -Wall -Wextra -Werror whitted_cpp.cpp -o whitted_cpp.exe -lws2_32
.\whitted_cpp.exe
```
Open **http://127.0.0.1:8766/**.

### EC2 (Amazon Linux 2023)
```bash
sudo dnf install -y gcc-c++ zlib-devel openssl-devel libcurl-devel
g++ -O3 -std=c++17 -pthread whitted_cpp.cpp -lz -lcrypto -lcurl -o whitted_cpp
PORT=5000 S3_BUCKET=saticson-whitted-models-<account_id> AWS_REGION=ap-southeast-2 ./whitted_cpp
```

# Hybrid-Cloud Whitted CPU Raytracer

A split-architecture 3D raytracer where **AWS hosts the UI and durable 3D model storage**, while **your local machine runs the multi-threaded C++ CPU compute engine**.

## Why Split Cloud Storage from Local Compute

Sending raw `480×270` RGBA frames (`518,412` bytes per frame) over the internet on every camera drag adds network lag and saturates a free-tier `t2.micro` or `t3.micro` CPU. Running [whitted_cpp.cpp](whitted_cpp.cpp) on local hardware keeps raytracing at ~3–5 ms per frame across all CPU threads, while AWS provides a public URL and persistent object storage in Amazon S3.

```mermaid
flowchart LR
    Browser["Browser (Zen / Chrome / Edge)"]
    EC2["AWS EC2 t2.micro / t3.micro\n(ec2_s3_server.py :5000)"]
    S3["Amazon S3 Bucket\n(models/*)"]
    Local["Local PC\n(whitted_cpp.exe :8766)"]

    Browser -- "GET / (HTML UI)" --> EC2
    Browser -- "GET/POST /api/library*" --> EC2
    EC2 -- "IAM Role (Boto3)" --> S3
    Browser -- "CORS + PNA: /api/import, /api/camera,\n/api/bounces, /api/material, /api/frame.bin" --> Local
```

---

## Cloud Architecture & Components

### 1. Hosted Control & Storage Tier (AWS)

| Resource | Purpose | Configuration |
|---|---|---|
| **Amazon S3** | Durable storage for imported triangle buffers (`models/<name>`) | Private bucket (`BlockPublicAcls`, `RestrictPublicBuckets` enabled), max `32` models, max `16 MB` per upload |
| **AWS IAM (`WhittedEC2S3Role`)** | Grants EC2 access to S3 without static credentials on disk | Instance profile with `s3:ListBucket`, `s3:GetObject`, `s3:PutObject` scoped to the bucket ARN |
| **Amazon EC2 (`t2.micro` / `t3.micro`)** | Serves the frontend and relays library requests to S3 | Amazon Linux 2023 in the default VPC, running `ec2_s3_server.py` as `whitted-ui.service` |
| **Security Group (`whitted-ui-sg`)** | Exposes the web UI | Inbound `TCP 5000` (`0.0.0.0/0`) |

- **Implementation ([ec2_s3_server.py](ec2_s3_server.py)):**
  - Uses Python's `ThreadingHTTPServer` and `boto3` (`S3 = boto3.client("s3")`).
  - `sanitize_name` restricts filenames to `[A-Za-z0-9._-]` (max `64` chars) and blocks `..` or leading dots before reading or writing `models/<name>` in S3.
  - Validates uploaded buffers (`>= 36` bytes, divisible by `36`, `<= 16 MB`) before calling `S3.put_object`.
  - Emits CORS headers (`Access-Control-Allow-Origin: *`) on responses.

### 2. Browser Edge Client ([whitted_viewer.html](whitted_viewer.html))

- **Automatic Split Routing:**
  - Sets `COMPUTE_BASE` to `""` when opened locally on port `8766`, and `"http://127.0.0.1:8766"` when served from EC2 on port `5000`.
  - Sets `STORAGE_BASE = ""` so `/api/library*` always targets the hosted EC2/S3 origin.
  - Configures `htmx.config.selfRequestsOnly = false` and an `htmx:configRequest` listener so htmx forms and buttons route cleanly across origins.
- **Client-Side glTF/GLB Parsing:**
  - `extractGltfTriangles` parses `.glb`, embedded `.gltf`, or `.gltf + .bin` files in the browser using `JSON.parse` and `DataView`, packing each triangle as nine `float32` coordinates (`36` bytes per triangle).
  - On upload, the browser saves the triangle buffer to S3 via `POST /api/library/save?name=...`, refreshes the scrollable `#model-library` list, and sends the buffer to local compute via `POST /api/import?name=...`.
  - Clicking any filename in **Library** runs `loadLibraryModel(name)` to fetch the stored buffer from S3 (via EC2) and load it into the local C++ BVH engine.

### 3. Local CPU Compute Tier ([whitted_cpp.cpp](whitted_cpp.cpp))

- **Pure C++17, Multi-Threaded, Iterative:**
  - Compiled with `-O3 -std=c++17 -Wall -Wextra -Werror` (no CUDA, no external libraries, Winsock2 HTTP server on `127.0.0.1:8766`).
  - Emits CORS and Private Network Access headers (`Access-Control-Allow-Origin: *`, `Access-Control-Allow-Private-Network: true`, `Access-Control-Expose-Headers: HX-Trigger`) plus `204` `OPTIONS` preflight responses so a remote EC2 page can call `127.0.0.1:8766`.
- **Raytracing Pipeline:**
  - **Mesh Normalization (`fit_mesh_to_plane`):** Centers the model on `X/Z = 0`, scales it to fit `2.2` units, and places `min.y = 0` on the checkerboard plane.
  - **Iterative BVH (`build_bvh`, `hit_bvh`):** Median-split bounding box hierarchy using a fixed stack (`BVH_STACK = 64`, max depth `32`, max `100,000` triangles) and Möller–Trumbore ray-triangle tests (`hit_tri`).
  - **Deterministic Whitted Shading (`trace_whitted`, `shade_phong`):** Fixed point light at `(3.5, 5.2, 3.5)`, shadow ray occlusion checks, `0 / 1 / 2` mirror bounces, and three materials:
    - `0: Plastic` — red diffuse shading with Phong highlights.
    - `1: Mirror` — `94%` reflection (`R = D - 2(D·N)N`).
    - `2: Gold` — `30%` shaded gold mixed with `70%` gold-tinted reflection.
  - **Thread Pool (`Engine::render_locked`):** Distributes the `270` scanlines across all hardware CPU threads using `std::atomic<int>` and streams raw `480×270` RGBA pixels via `/api/frame.bin`.

---

## Repository Files

| File | Role |
|---|---|
| [whitted_cpp.cpp](whitted_cpp.cpp) | Local multi-threaded C++17 Whitted raytracer and CORS-enabled HTTP server (`:8766`) |
| [whitted_viewer.html](whitted_viewer.html) | Minimal htmx + Canvas frontend with automatic EC2/local split routing |
| [ec2_s3_server.py](ec2_s3_server.py) | EC2 UI host and S3 `/api/library*` relay (`:5000`) |
| [deploy_aws.sh](deploy_aws.sh) | AWS CLI script that provisions S3, IAM Role, Security Group, and EC2 `t2.micro`/`t3.micro` |
| [.gitignore](.gitignore) | Excludes compiled binaries and local `models/` directory |

---

## Running Locally (Compute Engine)

Compile and start the local compute engine on Windows (using `zig c++` or `g++` / MinGW):

```powershell
zig c++ -O3 -std=c++17 -Wall -Wextra -Werror whitted_cpp.cpp -o whitted_cpp.exe -lws2_32
.\whitted_cpp.exe
```

Open **http://127.0.0.1:8766/** for standalone local use (compute + local `models/` storage).

---

## Deploying UI & S3 Storage to AWS

### Automated Deployment (`deploy_aws.sh`)

Run [deploy_aws.sh](deploy_aws.sh) from **AWS CloudShell** or any authenticated AWS CLI shell:

```bash
curl -fsSL https://raw.githubusercontent.com/Saticson/whitted-raytracer/main/deploy_aws.sh | bash
```

The script performs these steps:
1. Creates private S3 bucket `saticson-whitted-models-<account_id>` with public access blocked.
2. Creates IAM role and instance profile `WhittedEC2S3Role` with `s3:ListBucket`, `s3:GetObject`, and `s3:PutObject` scoped to that bucket.
3. Creates Security Group `whitted-ui-sg` in the default VPC allowing inbound `TCP 5000`.
4. Launches one Amazon Linux 2023 Free-Tier instance (`t2.micro`, or `t3.micro` in regions without `t2.micro`) with `user-data` that installs `boto3`, downloads `ec2_s3_server.py` and `whitted_viewer.html`, and enables `whitted-ui.service`.
5. Prints `DEPLOYED: http://<EC2_PUBLIC_IP>:5000/`.

### Connecting Your Local Compute to the AWS Host

1. Keep `whitted_cpp.exe` running on your local machine (`127.0.0.1:8766`).
2. Wait ~60 seconds after EC2 reaches `running` for `user-data` to start `whitted-ui.service`.
3. Open `http://<EC2_PUBLIC_IP>:5000/` in your browser (note: serving over HTTP avoids HTTPS mixed-content blocks when browsers like Firefox/Zen call `http://127.0.0.1:8766`).

---

## AWS Free Tier & Cleanup

- Fits within AWS Free Plan credits (`$100–$200`, up to `6` months) or legacy 12-Month Free Tier (`750 hrs/month` `t2.micro`/`t3.micro`, `30 GB` EBS, `1` public IPv4, `5 GB` S3).
- Outside free tier / credits, leaving EC2 running 24/7 costs roughly `~$15/month` (`EC2` + `EBS` + `$0.005/hr` public IPv4).
- To tear everything down and prevent charges after evaluation:
  1. Terminate the `whitted-host` EC2 instance.
  2. Empty and delete the `saticson-whitted-models-<account_id>` S3 bucket.
  3. Delete `WhittedEC2S3Role` and `whitted-ui-sg`.

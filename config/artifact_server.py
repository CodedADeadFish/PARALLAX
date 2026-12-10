#!/usr/bin/env python3
"""Read-only HTTP API for saved PARALLAX scan recordings and map artifacts."""
import json
import mimetypes
import os
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlparse


DEFAULT_ROOT = Path(os.environ.get("PARALLAX_DATA_ROOT", "/workspace")).expanduser().resolve()
SAFE = re.compile(r"^[A-Za-z0-9_.-]+$")


def allowed_origins():
    return {item.strip() for item in os.environ.get(
        "ARTIFACT_ALLOWED_ORIGINS", "http://127.0.0.1:8080,http://localhost:8080"
    ).split(",") if item.strip()}


def configured_roots():
    values = os.environ.get("PARALLAX_STORAGE_ROOTS", "/workspace,/workspace/recordings").split(",")
    roots = [DEFAULT_ROOT]
    roots.extend(Path(value.strip()).expanduser().resolve() for value in values if value.strip())
    # Discover project-owned storage profiles created below /workspace, so a
    # valid custom root can appear in the browser after the next refresh.
    for root in list(roots):
        if not root.is_dir():
            continue
        try:
            children = list(root.iterdir())
        except OSError:
            children = []
        roots.extend(child.resolve() for child in children
                     if child.is_dir() and not child.is_symlink()
                     and ((child / "maps").is_dir() or (child / "bags").is_dir()))
    unique = []
    for root in roots:
        if root not in unique:
            unique.append(root)
    return unique


def locations():
    used = set()
    for root in configured_roots():
        base = "workspace" if root == DEFAULT_ROOT else re.sub(r"[^A-Za-z0-9_.-]+", "-", root.name).strip(".-") or "storage"
        storage_id = base
        suffix = 2
        while storage_id in used:
            storage_id = f"{base}-{suffix}"
            suffix += 1
        used.add(storage_id)
        yield storage_id, root, root == DEFAULT_ROOT


def location_by_id(storage_id):
    for current_id, root, is_default in locations():
        if current_id == storage_id:
            return root, is_default
    return None, False


def default_location():
    for _, root, is_default in locations():
        if is_default:
            return root
    return DEFAULT_ROOT


def artifact_url(storage_id, is_default, category, name):
    prefix = "" if is_default else f"/storage/{storage_id}"
    return f"{prefix}/{category}/{name}"


def sessions():
    result = []
    for storage_id, root, is_default in locations():
        maps = root / "maps"
        bags = root / "bags"
        names = {yaml.stem for yaml in maps.glob("*.yaml")}
        names.update(path.name[:-len("-swept.ply")] for path in maps.glob("*-swept.ply"))
        names.update(path.name[:-len("-global.ply")] for path in maps.glob("*-global.ply"))
        names.update(path.name for path in bags.glob("*") if path.is_dir())
        for name in sorted(names, key=lambda item: max((p.stat().st_mtime for p in (maps / f"{item}.yaml", maps / f"{item}-swept.ply", maps / f"{item}-global.ply", bags / item) if p.exists()), default=0), reverse=True):
            if not SAFE.fullmatch(name):
                continue
            pgm = maps / f"{name}.pgm"
            bag = bags / name
            swept_cloud = maps / f"{name}-swept.ply"
            global_cloud = maps / f"{name}-global.ply"
            cloud = swept_cloud if swept_cloud.exists() else global_cloud
            files = []
            for suffix, kind in ((".pgm", "map"), (".yaml", "metadata"), (".data", "posegraph"),
                                 (".posegraph", "posegraph"), ("-swept.ply", "cloud"),
                                 ("-swept.json", "cloud-metadata"), ("-global.ply", "cloud"),
                                 ("-global.json", "cloud-metadata"), ("-live.json", "live-cloud")):
                path = maps / f"{name}{suffix}"
                if path.is_file():
                    files.append({"name": path.name, "kind": kind, "url": artifact_url(storage_id, is_default, "maps", path.name), "size": path.stat().st_size})
            if bag.is_dir():
                bag_size = sum(path.stat().st_size for path in bag.rglob("*") if path.is_file())
                files.append({"name": f"{name}/", "kind": "bag", "size": bag_size, "folder": True})
                for child in sorted(bag.iterdir()):
                    if child.is_file() and SAFE.fullmatch(child.name):
                        files.append({"name": f"{name}/{child.name}", "kind": "recording", "url": artifact_url(storage_id, is_default, "bags", f"{name}/{child.name}"), "size": child.stat().st_size})
            result.append({"name": name, "storage": storage_id, "storageRoot": storage_id, "map": pgm.exists(),
                           "mapUrl": artifact_url(storage_id, is_default, "maps", f"{name}.pgm"),
                           "yamlUrl": artifact_url(storage_id, is_default, "maps", f"{name}.yaml"),
                           "bag": bag.exists(), "cloud": cloud.exists(),
                           "cloudUrl": artifact_url(storage_id, is_default, "maps", cloud.name),
                           "cloudMetaUrl": artifact_url(storage_id, is_default, "maps", f"{name}-swept.json" if swept_cloud.exists() else f"{name}-global.json"),
                           "files": files,
                           "updated": max((p.stat().st_mtime for p in (maps / f"{name}.yaml", swept_cloud, global_cloud, bag) if p.exists()), default=0),
                           "size": pgm.stat().st_size if pgm.exists() else 0})
    return sorted(result, key=lambda item: item["updated"], reverse=True)


class Handler(BaseHTTPRequestHandler):
    def send_json(self, value, status=200):
        body = json.dumps(value).encode()
        self.send_response(status); self.send_header("Content-Type", "application/json")
        self.send_cors(); self.send_header("Content-Length", str(len(body)))
        self.end_headers(); self.wfile.write(body)

    def send_cors(self):
        origin = self.headers.get("Origin")
        if origin and origin in allowed_origins():
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")

    @staticmethod
    def file_for(path):
        parts = path.split("/")
        if path.startswith("/maps/") and len(parts) == 3:
            root = default_location()
            category, name = "maps", parts[2]
        elif path.startswith("/bags/") and len(parts) == 4:
            root = default_location()
            category, name = "bags", f"{parts[2]}/{parts[3]}"
        elif path.startswith("/storage/") and len(parts) in (5, 6):
            root, _ = location_by_id(parts[2])
            category, name = parts[3], "/".join(parts[4:])
        else:
            return None
        if root is None or category not in {"maps", "bags"}:
            return None
        name_parts = name.split("/")
        if not name_parts or any(not SAFE.fullmatch(part) for part in name_parts):
            return None
        category_root = (root / category).resolve()
        file = (category_root / Path(*name_parts)).resolve(strict=False)
        try:
            file.relative_to(category_root)
        except ValueError:
            return None
        if category == "maps" and file.suffix not in (".pgm", ".yaml", ".data", ".posegraph", ".ply", ".json"):
            return None
        return file

    def do_GET(self):
        path = unquote(urlparse(self.path).path)
        if path == "/sessions":
            return self.send_json({"sessions": sessions(), "storageRoots": [{"id": storage_id, "label": storage_id} for storage_id, _, _ in locations()]})
        file = self.file_for(path)
        if file is not None and file.is_file():
            data = file.read_bytes(); self.send_response(200)
            self.send_header("Content-Type", mimetypes.guess_type(str(file))[0] or "application/octet-stream")
            self.send_cors(); self.send_header("Content-Length", str(len(data)))
            self.end_headers(); self.wfile.write(data); return
        if path.startswith("/maps/") or path.startswith("/bags/") or path.startswith("/storage/"):
            return self.send_json({"error": "not found"}, 404)
        self.send_json({"service": "parallax recordings", "sessions": "/sessions"})

    def log_message(self, *_):
        return


if __name__ == "__main__":
    port = int(os.environ.get("ARTIFACT_PORT", "8081"))
    ThreadingHTTPServer((os.environ.get("ARTIFACT_ADDRESS", "127.0.0.1"), port), Handler).serve_forever()

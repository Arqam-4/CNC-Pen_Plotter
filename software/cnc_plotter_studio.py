"""CNC PLOTTER STUDIO - MASTER FINAL BUILD (Programming for AI project).

SOFTWARE FLOW (use this sequence during the project demo)
---------------------------------------------------------
1. Tkinter GUI (or Local Web Dashboard) loads an Image (JPG/PNG/BMP),
   a single-page PDF, a .txt file / typed text (Robotic or Natural Handwriting),
   a Freehand Drawing, or a Human vs. Minimax AI Tic-Tac-Toe game.
2. Auto Detect estimates whether an image is line art, a colored icon,
   or a photograph. The user can override its heuristic decision.
3. OpenCV converts the image to a binary edge/foreground mask.
4. Zhang-Suen thinning reduces thick masks to one-pixel-wide centerlines.
5. Pixel connectivity tracing produces polylines (pen-down strokes).
6. Y-flip-aware Nearest-Neighbor + 2-Opt local search orders image strokes
   starting from physical work zero (0, 0) to shorten pen-up travel.
   Typed text, handwriting, sketches, and Tic-Tac-Toe use direct vector paths.
7. Job Estimator computes draw distance, pen-up travel, servo waits,
   2-Opt savings, and realistic GRBL-capped print duration.
8. Animated Toolpath Simulator previews stroke-by-stroke motion on the
   physical 230 x 190 mm bed (Play/Pause/Scrub).
9. Unified validated G-code export writes offline files for UGS:
   G0 travel, G1 drawing, M3 S200 pen UP (default), M3 S90 pen DOWN.
10. UGS streams G-code over USB to Arduino Uno/GRBL (Tic-Tac-Toe also
    supports optional direct USB streaming with GRBL handshake & idle wait).

DIRECT PLOTTING (send_gcode merged in)
--------------------------------------
- GUI: button "6. Plot Directly (Pause / Resume / Pen)". Pause at any time, move the pen
  up or down, resume, skip lines, and auto-resume after an Arduino reset or USB drop.
- Terminal: python cnc_plotter_studio.py --send drawing.gcode --serial-port /dev/ttyUSB0
  (press P or Space to pause; same Resume / Skip / Pen up / Pen down menu).

VERIFIED MACHINE PROFILE
------------------------
- Work envelope: strict positive quadrant X = 0..230 mm, Y = 0..190 mm
- Start position: physical work zero (0, 0), pen UP by default
- Pen UP: M3 S200 | Pen DOWN: M3 S90 | Servo dwell: G4 P0.4
- Requested feed: up to F1000 (GRBL $110/$111 axis cap = 500 mm/min)
- Jog reference (in UGS): $J=G21G91X10F5000 / $J=G21G91Y10F5000
"""

import argparse
import ast
import base64
import csv
import hashlib
import heapq
import io
import json
import xml.etree.ElementTree as ET
import math
import os
import queue
import random
import re
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
import uuid
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

try:
    import tkinter as tk
    from tkinter import filedialog, messagebox, simpledialog, ttk
    from PIL import ImageTk

    TKINTER_AVAILABLE = True
except Exception:
    tk = None
    filedialog = messagebox = simpledialog = ttk = ImageTk = None
    TKINTER_AVAILABLE = False

try:
    import serial
    from serial.tools import list_ports

    PYSERIAL_AVAILABLE = True
except Exception:
    serial = None
    list_ports = None
    PYSERIAL_AVAILABLE = False

try:
    import fitz as _pymupdf
except Exception:
    _pymupdf = None

try:
    import pypdfium2 as _pypdfium2
except Exception:
    _pypdfium2 = None


MAX_X_MM = 230.0
MAX_Y_MM = 190.0
BOUND_EPS = 1e-6
MAX_REQUESTED_FEED_MM_MIN = 1000.0
GRBL_AXIS_MAX_MM_MIN = 500.0
PEN_UP_S = 200
PEN_DOWN_S = 90
PEN_UP = f"M3 S{PEN_UP_S}"
PEN_DOWN = f"M3 S{PEN_DOWN_S}"
PEN_WAIT_SECONDS = 0.55
MAX_IMAGE_SIDE = 800
UGS_HANDOFF_DIR = Path(__file__).resolve().parent / "UGS_Ready"
GRBL_BACKUP_DIR = Path(__file__).resolve().parent / "GRBL_Backups"
NEIGHBORS = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]


MODE_LABELS = {
    "drawing": "Line art",
    "color": "Colored logo",
    "photo": "Photo edges",
    "hatch": "Photo hatch shading",
}


def detect_image_mode(image):
    """Return (mode, confidence, explanation) from lightweight image statistics."""
    if image is None or image.size == 0 or image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("Auto Detect requires a BGR image.")

    height, width = image.shape[:2]
    factor = min(1.0, 256.0 / max(height, width))
    if factor < 1.0:
        sample = cv2.resize(
            image,
            (max(1, round(width * factor)), max(1, round(height * factor))),
            interpolation=cv2.INTER_AREA,
        )
    else:
        sample = image.copy()

    sample = cv2.GaussianBlur(sample, (3, 3), 0)

    hsv = cv2.cvtColor(sample, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(sample, cv2.COLOR_BGR2GRAY)
    saturation = hsv[:, :, 1]
    value = hsv[:, :, 2]

    quant = sample.astype(np.int32) // 32
    codes = quant[:, :, 0] * 64 + quant[:, :, 1] * 8 + quant[:, :, 2]
    histogram = np.bincount(codes.ravel(), minlength=512)
    palette_top8 = float(np.sort(histogram)[-8:].sum() / histogram.sum())

    colorful_ratio = float(np.mean((saturation >= 55) & (value >= 55)))
    white_ratio = float(np.mean((gray >= 235) & (saturation < 35)))
    black_ratio = float(np.mean(gray <= 70))
    extreme_ratio = float(np.mean((gray <= 55) | (gray >= 210)))
    edge_ratio = float(np.mean(cv2.Canny(gray, 60, 150) != 0))
    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    dark_mask = cv2.threshold(gray, 160, 255, cv2.THRESH_BINARY_INV)[1]
    num_labels, _labels, stats, _ = cv2.connectedComponentsWithStats(dark_mask, 8)
    component_count = sum(
        1 for i in range(1, num_labels) if 8 <= stats[i, cv2.CC_STAT_AREA] <= 2500
    )

    if (
        colorful_ratio < 0.04
        and white_ratio > 0.50
        and extreme_ratio > 0.80
        and edge_ratio < 0.18
        and component_count < 25
    ):
        confidence = "High" if white_ratio > 0.65 else "Medium"
        return "drawing", confidence, "clean monochrome drawing on a plain background"

    if (
        colorful_ratio > 0.03
        and white_ratio > 0.25
        and black_ratio > 0.008
        and component_count >= 4
    ):
        confidence = "High" if colorful_ratio > 0.06 and component_count >= 8 else "Medium"
        return (
            "photo",
            confidence,
            "mixed colored logo and text; photo edges preserve outlines and lettering",
        )

    if white_ratio < 0.18 and lap_var > 85 and edge_ratio > 0.045:
        return "photo", "Medium", "textured colored image without a plain white background"

    if (
        colorful_ratio >= 0.10
        and palette_top8 >= 0.60
        and edge_ratio < 0.18
        and component_count < 18
    ):
        confidence = "High" if palette_top8 >= 0.72 else "Medium"
        return "color", confidence, "flat colored logo/icon with clear boundaries"

    if lap_var > 120 or edge_ratio >= 0.12 or palette_top8 < 0.52:
        confidence = "High" if lap_var > 180 or edge_ratio >= 0.16 else "Medium"
        return "photo", confidence, "many tonal variations, details or texture"

    return "photo", "Medium", "fallback to photo edges for safer general-purpose plotting"


def decode_image_bytes(raw_bytes):
    """Decode PNG/JPG/BMP bytes to 8-bit BGR, compositing alpha on white."""
    arr = np.frombuffer(raw_bytes, dtype=np.uint8)
    image = cv2.imdecode(arr, cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError("Unsupported or damaged image file.")
    if image.dtype == np.uint16:
        image = (image / 257).astype(np.uint8)
    elif image.dtype != np.uint8:
        raise ValueError("Unsupported image pixel format; use 8-bit JPG/PNG/BMP.")
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 4:
        alpha = image[:, :, 3:4].astype(np.float32) / 255.0
        image = np.clip(image[:, :, :3] * alpha + 255.0 * (1.0 - alpha), 0, 255).astype(np.uint8)
    h, w = image.shape[:2]
    if w < 2 or h < 2:
        raise ValueError("Image is too small to extract a drawing (min 2x2 pixels).")
    if max(w, h) > MAX_IMAGE_SIDE:
        ratio = MAX_IMAGE_SIDE / max(w, h)
        image = cv2.resize(image, None, fx=ratio, fy=ratio, interpolation=cv2.INTER_AREA)
    return image


def get_pdf_page_count(pdf_source):
    """Return total page count of a PDF (Path/str or raw bytes)."""
    if _pymupdf is not None:
        doc = (
            _pymupdf.open(stream=pdf_source, filetype="pdf")
            if isinstance(pdf_source, (bytes, bytearray))
            else _pymupdf.open(str(pdf_source))
        )
        try:
            return len(doc)
        finally:
            doc.close()
    if _pypdfium2 is not None:
        doc = _pypdfium2.PdfDocument(pdf_source)
        try:
            return len(doc)
        finally:
            doc.close()
    raise RuntimeError(
        "PDF import requires PyMuPDF or pypdfium2.\n"
        "Install one with:  pip install pymupdf   (or pip install pypdfium2)"
    )


def render_pdf_page_to_bgr(pdf_source, page_num=1, dpi=200):
    """Render a single 1-indexed PDF page onto white background as BGR uint8."""
    if page_num < 1:
        raise ValueError("PDF page number must be >= 1.")

    if _pymupdf is not None:
        doc = (
            _pymupdf.open(stream=pdf_source, filetype="pdf")
            if isinstance(pdf_source, (bytes, bytearray))
            else _pymupdf.open(str(pdf_source))
        )
        try:
            total = len(doc)
            if total == 0:
                raise ValueError("PDF has no pages.")
            if page_num > total:
                raise ValueError(f"Page {page_num} out of range (PDF has {total} page(s)).")
            page = doc[page_num - 1]
            scale = dpi / 72.0
            pix = page.get_pixmap(matrix=_pymupdf.Matrix(scale, scale), alpha=False)
            rgb = np.frombuffer(pix.samples, dtype=np.uint8).reshape(pix.height, pix.width, pix.n)
            if pix.n == 1:
                bgr = cv2.cvtColor(rgb, cv2.COLOR_GRAY2BGR)
            elif pix.n == 4:
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGBA2BGR)
            else:
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        finally:
            doc.close()
    elif _pypdfium2 is not None:
        doc = _pypdfium2.PdfDocument(pdf_source)
        try:
            total = len(doc)
            if total == 0:
                raise ValueError("PDF has no pages.")
            if page_num > total:
                raise ValueError(f"Page {page_num} out of range (PDF has {total} page(s)).")
            page = doc[page_num - 1]
            bitmap = page.render(scale=dpi / 72.0)
            pil_img = bitmap.to_pil().convert("RGB")
            rgb = np.asarray(pil_img, dtype=np.uint8)
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            page.close()
        finally:
            doc.close()
    else:
        raise RuntimeError(
            "PDF import requires PyMuPDF or pypdfium2.\n"
            "Install one with:  pip install pymupdf   (or pip install pypdfium2)"
        )

    h, w = bgr.shape[:2]
    if max(w, h) > MAX_IMAGE_SIDE:
        ratio = MAX_IMAGE_SIDE / max(w, h)
        bgr = cv2.resize(bgr, None, fx=ratio, fy=ratio, interpolation=cv2.INTER_AREA)
    return bgr, total


def enhance_contrast_gray(image):
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    l2 = clahe.apply(l)
    merged = cv2.merge((l2, a, b))
    enhanced = cv2.cvtColor(merged, cv2.COLOR_LAB2BGR)
    gray = cv2.cvtColor(enhanced, cv2.COLOR_BGR2GRAY)
    gray = cv2.bilateralFilter(gray, 7, 50, 50)
    return gray


def colored_logo_edges(image, sensitivity=100):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    saturated = cv2.inRange(hsv, (0, 35, 35), (179, 255, 255))
    saturated = cv2.morphologyEx(saturated, cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))
    if cv2.countNonZero(saturated) < image.shape[0] * image.shape[1] * 0.006:
        raise ValueError("No substantial colored regions found. Choose Line art or Photo instead.")

    enhanced_gray = enhance_contrast_gray(image)
    blurred_color = cv2.bilateralFilter(image, 7, 60, 60)
    low = max(20, int(float(sensitivity) * 0.40))
    high = max(low + 25, int(float(sensitivity) * 1.15))

    edges_gray = cv2.Canny(enhanced_gray, low, high)
    edges_color = cv2.Canny(blurred_color, low, high)
    edges = cv2.bitwise_or(edges_gray, edges_color)

    region = cv2.dilate(saturated, np.ones((9, 9), dtype=np.uint8))
    edges = cv2.bitwise_and(edges, region)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))
    return edges


def photo_edges_enhanced(image, sensitivity=100, suppress_stripes=True):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.fastNlMeansDenoising(gray, None, 9, 7, 21)
    clahe = cv2.createCLAHE(clipLimit=1.7, tileGridSize=(8, 8))
    gray = clahe.apply(gray)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    low = max(25, int(float(sensitivity) * 0.75))
    high = min(255, max(low + 40, int(float(sensitivity) * 1.85)))
    edges = cv2.Canny(gray, low, high)

    if suppress_stripes:
        h, w = edges.shape
        kernel_width = max(28, round(w * 0.20))
        horizontal = cv2.morphologyEx(
            edges,
            cv2.MORPH_OPEN,
            cv2.getStructuringElement(cv2.MORPH_RECT, (kernel_width, 1)),
        )
        if cv2.countNonZero(horizontal):
            remove = cv2.dilate(horizontal, np.ones((2, 3), dtype=np.uint8))
            edges = cv2.bitwise_and(edges, cv2.bitwise_not(remove))
    return edges


def source_has_horizontal_scanlines(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dark = cv2.threshold(gray, 140, 255, cv2.THRESH_BINARY_INV)[1]
    h, w = dark.shape
    if min(h, w) < 48:
        return False
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (max(18, int(w * 0.5)), 1))
    long_runs = cv2.morphologyEx(dark, cv2.MORPH_OPEN, kernel)
    return (cv2.countNonZero(long_runs) / (h * w)) > 0.018


def is_long_horizontal_stripe(path, width, height):
    if len(path) < 2:
        return False
    pts = np.asarray(path, dtype=np.float32)
    dx = float(np.ptp(pts[:, 0]))
    dy = float(np.ptp(pts[:, 1]))
    return dx > 0.42 * width and dy < max(5.0, 0.013 * height)


def thin_lines(binary):
    a = (binary > 0).astype(np.uint8)
    while True:
        changed = False
        for phase in (0, 1):
            q = np.pad(a, 1)
            p2 = q[:-2, 1:-1]
            p3 = q[:-2, 2:]
            p4 = q[1:-1, 2:]
            p5 = q[2:, 2:]
            p6 = q[2:, 1:-1]
            p7 = q[2:, :-2]
            p8 = q[1:-1, :-2]
            p9 = q[:-2, :-2]

            count = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            transitions = ((p2 == 0) & (p3 == 1)).astype(np.uint8)
            for first, second in [
                (p3, p4),
                (p4, p5),
                (p5, p6),
                (p6, p7),
                (p7, p8),
                (p8, p9),
                (p9, p2),
            ]:
                transitions += (first == 0) & (second == 1)

            if phase == 0:
                corners_ok = ((p2 * p4 * p6) == 0) & ((p4 * p6 * p8) == 0)
            else:
                corners_ok = ((p2 * p4 * p8) == 0) & ((p2 * p6 * p8) == 0)

            remove = (a == 1) & (count >= 2) & (count <= 6) & (transitions == 1) & corners_ok
            if np.any(remove):
                a[remove] = 0
                changed = True
        if not changed:
            break
    return a


def trace_strokes(skeleton, min_length, tolerance):
    ys, xs = np.where(skeleton != 0)
    pixels = set(zip(xs.tolist(), ys.tolist()))
    adj = {}
    for x, y in pixels:
        adj[(x, y)] = [
            (x + dx, y + dy)
            for dx, dy in NEIGHBORS
            if (x + dx, y + dy) in pixels
            and not (dx != 0 and dy != 0 and ((x + dx, y) in pixels or (x, y + dy) in pixels))
        ]
    used = set()

    def edge(a, b):
        return (a, b) if a < b else (b, a)

    def follow(start, next_pixel):
        pts = [start, next_pixel]
        used.add(edge(start, next_pixel))
        prev, current = start, next_pixel
        while len(adj[current]) == 2:
            candidate = adj[current][0]
            if candidate == prev:
                candidate = adj[current][1]
            segment = edge(current, candidate)
            if segment in used:
                break
            used.add(segment)
            pts.append(candidate)
            prev, current = current, candidate
        return pts

    raw_paths = []
    for point, linked in adj.items():
        if len(linked) != 2:
            for other in linked:
                if edge(point, other) not in used:
                    raw_paths.append(follow(point, other))

    for point, linked in adj.items():
        for other in linked:
            if edge(point, other) not in used:
                raw_paths.append(follow(point, other))

    paths = []
    for points in raw_paths:
        arr = np.array(points, dtype=np.float32)
        if len(arr) < 2:
            continue
        distance = np.linalg.norm(np.diff(arr, axis=0), axis=1).sum()
        if distance < min_length:
            continue
        closed = points[0] == points[-1]
        approx = cv2.approxPolyDP(arr.reshape(-1, 1, 2), tolerance, closed)
        simplified = [tuple(map(int, p[0])) for p in approx]
        if closed and len(simplified) >= 3:
            simplified.append(simplified[0])
        if len(simplified) >= 2 and simplified[0] != simplified[1]:
            paths.append(simplified)
    return paths


def _travel_distance_px(paths, origin):
    if not paths:
        return 0.0
    total = 0.0
    pos = origin
    for p in paths:
        total += math.hypot(p[0][0] - pos[0], p[0][1] - pos[1])
        pos = p[-1]
    return total


def optimize_paths(paths, image_height=None, use_2opt=True, max_2opt_seconds=1.5):
    """Order image strokes using Y-flip-aware Nearest-Neighbor + 2-Opt local search.

    Physical work zero (0, 0) maps to bottom-left pixel (0, image_height - 1).
    Returns (ordered_paths, stats_dict).
    """
    if not paths:
        return [], {
            "raw_travel_px": 0.0,
            "nn_travel_px": 0.0,
            "opt_travel_px": 0.0,
            "nn_vs_opt_saved_pct": 0.0,
            "raw_vs_opt_saved_pct": 0.0,
            "two_opt_swaps": 0,
            "used_2opt": False,
        }

    origin = (0.0, float(image_height - 1)) if image_height and image_height > 0 else (0.0, 0.0)
    raw_travel = _travel_distance_px(paths, origin)

    remaining = [list(p) for p in paths]
    n = len(remaining)
    starts = np.asarray([p[0] for p in remaining], dtype=np.float64)
    ends = np.asarray([p[-1] for p in remaining], dtype=np.float64)
    closed = np.array([len(p) >= 3 and p[0] == p[-1] for p in remaining], dtype=bool)
    active = np.ones(n, dtype=bool)
    ordered = []
    position = np.array(origin, dtype=np.float64)

    for _ in range(n):
        d_start = np.sum((starts - position) ** 2, axis=1)
        d_end = np.sum((ends - position) ** 2, axis=1)
        d_end[closed] = np.inf
        d_start[~active] = np.inf
        d_end[~active] = np.inf
        scores = np.minimum(d_start, d_end)
        index = int(np.argmin(scores))
        active[index] = False
        chosen = remaining[index]

        if closed[index]:
            points = chosen[:-1]
            k = min(
                range(len(points)),
                key=lambda j: (points[j][0] - position[0]) ** 2 + (points[j][1] - position[1]) ** 2,
            )
            chosen = points[k:] + points[:k] + [points[k]]
        elif d_end[index] < d_start[index]:
            chosen = chosen[::-1]

        ordered.append(chosen)
        position[:] = chosen[-1]

    nn_travel = _travel_distance_px(ordered, origin)
    swaps = 0

    if use_2opt and n >= 3:
        deadline = time.monotonic() + max_2opt_seconds
        ord_starts = [p[0] for p in ordered]
        ord_ends = [p[-1] for p in ordered]
        ord_closed = [len(p) >= 3 and p[0] == p[-1] for p in ordered]

        def dist(a, b):
            return math.hypot(a[0] - b[0], a[1] - b[1])

        improved = True
        passes = 0
        while improved and passes < 25 and time.monotonic() < deadline:
            improved = False
            passes += 1

            for i in range(n - 1):
                if time.monotonic() >= deadline:
                    break
                prev_pt = origin if i == 0 else ord_ends[i - 1]
                for j in range(i + 1, n):
                    old_cost = dist(prev_pt, ord_starts[i])
                    if j + 1 < n:
                        old_cost += dist(ord_ends[j], ord_starts[j + 1])

                    new_cost = dist(prev_pt, ord_ends[j])
                    if j + 1 < n:
                        new_cost += dist(ord_starts[i], ord_starts[j + 1])

                    if new_cost + 1e-6 < old_cost:
                        sub_paths = ordered[i : j + 1][::-1]
                        sub_closed = ord_closed[i : j + 1][::-1]
                        new_sub = [
                            sp if is_cl else sp[::-1] for sp, is_cl in zip(sub_paths, sub_closed)
                        ]
                        ordered[i : j + 1] = new_sub
                        ord_closed[i : j + 1] = sub_closed
                        ord_starts[i : j + 1] = [p[0] for p in new_sub]
                        ord_ends[i : j + 1] = [p[-1] for p in new_sub]
                        swaps += 1
                        improved = True

            for i in range(n):
                if ord_closed[i]:
                    continue
                prev_pt = origin if i == 0 else ord_ends[i - 1]
                old_c = dist(prev_pt, ord_starts[i])
                new_c = dist(prev_pt, ord_ends[i])
                if i + 1 < n:
                    old_c += dist(ord_ends[i], ord_starts[i + 1])
                    new_c += dist(ord_starts[i], ord_starts[i + 1])
                if new_c + 1e-6 < old_c:
                    ordered[i] = ordered[i][::-1]
                    ord_starts[i], ord_ends[i] = ord_ends[i], ord_starts[i]
                    swaps += 1
                    improved = True

        pos = origin
        for idx, p in enumerate(ordered):
            if ord_closed[idx]:
                pts = p[:-1]
                k = min(
                    range(len(pts)),
                    key=lambda j: (pts[j][0] - pos[0]) ** 2 + (pts[j][1] - pos[1]) ** 2,
                )
                ordered[idx] = pts[k:] + pts[:k] + [pts[k]]
            pos = ordered[idx][-1]

    opt_travel = _travel_distance_px(ordered, origin)
    nn_saved_pct = ((nn_travel - opt_travel) / nn_travel * 100.0) if nn_travel > 1e-6 else 0.0
    raw_saved_pct = ((raw_travel - opt_travel) / raw_travel * 100.0) if raw_travel > 1e-6 else 0.0

    return ordered, {
        "raw_travel_px": raw_travel,
        "nn_travel_px": nn_travel,
        "opt_travel_px": opt_travel,
        "nn_vs_opt_saved_pct": max(0.0, nn_saved_pct),
        "raw_vs_opt_saved_pct": max(0.0, raw_saved_pct),
        "two_opt_swaps": swaps,
        "used_2opt": bool(use_2opt and n >= 3),
    }


def convert_point(point, size, width_mm, height_mm, margin_mm):
    h, w = size[:2]
    scale = min(
        (width_mm - 2 * margin_mm) / max(1, w - 1),
        (height_mm - 2 * margin_mm) / max(1, h - 1),
    )
    used_width, used_height = (w - 1) * scale, (h - 1) * scale
    x_offset = (width_mm - used_width) / 2.0
    y_offset = (height_mm - used_height) / 2.0
    x, y = point
    return x_offset + x * scale, y_offset + (h - 1 - y) * scale


def paths_to_mm_strokes(
    paths, image_shape, width_mm, height_mm, margin_mm, offset_x_mm=0.0, offset_y_mm=0.0
):
    """Convert pixel polylines to strictly validated physical mm strokes."""
    nums = (width_mm, height_mm, margin_mm, offset_x_mm, offset_y_mm)
    if not all(math.isfinite(float(v)) for v in nums):
        raise ValueError("Coordinates/settings must be finite numbers.")
    if margin_mm < 0 or width_mm <= 2 * margin_mm or height_mm <= 2 * margin_mm:
        raise ValueError("Margin must fit inside positive drawing width/height.")
    if offset_x_mm < 0 or offset_y_mm < 0:
        raise ValueError("Negative X/Y offsets are forbidden on this machine.")
    if width_mm <= 0 or height_mm <= 0:
        raise ValueError("Drawing width and height must be positive.")
    if (
        offset_x_mm + width_mm > MAX_X_MM + BOUND_EPS
        or offset_y_mm + height_mm > MAX_Y_MM + BOUND_EPS
    ):
        raise ValueError(
            f"Drawing rectangle is outside X=0..{MAX_X_MM:.0f}, "
            f"Y=0..{MAX_Y_MM:.0f} mm. Reduce size or placement offsets."
        )
    if not paths:
        raise ValueError("No drawing paths generated.")

    def point_mm(pixel):
        x, y = convert_point(pixel, image_shape, width_mm, height_mm, margin_mm)
        x += offset_x_mm
        y += offset_y_mm
        if (
            not math.isfinite(x)
            or not math.isfinite(y)
            or x < -BOUND_EPS
            or x > MAX_X_MM + BOUND_EPS
            or y < -BOUND_EPS
            or y > MAX_Y_MM + BOUND_EPS
        ):
            raise ValueError(f"Illegal destination X={x:.4f}, Y={y:.4f} mm")
        x = min(max(x, 0.0), MAX_X_MM)
        y = min(max(y, 0.0), MAX_Y_MM)
        return round(x, 3), round(y, 3)

    strokes = []
    for pixels in paths:
        if len(pixels) < 2:
            continue
        pts = []
        for pixel in pixels:
            coord = point_mm(pixel)
            if not pts or pts[-1] != coord:
                pts.append(coord)
        if len(pts) >= 2:
            strokes.append(pts)
    if not strokes:
        raise ValueError("No usable strokes after coordinate conversion.")
    return strokes


def format_duration(seconds):
    total = max(0, int(round(seconds)))
    mins, secs = divmod(total, 60)
    hrs, mins = divmod(mins, 60)
    if hrs > 0:
        return f"{hrs}h {mins}m {secs}s"
    if mins > 0:
        return f"{mins}m {secs}s"
    return f"{secs}s"


def estimate_job_metrics(
    paths,
    image_shape,
    width_mm,
    height_mm,
    margin_mm,
    feed_mm_min,
    offset_x_mm=0.0,
    offset_y_mm=0.0,
    opt_stats=None,
):
    """Compute physical mm distances, pen lifts, GRBL-capped duration, and bounds."""
    strokes = paths_to_mm_strokes(
        paths, image_shape, width_mm, height_mm, margin_mm, offset_x_mm, offset_y_mm
    )
    draw_mm = 0.0
    travel_mm = 0.0
    pos = (0.0, 0.0)
    opening_move_mm = math.hypot(strokes[0][0][0] - pos[0], strokes[0][0][1] - pos[1])
    min_x = min_y = float("inf")
    max_x = max_y = float("-inf")
    point_count = 0

    for pts in strokes:
        travel_mm += math.hypot(pts[0][0] - pos[0], pts[0][1] - pos[1])
        for i, (x, y) in enumerate(pts):
            point_count += 1
            if x < min_x:
                min_x = x
            if x > max_x:
                max_x = x
            if y < min_y:
                min_y = y
            if y > max_y:
                max_y = y
            if i > 0:
                draw_mm += math.hypot(x - pts[i - 1][0], y - pts[i - 1][1])
        pos = pts[-1]

    stroke_count = len(strokes)
    effective_feed = min(float(feed_mm_min), GRBL_AXIS_MAX_MM_MIN)
    draw_seconds = (draw_mm / effective_feed) * 60.0 if effective_feed > 0 else 0.0
    travel_seconds = (travel_mm / effective_feed) * 60.0 if effective_feed > 0 else 0.0
    servo_wait_seconds = (1 + 2 * stroke_count) * PEN_WAIT_SECONDS
    total_seconds = draw_seconds + travel_seconds + servo_wait_seconds

    h, w = image_shape[:2]
    mm_per_px = min(
        (width_mm - 2 * margin_mm) / max(1, w - 1),
        (height_mm - 2 * margin_mm) / max(1, h - 1),
    )

    nn_travel_mm = opt_saved_mm = None
    nn_vs_opt_pct = raw_vs_opt_pct = 0.0
    two_opt_swaps = 0
    if opt_stats:
        nn_travel_mm = round(opt_stats.get("nn_travel_px", 0.0) * mm_per_px, 1)
        opt_mm = round(opt_stats.get("opt_travel_px", 0.0) * mm_per_px, 1)
        opt_saved_mm = round(max(0.0, nn_travel_mm - opt_mm), 1)
        nn_vs_opt_pct = round(opt_stats.get("nn_vs_opt_saved_pct", 0.0), 1)
        raw_vs_opt_pct = round(opt_stats.get("raw_vs_opt_saved_pct", 0.0), 1)
        two_opt_swaps = int(opt_stats.get("two_opt_swaps", 0))

    return {
        "strokes": strokes,
        "stroke_count": stroke_count,
        "pen_lifts": stroke_count + 1,
        "point_count": point_count,
        "draw_distance_mm": round(draw_mm, 1),
        "travel_distance_mm": round(travel_mm, 1),
        "opening_move_mm": round(opening_move_mm, 1),
        "effective_feed_mm_min": effective_feed,
        "draw_seconds": round(draw_seconds, 1),
        "travel_seconds": round(travel_seconds, 1),
        "servo_wait_seconds": round(servo_wait_seconds, 1),
        "total_seconds": round(total_seconds, 1),
        "duration_label": format_duration(total_seconds),
        "bbox_mm": {
            "min_x": round(min_x, 2),
            "min_y": round(min_y, 2),
            "max_x": round(max_x, 2),
            "max_y": round(max_y, 2),
        },
        "nn_travel_mm": nn_travel_mm,
        "opt_saved_mm": opt_saved_mm,
        "nn_vs_opt_saved_pct": nn_vs_opt_pct,
        "raw_vs_opt_saved_pct": raw_vs_opt_pct,
        "two_opt_swaps": two_opt_swaps,
    }


def make_plan_preview(shape, paths):
    """Render blue ink strokes and orange dashed pen-up travel from bottom-left origin."""
    h, w = shape[:2]
    canvas = Image.new("RGB", (w, h), "white")
    pen = ImageDraw.Draw(canvas)
    last = (0, h - 1)
    for path in paths:
        start = path[0]
        dx, dy = start[0] - last[0], start[1] - last[1]
        length = math.hypot(dx, dy)
        if length > 0.5:
            pieces = max(1, int(length // 8))
            for i in range(0, pieces, 2):
                a = i / pieces
                b = min(i + 1, pieces) / pieces
                pen.line(
                    [(last[0] + a * dx, last[1] + a * dy), (last[0] + b * dx, last[1] + b * dy)],
                    fill=(239, 152, 43),
                    width=1,
                )
        pen.line(path, fill=(35, 96, 198), width=2)
        last = path[-1]
    return canvas


def format_gcode_num(value, decimals=3):
    """Strict fixed-point formatter; NEVER emits scientific notation (e.g. 1e-05)."""
    text = f"{float(value):.{decimals}f}"
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def validate_gcode_program(code, with_pen_control=True):
    """Unified allowlist validator shared by Save, UGS Handoff, Web Dashboard, and USB."""
    if with_pen_control:
        pattern = re.compile(
            r"^(?:G21|G90|G94|G4 P[0-9]+(?:\.[0-9]+)?|"
            r"G0 X[0-9]+(?:\.[0-9]+)? Y[0-9]+(?:\.[0-9]+)?|"
            r"G1 X[0-9]+(?:\.[0-9]+)? Y[0-9]+(?:\.[0-9]+)? F[0-9]+(?:\.[0-9]+)?|"
            rf"M3 S(?:{PEN_DOWN_S}|{PEN_UP_S}))$"
        )
    else:
        pattern = re.compile(
            r"^(?:G21|G90|G94|"
            r"G0 X[0-9]+(?:\.[0-9]+)? Y[0-9]+(?:\.[0-9]+)?|"
            r"G1 X[0-9]+(?:\.[0-9]+)? Y[0-9]+(?:\.[0-9]+)? F[0-9]+(?:\.[0-9]+)?)$"
        )

    coord_re = re.compile(r"X([0-9]+(?:\.[0-9]+)?) Y([0-9]+(?:\.[0-9]+)?)")
    for raw_line in code.splitlines():
        line = raw_line.strip()
        if not line or (line.startswith("(") and line.endswith(")")):
            continue
        if not pattern.fullmatch(line):
            raise ValueError(f"Blocked unexpected or unsafe G-code command: {line}")
        m = coord_re.search(line)
        if m:
            x_val, y_val = float(m.group(1)), float(m.group(2))
            if not (0.0 <= x_val <= MAX_X_MM and 0.0 <= y_val <= MAX_Y_MM):
                raise ValueError(f"Blocked out-of-bounds G-code coordinate: {line}")


def generate_gcode(
    paths,
    image_shape,
    width_mm,
    height_mm,
    margin_mm,
    feed_mm_min,
    offset_x_mm=0.0,
    offset_y_mm=0.0,
    with_pen_control=True,
):
    """Return validated, fixed-point absolute G-code strictly inside 0..230 x 0..190 mm."""
    if not math.isfinite(float(feed_mm_min)):
        raise ValueError("Feed rate must be a finite number.")
    if feed_mm_min < 1.0 or feed_mm_min > MAX_REQUESTED_FEED_MM_MIN:
        raise ValueError(
            f"Requested feed must be between 1 and {MAX_REQUESTED_FEED_MM_MIN:.0f} mm/min."
        )

    strokes = paths_to_mm_strokes(
        paths, image_shape, width_mm, height_mm, margin_mm, offset_x_mm, offset_y_mm
    )
    feed_str = format_gcode_num(feed_mm_min, 2)
    wait_str = format_gcode_num(PEN_WAIT_SECONDS, 2)

    lines = [
        "(CNC PLOTTER STUDIO FINAL - GENERATED OFFLINE)",
        f"(XY: X0..{MAX_X_MM:.0f} Y0..{MAX_Y_MM:.0f} MM; WORK ZERO 0,0 REQUIRED)",
        f"(REQUESTED F{feed_str}; GRBL $110/$111 AXIS CAP {GRBL_AXIS_MAX_MM_MIN:.0f}; NO AUTO HOMING)",
        "G21",
        "G90",
        "G94",
    ]
    if feed_mm_min > GRBL_AXIS_MAX_MM_MIN:
        lines.append(
            f"(NOTE F{feed_str} REQUESTED; GRBL CAPS MOTION AT {GRBL_AXIS_MAX_MM_MIN:.0f} MM/MIN)"
        )
    if with_pen_control:
        lines += [f"(PEN UP FIRST - SERVO {PEN_UP})", PEN_UP, f"G4 P{wait_str}"]
    else:
        lines.append("(PREVIEW ONLY - NO PEN COMMANDS - DO NOT RUN ON MACHINE)")

    for pts in strokes:
        x0, y0 = pts[0]
        lines.append(f"G0 X{x0:.3f} Y{y0:.3f}")
        if with_pen_control:
            lines += [PEN_DOWN, f"G4 P{wait_str}"]
        for x, y in pts[1:]:
            lines.append(f"G1 X{x:.3f} Y{y:.3f} F{feed_str}")
        if with_pen_control:
            lines += [PEN_UP, f"G4 P{wait_str}"]

    if with_pen_control:
        lines.append("(JOB COMPLETE - PEN UP; NO M5/M2)")

    code = "\n".join(lines) + "\n"
    validate_gcode_program(code, with_pen_control=with_pen_control)
    return code, len(strokes)


ROBOTIC_GLYPHS = {
    "A": [[(0, 12), (5, 0), (10, 12), (8, 7), (2, 7)]],
    "B": [
        [
            (0, 12),
            (0, 0),
            (7, 0),
            (10, 2),
            (10, 4),
            (7, 6),
            (0, 6),
            (7, 6),
            (10, 8),
            (10, 10),
            (7, 12),
            (0, 12),
        ]
    ],
    "C": [[(10, 1), (8, 0), (2, 0), (0, 2), (0, 10), (2, 12), (8, 12), (10, 11)]],
    "D": [[(0, 12), (0, 0), (6, 0), (10, 3), (10, 9), (6, 12), (0, 12)]],
    "E": [[(10, 0), (0, 0), (0, 6), (8, 6), (0, 6), (0, 12), (10, 12)]],
    "F": [[(0, 12), (0, 0), (10, 0), (0, 0), (0, 6), (8, 6)]],
    "G": [[(10, 2), (8, 0), (2, 0), (0, 2), (0, 10), (2, 12), (8, 12), (10, 10), (10, 7), (6, 7)]],
    "H": [[(0, 0), (0, 12), (0, 6), (10, 6), (10, 0), (10, 12)]],
    "I": [[(1, 0), (9, 0), (5, 0), (5, 12), (1, 12), (9, 12)]],
    "J": [[(0, 9), (2, 12), (7, 12), (10, 9), (10, 0)]],
    "K": [[(0, 0), (0, 12), (0, 6), (10, 0), (0, 6), (10, 12)]],
    "L": [[(0, 0), (0, 12), (10, 12)]],
    "M": [[(0, 12), (0, 0), (5, 6), (10, 0), (10, 12)]],
    "N": [[(0, 12), (0, 0), (10, 12), (10, 0)]],
    "O": [[(2, 0), (8, 0), (10, 2), (10, 10), (8, 12), (2, 12), (0, 10), (0, 2), (2, 0)]],
    "P": [[(0, 12), (0, 0), (7, 0), (10, 2), (10, 5), (7, 6), (0, 6)]],
    "Q": [
        [
            (8, 9),
            (8, 12),
            (2, 12),
            (0, 10),
            (0, 2),
            (2, 0),
            (8, 0),
            (10, 2),
            (10, 10),
            (8, 12),
            (8, 9),
            (11, 13),
        ]
    ],
    "R": [[(0, 12), (0, 0), (7, 0), (10, 2), (10, 5), (7, 6), (0, 6), (6, 6), (10, 12)]],
    "S": [
        [
            (10, 1),
            (7, 0),
            (2, 0),
            (0, 2),
            (0, 4),
            (2, 6),
            (8, 6),
            (10, 8),
            (10, 10),
            (8, 12),
            (2, 12),
            (0, 11),
        ]
    ],
    "T": [[(0, 0), (10, 0), (5, 0), (5, 12)]],
    "U": [[(0, 0), (0, 10), (2, 12), (8, 12), (10, 10), (10, 0)]],
    "V": [[(0, 0), (5, 12), (10, 0)]],
    "W": [[(0, 0), (2, 12), (5, 6), (8, 12), (10, 0)]],
    "X": [[(0, 0), (10, 12), (5, 6), (10, 0), (0, 12)]],
    "Y": [[(0, 0), (5, 6), (10, 0), (5, 6), (5, 12)]],
    "Z": [[(0, 0), (10, 0), (0, 12), (10, 12)]],
    "0": [[(2, 0), (8, 0), (10, 2), (10, 10), (8, 12), (2, 12), (0, 10), (0, 2), (2, 0), (8, 12)]],
    "1": [[(2, 3), (5, 0), (5, 12), (1, 12), (9, 12)]],
    "2": [[(0, 2), (2, 0), (8, 0), (10, 2), (10, 4), (0, 12), (10, 12)]],
    "3": [
        [
            (0, 1),
            (2, 0),
            (8, 0),
            (10, 2),
            (10, 4),
            (6, 6),
            (10, 8),
            (10, 10),
            (8, 12),
            (2, 12),
            (0, 11),
        ]
    ],
    "4": [[(8, 12), (8, 0), (0, 8), (10, 8)]],
    "5": [[(10, 0), (0, 0), (0, 6), (8, 6), (10, 8), (10, 10), (8, 12), (2, 12), (0, 11)]],
    "6": [[(9, 0), (2, 0), (0, 4), (0, 10), (2, 12), (8, 12), (10, 10), (10, 8), (8, 6), (0, 6)]],
    "7": [[(0, 0), (10, 0), (3, 12)]],
    "8": [
        [
            (5, 6),
            (2, 6),
            (0, 4),
            (0, 2),
            (2, 0),
            (8, 0),
            (10, 2),
            (10, 4),
            (8, 6),
            (2, 6),
            (0, 8),
            (0, 10),
            (2, 12),
            (8, 12),
            (10, 10),
            (10, 8),
            (8, 6),
            (5, 6),
        ]
    ],
    "9": [[(10, 6), (2, 6), (0, 4), (0, 2), (2, 0), (8, 0), (10, 2), (10, 8), (8, 12), (1, 12)]],
    ".": [[(5, 11), (5, 12)]],
    ",": [[(6, 10), (5, 12), (4, 14)]],
    "-": [[(1, 6), (9, 6)]],
    "_": [[(0, 13), (10, 13)]],
    "+": [[(0, 6), (10, 6), (5, 6), (5, 1), (5, 11)]],
    "=": [[(0, 4), (10, 4)], [(0, 8), (10, 8)]],
    "/": [[(0, 12), (10, 0)]],
    "\\": [[(0, 0), (10, 12)]],
    "|": [[(5, 0), (5, 12)]],
    "(": [[(8, 0), (4, 3), (4, 9), (8, 12)]],
    ")": [[(2, 0), (6, 3), (6, 9), (2, 12)]],
    "[": [[(8, 0), (3, 0), (3, 12), (8, 12)]],
    "]": [[(2, 0), (7, 0), (7, 12), (2, 12)]],
    ":": [[(5, 3), (5, 4)], [(5, 10), (5, 11)]],
    ";": [[(5, 3), (5, 4)], [(6, 10), (4, 14)]],
    "!": [[(5, 0), (5, 8)], [(5, 11), (5, 12)]],
    "?": [[(0, 2), (2, 0), (8, 0), (10, 2), (10, 4), (5, 7), (5, 9)], [(5, 11), (5, 12)]],
    "'": [[(6, 0), (5, 3)]],
    '"': [[(3, 0), (3, 3)], [(7, 0), (7, 3)]],
    "*": [[(5, 0), (5, 10), (5, 5), (0, 2), (10, 8), (5, 5), (10, 2), (0, 8)]],
    "#": [[(3, 0), (3, 12)], [(7, 0), (7, 12)], [(0, 4), (10, 4)], [(0, 8), (10, 8)]],
    "%": [
        [(0, 12), (10, 0)],
        [(1, 1), (4, 1), (4, 4), (1, 4), (1, 1)],
        [(6, 8), (9, 8), (9, 11), (6, 11), (6, 8)],
    ],
    "&": [
        [
            (10, 12),
            (2, 4),
            (2, 2),
            (4, 0),
            (7, 0),
            (8, 2),
            (6, 5),
            (2, 7),
            (0, 10),
            (2, 12),
            (7, 12),
            (10, 9),
        ]
    ],
    "@": [
        [
            (9, 9),
            (9, 4),
            (7, 2),
            (3, 2),
            (1, 4),
            (1, 9),
            (3, 11),
            (8, 11),
            (10, 9),
            (10, 2),
            (7, 0),
            (3, 0),
            (0, 3),
            (0, 9),
            (3, 12),
            (10, 12),
        ]
    ],
    "<": [[(10, 0), (0, 6), (10, 12)]],
    ">": [[(0, 0), (10, 6), (0, 12)]],
    "^": [[(0, 6), (5, 0), (10, 6)]],
    "~": [[(0, 8), (3, 5), (7, 9), (10, 6)]],
    "{": [[(8, 0), (5, 2), (5, 5), (2, 6), (5, 7), (5, 10), (8, 12)]],
    "}": [[(2, 0), (5, 2), (5, 5), (8, 6), (5, 7), (5, 10), (2, 12)]],
    "$": [[(10, 1), (2, 0), (0, 2), (0, 4), (10, 8), (10, 10), (8, 12), (0, 11), (5, 11), (5, 0)]],
}

ROBOTIC_UNITS_PER_PIXEL = 4
ROBOTIC_LETTER_ADVANCE = 14
ROBOTIC_SPACE_ADVANCE = 8
ROBOTIC_LINE_ADVANCE = 22
ROBOTIC_MAX_LINE_UNITS = 240


def robotic_text_to_paths(text):
    if not text.strip():
        raise ValueError("Text is empty. Please type text or open a TXT file.")
    text = text.replace("\r\n", "\n").replace("\r", "\n").expandtabs(4)
    if len(text) > 500:
        raise ValueError("Text is too long for one CNC page (500 characters).")
    text = text.upper()
    unsupported = sorted({ch for ch in text if ch not in ROBOTIC_GLYPHS and ch not in " \n"})
    if unsupported:
        raise ValueError(
            "Unsupported character(s): "
            + repr("".join(unsupported))
            + ". Please use English/Roman Urdu ASCII text or image mode."
        )

    def advance(ch):
        return ROBOTIC_SPACE_ADVANCE if ch == " " else ROBOTIC_LETTER_ADVANCE

    def line_width(line):
        return sum(advance(ch) for ch in line.rstrip())

    lines = []
    for paragraph in text.split("\n"):
        if not paragraph.strip():
            lines.append("")
            continue
        current = ""
        for word in paragraph.split():
            candidate = (current + " " + word) if current else word
            if line_width(candidate) <= ROBOTIC_MAX_LINE_UNITS:
                current = candidate
                continue
            if current:
                lines.append(current)
                current = ""
            for ch in word:
                if current and line_width(current + ch) > ROBOTIC_MAX_LINE_UNITS:
                    lines.append(current)
                    current = ""
                current += ch
        lines.append(current)

    if len(lines) > 16:
        raise ValueError(f"Text needs {len(lines)} rows. Split it into smaller pages (max 16).")

    scale = ROBOTIC_UNITS_PER_PIXEL
    pad = 4 * scale
    width_px = max(100, int(max(line_width(line) for line in lines) * scale + 2 * pad))
    height_px = int((len(lines) - 1) * ROBOTIC_LINE_ADVANCE * scale + 16 * scale + 2 * pad)
    paths = []
    letter_count = 0
    for line_index, line in enumerate(lines):
        cursor_x = pad
        cursor_y = pad + line_index * ROBOTIC_LINE_ADVANCE * scale
        for ch in line:
            if ch == " ":
                cursor_x += ROBOTIC_SPACE_ADVANCE * scale
                continue
            for stroke in ROBOTIC_GLYPHS[ch]:
                points = [(cursor_x + x * scale, cursor_y + y * scale) for x, y in stroke]
                if len(points) >= 2:
                    paths.append(points)
            letter_count += 1
            cursor_x += ROBOTIC_LETTER_ADVANCE * scale
    if not paths:
        raise ValueError("No drawable characters found.")

    canvas = np.full((height_px, width_px, 3), 255, dtype=np.uint8)
    for polyline in paths:
        pts = np.rint(np.array(polyline, dtype=np.float32)).astype(np.int32)
        cv2.polylines(canvas, [pts], False, (0, 0, 0), 2, lineType=cv2.LINE_AA)
    return canvas, paths, letter_count, len(lines)


HANDWRITING_GLYPHS = {
    "a": (
        9,
        [[(8, 6), (5, 5), (2, 6), (1, 9), (2, 11), (5, 12), (8, 10), (8, 5), (8, 12), (9, 12)]],
    ),
    "b": (
        9,
        [[(2, 0), (2, 12), (2, 8), (4, 5), (7, 5), (9, 7), (9, 10), (7, 12), (4, 12), (2, 10)]],
    ),
    "c": (8, [[(8, 6), (6, 5), (3, 5), (1, 7), (1, 10), (3, 12), (6, 12), (8, 11)]]),
    "d": (
        9,
        [[(8, 6), (5, 5), (2, 6), (1, 9), (2, 11), (5, 12), (8, 10), (8, 0), (8, 12), (9, 12)]],
    ),
    "e": (
        8,
        [[(1, 8), (8, 8), (8, 6), (6, 5), (3, 5), (1, 7), (1, 10), (3, 12), (7, 12), (8, 11)]],
    ),
    "f": (7, [[(7, 1), (5, 0), (3, 1), (3, 12)], [(1, 6), (6, 6)]]),
    "g": (
        9,
        [
            [
                (8, 6),
                (5, 5),
                (2, 6),
                (1, 9),
                (2, 11),
                (5, 12),
                (8, 10),
                (8, 5),
                (8, 14),
                (6, 16),
                (3, 16),
                (1, 15),
            ]
        ],
    ),
    "h": (9, [[(2, 0), (2, 12), (2, 8), (4, 5), (7, 5), (8, 7), (8, 12)]]),
    "i": (4, [[(2, 5), (2, 12)], [(2, 2), (2, 2.8)]]),
    "j": (5, [[(3, 5), (3, 14), (2, 16), (0, 15)], [(3, 2), (3, 2.8)]]),
    "k": (8, [[(2, 0), (2, 12)], [(7, 5), (2, 9), (7, 12)]]),
    "l": (4, [[(2, 0), (2, 11), (3, 12)]]),
    "m": (
        12,
        [[(1, 5), (1, 12), (1, 7), (3, 5), (5, 6), (6, 12), (6, 7), (8, 5), (10, 6), (11, 12)]],
    ),
    "n": (9, [[(2, 5), (2, 12), (2, 7), (4, 5), (7, 5), (8, 7), (8, 12)]]),
    "o": (9, [[(5, 5), (2, 6), (1, 9), (2, 11), (5, 12), (8, 11), (9, 9), (8, 6), (5, 5)]]),
    "p": (
        9,
        [[(2, 5), (2, 16), (2, 8), (4, 5), (7, 5), (9, 7), (9, 10), (7, 12), (4, 12), (2, 10)]],
    ),
    "q": (
        9,
        [[(8, 6), (5, 5), (2, 6), (1, 9), (2, 11), (5, 12), (8, 10), (8, 5), (8, 16), (10, 14)]],
    ),
    "r": (7, [[(2, 5), (2, 12), (2, 8), (4, 5), (6, 5), (7, 6)]]),
    "s": (
        8,
        [[(7, 6), (5, 5), (2, 5), (1, 7), (3, 8), (6, 9), (7, 11), (5, 12), (2, 12), (1, 11)]],
    ),
    "t": (6, [[(3, 1), (3, 11), (4, 12), (5, 11)], [(1, 5), (5, 5)]]),
    "u": (9, [[(2, 5), (2, 10), (3, 12), (6, 12), (8, 10), (8, 5), (8, 12)]]),
    "v": (8, [[(1, 5), (4, 12), (7, 5)]]),
    "w": (11, [[(1, 5), (3, 12), (5, 7), (7, 12), (10, 5)]]),
    "x": (8, [[(1, 5), (7, 12)], [(7, 5), (1, 12)]]),
    "y": (9, [[(1, 5), (4, 12)], [(8, 5), (4, 13), (2, 16), (0, 15)]]),
    "z": (8, [[(1, 5), (7, 5), (1, 12), (7, 12)]]),
    "A": (10, [[(1, 12), (5, 0), (9, 12)], [(2, 8), (8, 8)]]),
    "B": (
        10,
        [[(2, 12), (2, 0), (7, 0), (9, 2), (8, 5), (3, 6), (8, 7), (9, 10), (7, 12), (2, 12)]],
    ),
    "C": (10, [[(9, 2), (7, 0), (3, 0), (1, 3), (1, 9), (3, 12), (7, 12), (9, 10)]]),
    "D": (10, [[(2, 12), (2, 0), (6, 0), (9, 3), (9, 9), (6, 12), (2, 12)]]),
    "E": (9, [[(8, 0), (2, 0), (2, 12), (8, 12)], [(2, 6), (7, 6)]]),
    "F": (9, [[(8, 0), (2, 0), (2, 12)], [(2, 6), (7, 6)]]),
    "G": (10, [[(9, 2), (7, 0), (3, 0), (1, 3), (1, 9), (3, 12), (7, 12), (9, 9), (9, 6), (5, 6)]]),
    "H": (10, [[(2, 0), (2, 12)], [(8, 0), (8, 12)], [(2, 6), (8, 6)]]),
    "I": (6, [[(3, 0), (3, 12)], [(1, 0), (5, 0)], [(1, 12), (5, 12)]]),
    "J": (8, [[(6, 0), (6, 10), (4, 12), (2, 12), (1, 10)]]),
    "K": (10, [[(2, 0), (2, 12)], [(8, 0), (2, 7), (9, 12)]]),
    "L": (9, [[(2, 0), (2, 12), (8, 12)]]),
    "M": (11, [[(1, 12), (2, 0), (5.5, 7), (9, 0), (10, 12)]]),
    "N": (10, [[(2, 12), (2, 0), (8, 12), (8, 0)]]),
    "O": (10, [[(5, 0), (2, 2), (1, 6), (2, 10), (5, 12), (8, 10), (9, 6), (8, 2), (5, 0)]]),
    "P": (9, [[(2, 12), (2, 0), (7, 0), (9, 2), (9, 4), (7, 6), (2, 6)]]),
    "Q": (
        10,
        [
            [(5, 0), (2, 2), (1, 6), (2, 10), (5, 12), (8, 10), (9, 6), (8, 2), (5, 0)],
            [(6, 9), (10, 13)],
        ],
    ),
    "R": (10, [[(2, 12), (2, 0), (7, 0), (9, 2), (9, 4), (7, 6), (2, 6), (6, 6), (9, 12)]]),
    "S": (
        9,
        [[(8, 2), (6, 0), (3, 0), (1, 2), (2, 5), (7, 7), (8, 10), (6, 12), (3, 12), (1, 10)]],
    ),
    "T": (9, [[(1, 0), (8, 0)], [(4.5, 0), (4.5, 12)]]),
    "U": (10, [[(2, 0), (2, 9), (4, 12), (6, 12), (8, 9), (8, 0)]]),
    "V": (10, [[(1, 0), (5, 12), (9, 0)]]),
    "W": (12, [[(1, 0), (3, 12), (6, 5), (9, 12), (11, 0)]]),
    "X": (10, [[(1, 0), (9, 12)], [(9, 0), (1, 12)]]),
    "Y": (10, [[(1, 0), (5, 6), (9, 0)], [(5, 6), (5, 12)]]),
    "Z": (9, [[(1, 0), (8, 0), (1, 12), (8, 12)]]),
    "0": (9, [[(5, 0), (2, 2), (1, 6), (2, 10), (5, 12), (8, 10), (9, 6), (8, 2), (5, 0)]]),
    "1": (7, [[(2, 3), (4, 0), (4, 12)], [(2, 12), (6, 12)]]),
    "2": (9, [[(1, 3), (3, 0), (7, 0), (8, 3), (7, 6), (1, 12), (8, 12)]]),
    "3": (
        9,
        [
            [
                (1, 2),
                (3, 0),
                (7, 0),
                (8, 2),
                (7, 5),
                (4, 6),
                (7, 7),
                (8, 10),
                (6, 12),
                (3, 12),
                (1, 10),
            ]
        ],
    ),
    "4": (9, [[(7, 12), (7, 0), (1, 8), (9, 8)]]),
    "5": (9, [[(8, 0), (2, 0), (2, 5), (6, 5), (8, 7), (8, 10), (6, 12), (2, 12), (1, 10)]]),
    "6": (9, [[(7, 0), (4, 0), (2, 3), (1, 8), (2, 11), (5, 12), (8, 10), (8, 7), (5, 6), (2, 7)]]),
    "7": (9, [[(1, 0), (8, 0), (3, 12)]]),
    "8": (
        9,
        [
            [
                (5, 6),
                (2, 5),
                (1, 2),
                (3, 0),
                (7, 0),
                (8, 2),
                (7, 5),
                (5, 6),
                (2, 7),
                (1, 10),
                (3, 12),
                (7, 12),
                (8, 10),
                (7, 7),
                (5, 6),
            ]
        ],
    ),
    "9": (9, [[(8, 5), (5, 6), (2, 5), (1, 3), (2, 0), (5, 0), (8, 2), (8, 8), (6, 12), (2, 12)]]),
    ".": (4, [[(2, 11), (2, 12)]]),
    ",": (4, [[(2, 11), (2, 13), (1, 14)]]),
    "-": (7, [[(1, 7), (6, 7)]]),
    "_": (8, [[(0, 13), (8, 13)]]),
    "+": (8, [[(1, 7), (7, 7)], [(4, 4), (4, 10)]]),
    "=": (8, [[(1, 5), (7, 5)], [(1, 9), (7, 9)]]),
    "/": (7, [[(1, 12), (6, 0)]]),
    "\\": (7, [[(1, 0), (6, 12)]]),
    "|": (5, [[(2.5, 0), (2.5, 12)]]),
    "(": (5, [[(4, 0), (2, 3), (2, 9), (4, 12)]]),
    ")": (5, [[(1, 0), (3, 3), (3, 9), (1, 12)]]),
    "[": (6, [[(5, 0), (2, 0), (2, 12), (5, 12)]]),
    "]": (6, [[(1, 0), (4, 0), (4, 12), (1, 12)]]),
    "{": (7, [[(5, 0), (3, 2), (3, 5), (1, 6), (3, 7), (3, 10), (5, 12)]]),
    "}": (7, [[(2, 0), (4, 2), (4, 5), (6, 6), (4, 7), (4, 10), (2, 12)]]),
    "<": (8, [[(7, 2), (1, 6), (7, 10)]]),
    ">": (8, [[(1, 2), (7, 6), (1, 10)]]),
    "^": (8, [[(1, 5), (4, 1), (7, 5)]]),
    "~": (9, [[(1, 7), (3, 5), (6, 8), (8, 6)]]),
    "$": (
        9,
        [
            [(8, 2), (6, 0), (3, 0), (1, 2), (2, 5), (7, 7), (8, 10), (6, 12), (3, 12), (1, 10)],
            [(4.5, -1), (4.5, 13)],
        ],
    ),
    ":": (4, [[(2, 5), (2, 6)], [(2, 11), (2, 12)]]),
    ";": (4, [[(2, 5), (2, 6)], [(2, 11), (2, 13), (1, 14)]]),
    "!": (4, [[(2, 0), (2, 8)], [(2, 11), (2, 12)]]),
    "?": (8, [[(1, 2), (3, 0), (6, 0), (7, 2), (6, 5), (4, 7), (4, 9)], [(4, 11), (4, 12)]]),
    "'": (4, [[(2, 0), (1.5, 3)]]),
    '"': (6, [[(1.5, 0), (1.2, 3)], [(4, 0), (3.7, 3)]]),
    "*": (8, [[(4, 2), (4, 8)], [(1, 3.5), (7, 6.5)], [(7, 3.5), (1, 6.5)]]),
    "#": (9, [[(3, 1), (2, 11)], [(7, 1), (6, 11)], [(1, 4), (8, 4)], [(1, 8), (8, 8)]]),
    "%": (
        10,
        [
            [(1, 12), (9, 0)],
            [(2, 2), (3, 1), (4, 2), (3, 3), (2, 2)],
            [(6, 10), (7, 9), (8, 10), (7, 11), (6, 10)],
        ],
    ),
    "&": (
        10,
        [[(9, 12), (2, 4), (2, 1), (4, 0), (6, 1), (5, 4), (1, 8), (2, 11), (5, 12), (9, 9)]],
    ),
    "@": (
        11,
        [
            [
                (8, 8),
                (7, 5),
                (5, 4),
                (3, 5),
                (3, 8),
                (5, 9),
                (8, 8),
                (9, 4),
                (6, 1),
                (2, 2),
                (1, 6),
                (2, 11),
                (6, 12),
                (10, 10),
            ]
        ],
    ),
}

HANDWRITING_UNITS_PER_PIXEL = 4
HANDWRITING_SPACE_ADVANCE = 6
HANDWRITING_LINE_ADVANCE = 22
HANDWRITING_MAX_LINE_UNITS = 240


def smooth_polyline(points, iterations=2):
    """Chaikin corner-cutting to round sharp glyph corners into smooth curves."""
    if len(points) < 3:
        return list(points)
    closed = points[0] == points[-1]
    pts = list(points[:-1]) if closed else list(points)
    for _ in range(iterations):
        if len(pts) < 3:
            break
        new_pts = [] if closed else [pts[0]]
        limit = len(pts) if closed else len(pts) - 1
        for i in range(limit):
            p0 = pts[i]
            p1 = pts[(i + 1) % len(pts)]
            q = (0.75 * p0[0] + 0.25 * p1[0], 0.75 * p0[1] + 0.25 * p1[1])
            r = (0.25 * p0[0] + 0.75 * p1[0], 0.25 * p0[1] + 0.75 * p1[1])
            new_pts.extend([q, r])
        if not closed:
            new_pts.append(pts[-1])
        pts = new_pts
    if closed and pts:
        pts.append(pts[0])
    return pts


def handwriting_text_to_paths(text, add_variation=True, seed=None):
    """Convert text into smooth handwriting strokes with optional human variation."""
    if not text.strip():
        raise ValueError("Text is empty. Please type text or open a TXT file.")
    text = text.replace("\r\n", "\n").replace("\r", "\n").expandtabs(4)
    if len(text) > 500:
        raise ValueError("Text is too long for one CNC page (500 characters).")
    unsupported = sorted({ch for ch in text if ch not in HANDWRITING_GLYPHS and ch not in " \n"})
    if unsupported:
        raise ValueError(
            "Unsupported character(s) for handwriting: "
            + repr("".join(unsupported))
            + ". Please use standard English ASCII characters."
        )

    def advance(ch):
        return HANDWRITING_SPACE_ADVANCE if ch == " " else HANDWRITING_GLYPHS[ch][0] + 1.5

    def line_width(line):
        return sum(advance(ch) for ch in line.rstrip())

    lines = []
    for paragraph in text.split("\n"):
        if not paragraph.strip():
            lines.append("")
            continue
        current = ""
        for word in paragraph.split():
            candidate = (current + " " + word) if current else word
            if line_width(candidate) <= HANDWRITING_MAX_LINE_UNITS:
                current = candidate
                continue
            if current:
                lines.append(current)
                current = ""
            for ch in word:
                if current and line_width(current + ch) > HANDWRITING_MAX_LINE_UNITS:
                    lines.append(current)
                    current = ""
                current += ch
        lines.append(current)

    if len(lines) > 16:
        raise ValueError(f"Text needs {len(lines)} rows. Split it into smaller pages (max 16).")

    rng = random.Random(seed)
    scale = HANDWRITING_UNITS_PER_PIXEL
    pad = 5 * scale
    max_w = max((line_width(line) for line in lines), default=20)
    width_px = max(120, int((max_w + 6) * scale + 2 * pad))
    height_px = int((len(lines) - 1) * HANDWRITING_LINE_ADVANCE * scale + 18 * scale + 2 * pad)

    paths = []
    letter_count = 0
    slant = 0.11 if add_variation else 0.0

    for line_index, line in enumerate(lines):
        cursor_x = float(pad)
        base_y = float(pad + line_index * HANDWRITING_LINE_ADVANCE * scale)
        for ch in line:
            if ch == " ":
                space_jit = rng.uniform(-0.6, 0.8) if add_variation else 0.0
                cursor_x += (HANDWRITING_SPACE_ADVANCE + space_jit) * scale
                continue
            adv, strokes = HANDWRITING_GLYPHS[ch]
            y_jit = rng.uniform(-0.45, 0.45) * scale if add_variation else 0.0
            s_jit = rng.uniform(0.95, 1.05) if add_variation else 1.0
            for stroke in strokes:
                raw_pts = []
                for x, y in stroke:
                    sx = x * s_jit + slant * (12.0 - y)
                    sy = y * s_jit
                    px = max(1.0, min(float(width_px - 2), cursor_x + sx * scale))
                    py = max(1.0, min(float(height_px - 2), base_y + sy * scale + y_jit))
                    raw_pts.append((px, py))
                smooth_pts = smooth_polyline(raw_pts, iterations=2)
                if len(smooth_pts) >= 2:
                    paths.append(smooth_pts)
            letter_count += 1
            gap_jit = rng.uniform(-0.35, 0.45) if add_variation else 0.0
            cursor_x += (adv + 1.5 + gap_jit) * scale

    if not paths:
        raise ValueError("No drawable characters found.")

    canvas = np.full((height_px, width_px, 3), 255, dtype=np.uint8)
    for polyline in paths:
        pts = np.rint(np.array(polyline, dtype=np.float32)).astype(np.int32)
        cv2.polylines(canvas, [pts], False, (0, 0, 0), 2, lineType=cv2.LINE_AA)
    return canvas, paths, letter_count, len(lines)


def process_image_to_paths(
    image,
    requested_mode="auto",
    edge=100,
    min_stroke=12,
    epsilon=1.0,
    remove_stripes=True,
    use_2opt=True,
):
    detected_mode, confidence, reason = detect_image_mode(image)
    mode = detected_mode if requested_mode == "auto" else requested_mode

    striped_input = False
    if mode == "color":
        binary = colored_logo_edges(image, edge)
    elif mode == "drawing":
        gray = enhance_contrast_gray(image)
        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    elif mode == "photo":
        striped_input = source_has_horizontal_scanlines(image)
        do_stripe_cleanup = bool(remove_stripes and striped_input)
        binary = photo_edges_enhanced(image, edge, do_stripe_cleanup)
    elif mode == "hatch":
        ordered, opt_stats = photo_hatch_shading_paths(image, sensitivity=edge, use_2opt=use_2opt)
        return {
            "paths": ordered,
            "opt_stats": opt_stats,
            "effective_mode": "hatch",
            "detected_mode": detected_mode,
            "confidence": confidence,
            "reason": reason,
            "striped_input": False,
        }
    else:
        raise ValueError(f"Unknown image mode: {mode}")

    skeleton = thin_lines(binary)
    strokes = trace_strokes(skeleton, min_stroke, epsilon)
    if mode == "photo" and remove_stripes and striped_input:
        img_h, img_w = image.shape[:2]
        strokes = [p for p in strokes if not is_long_horizontal_stripe(p, img_w, img_h)]
    if not strokes:
        raise ValueError("No strokes found. Adjust edge threshold or minimum stroke length.")

    ordered, opt_stats = optimize_paths(strokes, image_height=image.shape[0], use_2opt=use_2opt)
    return {
        "paths": ordered,
        "opt_stats": opt_stats,
        "effective_mode": mode,
        "detected_mode": detected_mode,
        "confidence": confidence,
        "reason": reason,
        "striped_input": striped_input,
    }


def save_to_ugs_handoff(code, source_name="drawing"):
    validate_gcode_program(code, with_pen_control=True)
    UGS_HANDOFF_DIR.mkdir(parents=True, exist_ok=True)
    safe_name = re.sub(r"[^a-zA-Z0-9_-]", "_", source_name)[:36] or "drawing"
    filename = f"{safe_name}_{datetime.now():%Y%m%d_%H%M%S_%f}_plot.gcode"
    path = UGS_HANDOFF_DIR / filename
    path.write_text(code, encoding="ascii")
    return path


def _render_vector_canvas(paths, width_px, height_px, stroke_colors=None):
    """Render vector polylines onto a clean white BGR canvas for GUI preview."""
    canvas = np.full((int(height_px), int(width_px), 3), 255, dtype=np.uint8)
    for idx, poly in enumerate(paths):
        if len(poly) < 2:
            continue
        pts = np.rint(np.array(poly, dtype=np.float32)).astype(np.int32)
        color = stroke_colors[idx] if (stroke_colors and idx < len(stroke_colors)) else (0, 0, 0)
        cv2.polylines(canvas, [pts], False, color, 2, lineType=cv2.LINE_AA)
    return canvas


def generate_calibration_pattern_paths():
    """Generate 50x50 mm square + 70.71 mm diagonals + circle + 'F  A' lift test.

    On a 500 x 300 reference canvas, exporting with width=100 mm, height=60 mm,
    margin=5 mm scales 10 px = 2 mm, making the 250 x 250 px square exactly
    50.0 x 50.0 mm with 70.71 mm diagonals.
    """
    w, h = 500, 300

    x0, y0, side = 20.0, 25.0, 249.5
    paths = [
        [(x0, y0), (x0 + side, y0), (x0 + side, y0 + side), (x0, y0 + side), (x0, y0)],
        [(x0, y0), (x0 + side, y0 + side)],
        [(x0 + side, y0), (x0, y0 + side)],
    ]

    cx, cy, r = x0 + side / 2.0, y0 + side / 2.0, 95.0
    segs = 64
    circ = [
        (cx + r * math.cos(2 * math.pi * k / segs), cy + r * math.sin(2 * math.pi * k / segs))
        for k in range(segs)
    ]
    circ.append(circ[0])
    paths.append(circ)

    _, fa_paths, _, _ = robotic_text_to_paths("F   A")
    for p in fa_paths:
        paths.append([(305.0 + pt[0] * 0.72, 105.0 + pt[1] * 0.95) for pt in p])

    canvas = _render_vector_canvas(paths, w, h)
    info = {
        "recommended_width_mm": 110.0,
        "recommended_height_mm": 70.0,
        "recommended_margin_mm": 5.0,
        "square_mm": 50.0,
        "diagonal_mm": round(50.0 * math.sqrt(2.0), 2),
        "stroke_count": len(paths),
    }
    return canvas, paths, info


def generate_maze_and_astar_paths(rows=8, cols=10, seed=None, layer="both"):
    """Generate a solvable maze (DFS) and solve it offline with A* Search.

    layer: 'walls' (blue pen), 'solution' (optional red pen swap), or 'both'.
    """
    rows = max(4, min(20, int(rows)))
    cols = max(4, min(24, int(cols)))
    rng = random.Random(seed)

    visited = [[False] * cols for _ in range(rows)]
    walls = {
        (r, c): {"N": True, "S": True, "E": True, "W": True}
        for r in range(rows)
        for c in range(cols)
    }
    stack = [(0, 0)]
    visited[0][0] = True
    while stack:
        r, c = stack[-1]
        nbrs = []
        for dr, dc, w1, w2 in [
            (-1, 0, "N", "S"),
            (1, 0, "S", "N"),
            (0, 1, "E", "W"),
            (0, -1, "W", "E"),
        ]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and not visited[nr][nc]:
                nbrs.append((nr, nc, w1, w2))
        if nbrs:
            nr, nc, w1, w2 = rng.choice(nbrs)
            walls[(r, c)][w1] = False
            walls[(nr, nc)][w2] = False
            visited[nr][nc] = True
            stack.append((nr, nc))
        else:
            stack.pop()

    walls[(0, 0)]["W"] = False
    walls[(rows - 1, cols - 1)]["E"] = False

    start, goal = (0, 0), (rows - 1, cols - 1)
    pq = [(0, 0, start)]
    came = {start: None}
    gscore = {start: 0}
    explored = 0
    while pq:
        _, g, cur = heapq.heappop(pq)
        explored += 1
        if cur == goal:
            break
        r, c = cur
        for dr, dc, w in [(-1, 0, "N"), (1, 0, "S"), (0, 1, "E"), (0, -1, "W")]:
            if not walls[(r, c)][w]:
                nxt = (r + dr, c + dc)
                if 0 <= nxt[0] < rows and 0 <= nxt[1] < cols:
                    ng = g + 1
                    if ng < gscore.get(nxt, 10**9):
                        gscore[nxt] = ng
                        came[nxt] = cur
                        h_est = abs(goal[0] - nxt[0]) + abs(goal[1] - nxt[1])
                        heapq.heappush(pq, (ng + h_est, ng, nxt))

    sol_cells = []
    cur = goal
    while cur is not None:
        sol_cells.append(cur)
        cur = came[cur]
    sol_cells.reverse()

    cell = 40.0
    pad = 24.0
    w_px = int(cols * cell + 2 * pad)
    h_px = int(rows * cell + 2 * pad)
    wall_paths = []

    for r in range(rows + 1):
        seg_start = None
        for c in range(cols):
            has_wall = walls[(0, c)]["N"] if r == 0 else walls[(r - 1, c)]["S"]
            if has_wall and seg_start is None:
                seg_start = c
            elif not has_wall and seg_start is not None:
                wall_paths.append(
                    [(pad + seg_start * cell, pad + r * cell), (pad + c * cell, pad + r * cell)]
                )
                seg_start = None
        if seg_start is not None:
            wall_paths.append(
                [(pad + seg_start * cell, pad + r * cell), (pad + cols * cell, pad + r * cell)]
            )

    for c in range(cols + 1):
        seg_start = None
        for r in range(rows):
            has_wall = walls[(r, 0)]["W"] if c == 0 else walls[(r, c - 1)]["E"]
            if has_wall and seg_start is None:
                seg_start = r
            elif not has_wall and seg_start is not None:
                wall_paths.append(
                    [(pad + c * cell, pad + seg_start * cell), (pad + c * cell, pad + r * cell)]
                )
                seg_start = None
        if seg_start is not None:
            wall_paths.append(
                [(pad + c * cell, pad + seg_start * cell), (pad + c * cell, pad + rows * cell)]
            )

    wall_paths, opt_stats = optimize_paths(wall_paths, image_height=h_px, use_2opt=True)

    sol_pts = [(pad - cell * 0.3, pad + cell * 0.5)]
    sol_pts.extend((pad + (c + 0.5) * cell, pad + (r + 0.5) * cell) for r, c in sol_cells)
    sol_pts.append((pad + cols * cell + cell * 0.3, pad + (rows - 0.5) * cell))
    solution_paths = [sol_pts]

    if layer == "walls":
        paths = wall_paths
        colors = [(0, 0, 0)] * len(paths)
    elif layer == "solution":
        paths = solution_paths
        colors = [(0, 0, 210)]
    else:
        paths = wall_paths + solution_paths
        colors = [(0, 0, 0)] * len(wall_paths) + [(0, 0, 210)]

    canvas = _render_vector_canvas(paths, w_px, h_px, stroke_colors=colors)
    info = {
        "rows": rows,
        "cols": cols,
        "layer": layer,
        "astar_steps": len(sol_cells),
        "astar_nodes_explored": explored,
        "wall_strokes": len(wall_paths),
        "opt_stats": opt_stats,
    }
    return canvas, paths, info


_SAFE_MATH_FUNCS = {
    "sin": np.sin,
    "cos": np.cos,
    "tan": np.tan,
    "exp": np.exp,
    "log": np.log,
    "sqrt": np.sqrt,
    "abs": np.abs,
}
_SAFE_MATH_CONSTS = {"pi": math.pi, "e": math.e}


def safe_eval_math(expr, x_vals):
    """Safely evaluate a math expression of x using an AST allowlist (no eval)."""
    tree = ast.parse(expr.strip(), mode="eval")

    def _eval(node):
        if isinstance(node, ast.Expression):
            return _eval(node.body)
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return float(node.value)
        if isinstance(node, ast.Name):
            if node.id == "x":
                return x_vals
            if node.id in _SAFE_MATH_CONSTS:
                return _SAFE_MATH_CONSTS[node.id]
            raise ValueError(f"Unknown variable or constant: {node.id}")
        if isinstance(node, ast.UnaryOp):
            val = _eval(node.operand)
            if isinstance(node.op, ast.USub):
                return -val
            if isinstance(node.op, ast.UAdd):
                return +val
            raise ValueError("Unsupported unary operator.")
        if isinstance(node, ast.BinOp):
            left, right = _eval(node.left), _eval(node.right)
            if isinstance(node.op, ast.Add):
                return left + right
            if isinstance(node.op, ast.Sub):
                return left - right
            if isinstance(node.op, ast.Mult):
                return left * right
            if isinstance(node.op, ast.Div):
                return left / right
            if isinstance(node.op, ast.Pow):
                return np.power(left, right)
            raise ValueError("Unsupported binary operator.")
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            fn = _SAFE_MATH_FUNCS.get(node.func.id)
            if fn is None or len(node.args) != 1:
                raise ValueError(f"Unsupported function: {node.func.id}")
            return fn(_eval(node.args[0]))
        raise ValueError("Unsupported syntax in equation.")

    with np.errstate(all="ignore"):
        out = _eval(tree)
        if np.ndim(out) == 0:
            out = np.full_like(x_vals, float(out), dtype=np.float64)
        return np.asarray(out, dtype=np.float64)


def _add_axes_and_title(w_px, h_px, title_text):
    gx, gy, gw, gh = 64.0, 74.0, w_px - 104.0, h_px - 124.0
    paths = [
        [(gx, gy + gh), (gx + gw, gy + gh)],
        [(gx, gy), (gx, gy + gh)],
    ]
    for i in range(1, 6):
        tx = gx + i * gw / 5.0
        paths.append([(tx, gy + gh - 5), (tx, gy + gh + 5)])
        ty = gy + gh - i * gh / 5.0
        paths.append([(gx - 5, ty), (gx + 5, ty)])
    clean_title = "".join(ch for ch in title_text.upper() if ch in ROBOTIC_GLYPHS or ch == " ")[:36]
    if clean_title.strip():
        _, t_paths, _, _ = robotic_text_to_paths(clean_title)
        for p in t_paths:
            paths.append([(gx + pt[0] * 0.45, 16.0 + pt[1] * 0.45) for pt in p])
    return paths, (gx, gy, gw, gh)


def generate_equation_plot_paths(expr="sin(x)", x_min=-6.28, x_max=6.28, samples=160):
    """Plot y = f(x) with labeled axes and safe AST math evaluation."""
    if x_max <= x_min:
        raise ValueError("x_max must be greater than x_min.")
    xs = np.linspace(float(x_min), float(x_max), max(30, int(samples)))
    ys = safe_eval_math(expr, xs)
    finite = np.isfinite(ys)
    if np.count_nonzero(finite) < 2:
        raise ValueError("Equation produced no finite points in the chosen range.")

    y_min, y_max = float(np.min(ys[finite])), float(np.max(ys[finite]))
    if abs(y_max - y_min) < 1e-9:
        y_min -= 1.0
        y_max += 1.0

    w_px, h_px = 640, 460
    paths, (gx, gy, gw, gh) = _add_axes_and_title(w_px, h_px, f"Y = {expr}")

    seg = []
    for xv, yv, ok in zip(xs, ys, finite):
        if ok:
            px = gx + (xv - x_min) / (x_max - x_min) * gw
            py = gy + gh - (yv - y_min) / (y_max - y_min) * gh
            seg.append((float(px), float(py)))
        else:
            if len(seg) >= 2:
                paths.append(seg)
            seg = []
    if len(seg) >= 2:
        paths.append(seg)

    canvas = _render_vector_canvas(paths, w_px, h_px)
    return (
        canvas,
        paths,
        {
            "expression": expr,
            "x_range": [x_min, x_max],
            "y_range": [round(y_min, 3), round(y_max, 3)],
        },
    )


def generate_csv_regression_paths(csv_text, degree=1):
    """Parse 2-column CSV, fit polynomial regression (numpy.polyfit), and plot."""
    degree = max(1, min(3, int(degree)))
    xs, ys = [], []
    reader = csv.reader(io.StringIO(csv_text.strip()))
    for row in reader:
        if len(row) < 2:
            continue
        try:
            xv, yv = float(row[0].strip()), float(row[1].strip())
            if math.isfinite(xv) and math.isfinite(yv):
                xs.append(xv)
                ys.append(yv)
        except ValueError:
            continue
    if len(xs) < degree + 1:
        raise ValueError(f"CSV needs at least {degree + 1} numeric (x, y) rows.")

    x_arr = np.asarray(xs, dtype=np.float64)
    y_arr = np.asarray(ys, dtype=np.float64)
    coeffs = np.polyfit(x_arr, y_arr, degree)
    poly = np.poly1d(coeffs)
    y_pred = poly(x_arr)
    ss_res = float(np.sum((y_arr - y_pred) ** 2))
    ss_tot = float(np.sum((y_arr - np.mean(y_arr)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 1.0

    x_lo, x_hi = float(np.min(x_arr)), float(np.max(x_arr))
    if abs(x_hi - x_lo) < 1e-9:
        x_lo -= 1.0
        x_hi += 1.0
    x_pad = 0.08 * (x_hi - x_lo)
    x_lo -= x_pad
    x_hi += x_pad

    curve_x = np.linspace(x_lo, x_hi, 120)
    curve_y = poly(curve_x)
    y_lo = min(float(np.min(y_arr)), float(np.min(curve_y)))
    y_hi = max(float(np.max(y_arr)), float(np.max(curve_y)))
    if abs(y_hi - y_lo) < 1e-9:
        y_lo -= 1.0
        y_hi += 1.0
    y_pad = 0.08 * (y_hi - y_lo)
    y_lo -= y_pad
    y_hi += y_pad

    if degree == 1:
        label = f"Y={coeffs[0]:.2f}X+{coeffs[1]:.2f} R2={r2:.2f}"
    else:
        label = f"DEG {degree} FIT R2={r2:.2f}"

    w_px, h_px = 640, 460
    paths, (gx, gy, gw, gh) = _add_axes_and_title(w_px, h_px, label)

    def map_pt(xv, yv):
        return (
            float(gx + (xv - x_lo) / (x_hi - x_lo) * gw),
            float(gy + gh - (yv - y_lo) / (y_hi - y_lo) * gh),
        )

    for xv, yv in zip(x_arr, y_arr):
        px, py = map_pt(xv, yv)
        paths.append([(px - 5, py - 5), (px + 5, py + 5)])
        paths.append([(px + 5, py - 5), (px - 5, py + 5)])

    fit_pts = [map_pt(xv, yv) for xv, yv in zip(curve_x, curve_y)]
    paths.append(fit_pts)

    colors = [(0, 0, 0)] * (len(paths) - 1) + [(0, 0, 210)]
    canvas = _render_vector_canvas(paths, w_px, h_px, stroke_colors=colors)
    return (
        canvas,
        paths,
        {
            "points": len(xs),
            "degree": degree,
            "coeffs": [round(float(c), 4) for c in coeffs],
            "r2": round(r2, 4),
            "label": label,
        },
    )


def compose_poster_page_paths(
    title_text="FAST ISB\nGROUP 11",
    subtitle_text="Arqam - Hammad - Ali\nM. Abdullah - Haider Ali",
    logo_paths=None,
    logo_shape=None,
    use_handwriting_sub=True,
):
    """Combine a logo (or built-in emblem), title, divider, and members on one sheet."""
    w_px, h_px = 800, 560
    paths = []

    if logo_paths and logo_shape is not None:
        lh, lw = logo_shape[:2]
        sc = min(180.0 / max(1, lw - 1), 180.0 / max(1, lh - 1))
        lox = 36.0 + (180.0 - (lw - 1) * sc) / 2.0
        loy = 36.0 + (180.0 - (lh - 1) * sc) / 2.0
        for p in logo_paths:
            paths.append([(lox + pt[0] * sc, loy + pt[1] * sc) for pt in p])
    else:
        cx, cy = 126.0, 126.0
        outer_hex = [
            (cx + 76 * math.cos(math.pi / 3 * k), cy + 76 * math.sin(math.pi / 3 * k))
            for k in range(7)
        ]
        inner_hex = [
            (
                cx + 46 * math.cos(math.pi / 3 * k + math.pi / 6),
                cy + 46 * math.sin(math.pi / 3 * k + math.pi / 6),
            )
            for k in range(7)
        ]
        paths.extend([outer_hex, inner_hex])

    if title_text.strip():
        t_img, t_paths, _, _ = robotic_text_to_paths(title_text)
        th, tw = t_img.shape[:2]
        sc = min(500.0 / max(1, tw), 175.0 / max(1, th))
        for p in t_paths:
            paths.append([(250.0 + pt[0] * sc, 46.0 + pt[1] * sc) for pt in p])

    paths.append([(36.0, 252.0), (764.0, 252.0)])

    if subtitle_text.strip():
        if use_handwriting_sub:
            s_img, s_paths, _, _ = handwriting_text_to_paths(
                subtitle_text, add_variation=True, seed=11
            )
        else:
            s_img, s_paths, _, _ = robotic_text_to_paths(subtitle_text)
        sh, sw = s_img.shape[:2]
        sc = min(720.0 / max(1, sw), 235.0 / max(1, sh))
        for p in s_paths:
            paths.append([(40.0 + pt[0] * sc, 280.0 + pt[1] * sc) for pt in p])

    canvas = _render_vector_canvas(paths, w_px, h_px)
    return canvas, paths, {"stroke_count": len(paths), "canvas_px": [w_px, h_px]}


def photo_hatch_shading_paths(image, sensitivity=100, use_2opt=True):
    """Convert a photo into density-modulated 45/-45 deg cross-hatch shading strokes."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.fastNlMeansDenoising(gray, None, 8, 7, 21)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    gray = clahe.apply(gray)
    h, w = gray.shape

    norm_s = max(30.0, min(200.0, float(sensitivity)))
    spacing = max(4, int(round(12.0 - (norm_s - 30.0) / 170.0 * 7.0)))
    min_seg_len = max(6, spacing)
    strokes = []

    for d in range(-h, w, spacing):
        seg = []
        for y in range(0, h, 2):
            x = y + d
            if 0 <= x < w and gray[y, x] < 178:
                seg.append((float(x), float(y)))
            else:
                if (
                    len(seg) >= 2
                    and math.hypot(seg[-1][0] - seg[0][0], seg[-1][1] - seg[0][1]) >= min_seg_len
                ):
                    strokes.append([seg[0], seg[-1]])
                seg = []
        if (
            len(seg) >= 2
            and math.hypot(seg[-1][0] - seg[0][0], seg[-1][1] - seg[0][1]) >= min_seg_len
        ):
            strokes.append([seg[0], seg[-1]])

    for d in range(0, w + h, max(5, spacing + 1)):
        seg = []
        for y in range(0, h, 2):
            x = d - y
            if 0 <= x < w and gray[y, x] < 95:
                seg.append((float(x), float(y)))
            else:
                if (
                    len(seg) >= 2
                    and math.hypot(seg[-1][0] - seg[0][0], seg[-1][1] - seg[0][1]) >= min_seg_len
                ):
                    strokes.append([seg[0], seg[-1]])
                seg = []
        if (
            len(seg) >= 2
            and math.hypot(seg[-1][0] - seg[0][0], seg[-1][1] - seg[0][1]) >= min_seg_len
        ):
            strokes.append([seg[0], seg[-1]])

    if not strokes:
        raise ValueError(
            "No dark/midtone regions found for hatching. Increase sensitivity or choose another mode."
        )

    return optimize_paths(strokes, image_height=h, use_2opt=use_2opt)


def _sample_cubic_bezier(p0, p1, p2, p3, steps=16):
    pts = []
    for k in range(1, steps + 1):
        t = k / steps
        mt = 1.0 - t
        x = mt**3 * p0[0] + 3 * mt**2 * t * p1[0] + 3 * mt * t**2 * p2[0] + t**3 * p3[0]
        y = mt**3 * p0[1] + 3 * mt**2 * t * p1[1] + 3 * mt * t**2 * p2[1] + t**3 * p3[1]
        pts.append((x, y))
    return pts


def _sample_quad_bezier(p0, p1, p2, steps=12):
    pts = []
    for k in range(1, steps + 1):
        t = k / steps
        mt = 1.0 - t
        x = mt**2 * p0[0] + 2 * mt * t * p1[0] + t**2 * p2[0]
        y = mt**2 * p0[1] + 2 * mt * t * p1[1] + t**2 * p2[1]
        pts.append((x, y))
    return pts


def _parse_svg_path_d(d_str):
    tokens = re.findall(r"[MmLlHhVvCcQqZz]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", d_str)
    paths = []
    cur = (0.0, 0.0)
    start = (0.0, 0.0)
    poly = []
    cmd = None
    i = 0

    def next_f():
        nonlocal i
        val = float(tokens[i])
        i += 1
        return val

    while i < len(tokens):
        if tokens[i].isalpha():
            cmd = tokens[i]
            i += 1
        if cmd in ("M", "m"):
            if len(poly) >= 2:
                paths.append(poly)
            x, y = next_f(), next_f()
            cur = (cur[0] + x, cur[1] + y) if cmd == "m" else (x, y)
            start = cur
            poly = [cur]
            cmd = "l" if cmd == "m" else "L"
        elif cmd in ("L", "l"):
            x, y = next_f(), next_f()
            cur = (cur[0] + x, cur[1] + y) if cmd == "l" else (x, y)
            poly.append(cur)
        elif cmd in ("H", "h"):
            x = next_f()
            cur = (cur[0] + x, cur[1]) if cmd == "h" else (x, cur[1])
            poly.append(cur)
        elif cmd in ("V", "v"):
            y = next_f()
            cur = (cur[0], cur[1] + y) if cmd == "v" else (cur[0], y)
            poly.append(cur)
        elif cmd in ("C", "c"):
            x1, y1, x2, y2, x3, y3 = next_f(), next_f(), next_f(), next_f(), next_f(), next_f()
            if cmd == "c":
                p1, p2, p3 = (
                    (cur[0] + x1, cur[1] + y1),
                    (cur[0] + x2, cur[1] + y2),
                    (cur[0] + x3, cur[1] + y3),
                )
            else:
                p1, p2, p3 = (x1, y1), (x2, y2), (x3, y3)
            poly.extend(_sample_cubic_bezier(cur, p1, p2, p3))
            cur = p3
        elif cmd in ("Q", "q"):
            x1, y1, x2, y2 = next_f(), next_f(), next_f(), next_f()
            if cmd == "q":
                p1, p2 = (cur[0] + x1, cur[1] + y1), (cur[0] + x2, cur[1] + y2)
            else:
                p1, p2 = (x1, y1), (x2, y2)
            poly.extend(_sample_quad_bezier(cur, p1, p2))
            cur = p2
        elif cmd in ("Z", "z"):
            if poly and poly[-1] != start:
                poly.append(start)
            if len(poly) >= 2:
                paths.append(poly)
            poly = []
            cur = start
            cmd = None
        else:
            i += 1
    if len(poly) >= 2:
        paths.append(poly)
    return paths


def parse_svg_to_paths(svg_text):
    """Pure-Python SVG vector importer (line, rect, circle, ellipse, polyline, polygon, path)."""
    root = ET.fromstring(svg_text)
    raw_paths = []

    for elem in root.iter():
        tag = elem.tag.split("}")[-1].lower()
        try:
            if tag == "line":
                raw_paths.append(
                    [
                        (float(elem.attrib.get("x1", 0)), float(elem.attrib.get("y1", 0))),
                        (float(elem.attrib.get("x2", 0)), float(elem.attrib.get("y2", 0))),
                    ]
                )
            elif tag == "rect":
                x, y = float(elem.attrib.get("x", 0)), float(elem.attrib.get("y", 0))
                rw, rh = float(elem.attrib.get("width", 0)), float(elem.attrib.get("height", 0))
                if rw > 0 and rh > 0:
                    raw_paths.append([(x, y), (x + rw, y), (x + rw, y + rh), (x, y + rh), (x, y)])
            elif tag == "circle":
                cx, cy, r = (
                    float(elem.attrib.get("cx", 0)),
                    float(elem.attrib.get("cy", 0)),
                    float(elem.attrib.get("r", 0)),
                )
                if r > 0:
                    pts = [
                        (
                            cx + r * math.cos(2 * math.pi * k / 48),
                            cy + r * math.sin(2 * math.pi * k / 48),
                        )
                        for k in range(48)
                    ]
                    raw_paths.append(pts + [pts[0]])
            elif tag == "ellipse":
                cx, cy = float(elem.attrib.get("cx", 0)), float(elem.attrib.get("cy", 0))
                rx, ry = float(elem.attrib.get("rx", 0)), float(elem.attrib.get("ry", 0))
                if rx > 0 and ry > 0:
                    pts = [
                        (
                            cx + rx * math.cos(2 * math.pi * k / 48),
                            cy + ry * math.sin(2 * math.pi * k / 48),
                        )
                        for k in range(48)
                    ]
                    raw_paths.append(pts + [pts[0]])
            elif tag in ("polyline", "polygon"):
                nums = [
                    float(v)
                    for v in re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)", elem.attrib.get("points", ""))
                ]
                pts = [(nums[k], nums[k + 1]) for k in range(0, len(nums) - 1, 2)]
                if tag == "polygon" and len(pts) >= 3 and pts[0] != pts[-1]:
                    pts.append(pts[0])
                if len(pts) >= 2:
                    raw_paths.append(pts)
            elif tag == "path":
                d_str = elem.attrib.get("d", "")
                if d_str:
                    raw_paths.extend(_parse_svg_path_d(d_str))
        except Exception:
            continue

    if not raw_paths:
        raise ValueError("No drawable SVG vector elements found.")

    all_x = [p[0] for poly in raw_paths for p in poly]
    all_y = [p[1] for poly in raw_paths for p in poly]
    min_x, max_x = min(all_x), max(all_x)
    min_y, max_y = min(all_y), max(all_y)
    span_x = max(1e-3, max_x - min_x)
    span_y = max(1e-3, max_y - min_y)
    target = 640.0
    scale = target / max(span_x, span_y)
    pad = 24.0
    w_px = int(round(span_x * scale + 2 * pad))
    h_px = int(round(span_y * scale + 2 * pad))
    norm_paths = [
        [(pad + (x - min_x) * scale, pad + (y - min_y) * scale) for x, y in poly]
        for poly in raw_paths
    ]
    ordered, opt_stats = optimize_paths(norm_paths, image_height=h_px, use_2opt=True)
    canvas = _render_vector_canvas(ordered, w_px, h_px)
    return canvas, ordered, {"stroke_count": len(ordered), "opt_stats": opt_stats}


def parse_gcode_to_paths_and_audit(gcode_text):
    """Parse an external .gcode/.nc file, extract pen-down strokes, and run safety audit."""
    units_scale = 1.0
    absolute = True
    pen_down = False
    cur_x, cur_y = 0.0, 0.0
    strokes_mm = []
    active_stroke = []
    warnings = []
    out_of_bounds_count = 0
    negative_count = 0
    saw_pen_cmd = False

    token_re = re.compile(r"([A-Za-z])([-+]?(?:\d+\.?\d*|\.\d+))")
    for line_no, raw in enumerate(gcode_text.splitlines(), 1):
        clean = raw.split(";", 1)[0]
        clean = re.sub(r"\([^)]*\)", "", clean).strip().upper()
        if not clean:
            continue
        words = [(m.group(1), float(m.group(2))) for m in token_re.finditer(clean)]
        if not words:
            continue
        word_map = {}
        for k, v in words:
            word_map.setdefault(k, []).append(v)

        for g in word_map.get("G", []):
            gi = int(round(g))
            if gi == 20:
                units_scale = 25.4
                warnings.append(f"Line {line_no}: G20 (inches) detected; converted to mm.")
            elif gi == 21:
                units_scale = 1.0
            elif gi == 90:
                absolute = True
            elif gi == 91:
                absolute = False
            elif gi in (2, 3):
                warnings.append(
                    f"Line {line_no}: G{gi} arc command not expanded (linearized endpoints only)."
                )
            elif gi == 28:
                warnings.append(
                    f"Line {line_no}: G28 homing command found (risky without limit switches)."
                )

        for m in word_map.get("M", []):
            mi = int(round(m))
            if mi in (3, 4):
                saw_pen_cmd = True
                s_val = word_map.get("S", [None])[0]
                if s_val is not None:
                    new_down = s_val <= ((PEN_DOWN_S + PEN_UP_S) / 2.0)
                    if new_down and not pen_down:
                        active_stroke = [(cur_x, cur_y)]
                    elif not new_down and pen_down:
                        if len(active_stroke) >= 2:
                            strokes_mm.append(active_stroke)
                        active_stroke = []
                    pen_down = new_down
            elif mi in (2, 5):
                warnings.append(f"Line {line_no}: M{mi} found (may park servo unsafely).")
                if pen_down and len(active_stroke) >= 2:
                    strokes_mm.append(active_stroke)
                active_stroke = []
                pen_down = False

        if "X" in word_map or "Y" in word_map:
            nx = (
                (word_map["X"][-1] * units_scale)
                if "X" in word_map
                else (cur_x if absolute else 0.0)
            )
            ny = (
                (word_map["Y"][-1] * units_scale)
                if "Y" in word_map
                else (cur_y if absolute else 0.0)
            )
            if not absolute:
                nx += cur_x
                ny += cur_y
            if nx < -BOUND_EPS or ny < -BOUND_EPS:
                negative_count += 1
            if nx > MAX_X_MM + BOUND_EPS or ny > MAX_Y_MM + BOUND_EPS:
                out_of_bounds_count += 1

            is_draw = pen_down or (not saw_pen_cmd and 1.0 in word_map.get("G", []))
            if is_draw:
                if not active_stroke:
                    active_stroke = [(cur_x, cur_y)]
                active_stroke.append((nx, ny))
            else:
                if len(active_stroke) >= 2:
                    strokes_mm.append(active_stroke)
                active_stroke = []
            cur_x, cur_y = nx, ny

    if len(active_stroke) >= 2:
        strokes_mm.append(active_stroke)
    if not strokes_mm:
        raise ValueError("No drawable G1 / pen-down strokes found in this G-code file.")

    all_x = [p[0] for s in strokes_mm for p in s]
    all_y = [p[1] for s in strokes_mm for p in s]
    min_x, max_x = round(min(all_x), 2), round(max(all_x), 2)
    min_y, max_y = round(min(all_y), 2), round(max(all_y), 2)
    safe = negative_count == 0 and out_of_bounds_count == 0 and not warnings

    scale = 3.0
    w_px, h_px = int(MAX_X_MM * scale), int(MAX_Y_MM * scale)
    paths_px = [
        [
            (
                max(0.0, min(w_px - 1.0, x * scale)),
                max(0.0, min(h_px - 1.0, (MAX_Y_MM - y) * scale)),
            )
            for x, y in s
        ]
        for s in strokes_mm
    ]
    canvas = _render_vector_canvas(paths_px, w_px, h_px)
    audit = {
        "safe": safe,
        "stroke_count": len(strokes_mm),
        "negative_moves": negative_count,
        "out_of_bounds_moves": out_of_bounds_count,
        "warnings": warnings[:10],
        "bbox_mm": {"min_x": min_x, "min_y": min_y, "max_x": max_x, "max_y": max_y},
    }
    return canvas, paths_px, audit


WEB_DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>CNC Plotter Studio — Local Web Dashboard</title>
<style>
  :root {
    --bg: #0f172a; --card: #1e293b; --border: #334155;
    --text: #f1f5f9; --muted: #94a3b8; --accent: #38bdf8;
    --green: #22c55e; --orange: #f59e0b; --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    background: var(--bg); color: var(--text); line-height: 1.45;
  }
  header {
    padding: 16px 24px; border-bottom: 1px solid var(--border);
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 10px;
    background: #0b1220;
  }
  header h1 { margin: 0; font-size: 1.25rem; }
  .badge {
    font-size: 0.78rem; padding: 4px 10px; border-radius: 999px;
    background: rgba(245, 158, 11, 0.16); color: #fcd34d; border: 1px solid rgba(245, 158, 11, 0.35);
  }
  .layout {
    display: grid; grid-template-columns: 340px 1fr; gap: 18px;
    padding: 18px 24px; max-width: 1440px; margin: 0 auto;
  }
  @media (max-width: 920px) { .layout { grid-template-columns: 1fr; } }
  .card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 12px; padding: 16px;
  }
  .card h2 { margin: 0 0 12px; font-size: 1rem; color: var(--accent); }
  .tabs { display: flex; gap: 6px; margin-bottom: 12px; }
  .tab {
    flex: 1; padding: 8px; border: 1px solid var(--border); background: #0f172a;
    color: var(--muted); border-radius: 8px; cursor: pointer; font-weight: 600; font-size: 0.85rem;
  }
  .tab.active { background: var(--accent); color: #0b1220; border-color: var(--accent); }
  label { display: block; font-size: 0.8rem; color: var(--muted); margin: 8px 0 3px; }
  input[type="text"], input[type="number"], select, textarea, input[type="file"] {
    width: 100%; padding: 8px 10px; border-radius: 8px; border: 1px solid var(--border);
    background: #0f172a; color: var(--text); font-size: 0.88rem;
  }
  textarea { min-height: 82px; resize: vertical; font-family: inherit; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .check { display: flex; align-items: center; gap: 8px; margin-top: 8px; font-size: 0.84rem; color: var(--text); }
  .check input { width: auto; }
  button.primary {
    width: 100%; margin-top: 12px; padding: 11px; border: none; border-radius: 8px;
    background: var(--accent); color: #0b1220; font-weight: 700; font-size: 0.92rem; cursor: pointer;
  }
  button.primary:disabled { opacity: 0.5; cursor: not-allowed; }
  .btn-row { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 10px; }
  button.sec {
    flex: 1; padding: 9px 12px; border-radius: 8px; border: 1px solid var(--border);
    background: #0f172a; color: var(--text); font-weight: 600; font-size: 0.84rem; cursor: pointer;
  }
  button.sec.green { border-color: rgba(34, 197, 94, 0.5); color: #86efac; }
  button.sec:disabled { opacity: 0.45; cursor: not-allowed; }
  .kpis {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr));
    gap: 10px; margin-bottom: 14px;
  }
  .kpi {
    background: #0f172a; border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px;
  }
  .kpi .lbl { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
  .kpi .val { font-size: 1.15rem; font-weight: 700; margin-top: 3px; }
  .kpi .sub { font-size: 0.74rem; color: var(--muted); margin-top: 2px; }
  .canvas-wrap {
    background: #ffffff; border-radius: 10px; padding: 10px; border: 2px solid var(--border);
    display: flex; justify-content: center; align-items: center; overflow: auto;
  }
  canvas { max-width: 100%; height: auto; display: block; }
  .sim-bar {
    display: flex; flex-wrap: wrap; align-items: center; gap: 10px;
    margin-top: 12px; padding: 10px 12px; background: #0f172a; border-radius: 10px; border: 1px solid var(--border);
  }
  .sim-bar input[type="range"] { flex: 1; min-width: 140px; }
  .status {
    margin-top: 10px; padding: 9px 12px; border-radius: 8px; font-size: 0.84rem;
    background: #0f172a; border: 1px solid var(--border); color: var(--muted);
  }
  .status.ok { border-color: rgba(34,197,94,0.45); color: #86efac; }
  .status.err { border-color: rgba(239,68,68,0.5); color: #fca5a5; }
  .hidden { display: none; }
  .ttt-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin: 10px 0; }
  .ttt-cell {
    height: 62px; font-size: 1.5rem; font-weight: 800; border-radius: 8px;
    border: 1px solid var(--border); background: #0f172a; color: var(--text); cursor: pointer;
  }
  .ttt-cell.x { color: #38bdf8; }
  .ttt-cell.o { color: #f87171; }
  .ttt-cell.win { background: rgba(34, 197, 94, 0.25); border-color: #22c55e; }
</style>
</head>
<body>
<header>
  <h1>CNC Plotter Studio — Local Web Dashboard</h1>
  <span class="badge">Bed: 0..230 &times; 0..190 mm &bull; Pen UP M3 S200 / DOWN M3 S90 &bull; Offline UGS Export</span>
</header>

<div class="layout">
  <div class="card">
    <h2>1. Input Source</h2>
    <div class="tabs">
      <button class="tab active" onclick="setKind('image', this)">Image</button>
      <button class="tab" onclick="setKind('pdf', this)">PDF</button>
      <button class="tab" onclick="setKind('text', this)">Text</button>
      <button class="tab" onclick="setKind('tools', this)">Tools</button>
      <button class="tab" onclick="setKind('ttt', this)">Tic-Tac-Toe</button>
    </div>

    <div id="pane-image">
      <label>Upload PNG / JPG / BMP</label>
      <input type="file" id="imgFile" accept=".png,.jpg,.jpeg,.bmp" />
    </div>

    <div id="pane-pdf" class="hidden">
      <label>Upload PDF File (Single-Page Import)</label>
      <input type="file" id="pdfFile" accept=".pdf" />
      <label>Page Number (1-based)</label>
      <input type="number" id="pdfPage" value="1" min="1" step="1" />
    </div>

    <div id="pane-text" class="hidden">
      <label>Font Style</label>
      <select id="textStyle">
        <option value="text">Robotic Block (CAPITALS)</option>
        <option value="handwriting">Natural Handwriting (Smooth Lowercase + Uppercase)</option>
      </select>
      <label>Text to Plot (English / Roman Urdu ASCII)</label>
      <textarea id="textInput" placeholder="FAST ISB&#10;Group 11">FAST ISB</textarea>
    </div>

    <div id="pane-tools" class="hidden">
      <label>Bonus AI / Engineering Tool</label>
      <select id="toolType" onchange="onToolTypeChange()">
        <option value="calibration">1. Calibration Pattern (50x50 mm + Diagonals)</option>
        <option value="maze">2. AI Maze Generator + A* Solver</option>
        <option value="equation">3. Math Equation Plotter (y = f(x))</option>
        <option value="csv_reg">4. CSV Regression Plotter (Linear/Poly Fit)</option>
        <option value="poster">5. Page Composer (Logo + Title + Team)</option>
        <option value="svg_gcode">6. Import External .SVG or .GCODE</option>
      </select>
      <div id="tool-maze" class="hidden">
        <div class="grid2">
          <div><label>Rows (4-20)</label><input type="number" id="mazeRows" value="8" min="4" max="20" /></div>
          <div><label>Cols (4-24)</label><input type="number" id="mazeCols" value="10" min="4" max="24" /></div>
        </div>
        <div class="grid2">
          <div><label>Seed (optional)</label><input type="number" id="mazeSeed" value="11" /></div>
          <div><label>Layer</label><select id="mazeLayer"><option value="both">Walls + A* Path</option><option value="walls">Walls Only</option><option value="solution">A* Solution Only</option></select></div>
        </div>
      </div>
      <div id="tool-equation" class="hidden">
        <label>Equation y = f(x)</label>
        <input type="text" id="eqExpr" value="sin(x) + 0.3*cos(3*x)" />
        <div class="grid2">
          <div><label>x min</label><input type="number" id="eqXmin" value="-6.28" step="0.5" /></div>
          <div><label>x max</label><input type="number" id="eqXmax" value="6.28" step="0.5" /></div>
        </div>
      </div>
      <div id="tool-csv" class="hidden">
        <label>Paste 2-Column CSV (x,y)</label>
        <textarea id="csvData">x,y
1,1.9
2,2.8
3,3.5
4,4.2
5,5.6
6,6.1
7,7.2
8,8.0</textarea>
        <label>Polynomial Degree (1=Linear, 2=Quad, 3=Cubic)</label>
        <input type="number" id="csvDeg" value="1" min="1" max="3" />
      </div>
      <div id="tool-poster" class="hidden">
        <label>Poster Title (Robotic Block)</label>
        <textarea id="posterTitle" style="min-height:48px;">FAST ISB
GROUP 11</textarea>
        <label>Subtitle / Group Members (Handwriting)</label>
        <textarea id="posterSub" style="min-height:52px;">Arqam - Hammad - Ali
M. Abdullah - Haider Ali</textarea>
      </div>
      <div id="tool-svggcode" class="hidden">
        <label>Upload .SVG or .GCODE File</label>
        <input type="file" id="vecFile" accept=".svg,.gcode,.nc" />
      </div>
    </div>

    <div id="pane-ttt" class="hidden">
      <div style="font-size:0.82rem;color:var(--muted);margin-bottom:6px;">
        Offline <strong>Minimax AI</strong>: plot the empty grid first (use square size e.g. 90&times;90 mm), draw your <strong>X</strong> on paper, then tap the matching square below.
      </div>
      <div class="ttt-grid" id="tttGrid">
        <button class="ttt-cell" onclick="tttClick(0)"></button>
        <button class="ttt-cell" onclick="tttClick(1)"></button>
        <button class="ttt-cell" onclick="tttClick(2)"></button>
        <button class="ttt-cell" onclick="tttClick(3)"></button>
        <button class="ttt-cell" onclick="tttClick(4)"></button>
        <button class="ttt-cell" onclick="tttClick(5)"></button>
        <button class="ttt-cell" onclick="tttClick(6)"></button>
        <button class="ttt-cell" onclick="tttClick(7)"></button>
        <button class="ttt-cell" onclick="tttClick(8)"></button>
      </div>
      <div class="btn-row">
        <button class="sec" onclick="tttPlotGrid()">1. Plot Empty Grid</button>
        <button class="sec" onclick="tttAiFirst()">AI Go First</button>
        <button class="sec" onclick="tttReset()">New Game</button>
      </div>
    </div>

    <div id="imgSettings">
      <label>Processing Mode</label>
      <select id="mode">
        <option value="auto">Auto Detect (Recommended)</option>
        <option value="drawing">Line Art / Logo</option>
        <option value="color">Colored Logo / Icon</option>
        <option value="photo">Photo Edges</option>
        <option value="hatch">Photo Hatch Shading (Cross-Hatch)</option>
      </select>
      <div class="grid2">
        <div><label>Edge Threshold</label><input type="number" id="edge" value="100" min="30" max="200" /></div>
        <div><label>Min Stroke (px)</label><input type="number" id="minStroke" value="12" min="0" /></div>
      </div>
      <div class="grid2">
        <div><label>Simplify (px)</label><input type="number" id="simplify" value="1.0" min="0.1" step="0.1" /></div>
        <div class="check" style="margin-top:24px;"><input type="checkbox" id="use2opt" checked /> 2-Opt Optimize</div>
      </div>
      <div class="check"><input type="checkbox" id="removeStripes" checked /> Photo: remove scanline stripes</div>
    </div>

    <h2 style="margin-top:16px;">2. Physical Bed Settings (mm)</h2>
    <div class="grid2">
      <div><label>Width (mm)</label><input type="number" id="widthMm" value="80" min="5" max="230" /></div>
      <div><label>Height (mm)</label><input type="number" id="heightMm" value="80" min="5" max="190" /></div>
      <div><label>Offset X (&ge;0)</label><input type="number" id="offsetX" value="0" min="0" max="225" /></div>
      <div><label>Offset Y (&ge;0)</label><input type="number" id="offsetY" value="0" min="0" max="185" /></div>
      <div><label>Margin (mm)</label><input type="number" id="marginMm" value="5" min="0" max="50" /></div>
      <div><label>Feed F (mm/min)</label><input type="number" id="feed" value="1000" min="1" max="1000" /></div>
    </div>

    <button class="primary" id="btnProcess" onclick="processJob()">Process &amp; Simulate Toolpath</button>
    <div class="btn-row">
      <button class="sec green" id="btnDownload" disabled onclick="downloadGcode(1)">Download Plot G-code</button>
      <button class="sec" id="btnUgs" disabled onclick="sendToUgs()">Save to UGS_Ready</button>
    </div>
    <div id="statusBox" class="status">Ready. Upload an image, PDF page, or enter text.</div>
  </div>

  <div class="card">
    <h2>Job Estimator &amp; Physical Bed Simulator (230 &times; 190 mm)</h2>
    <div class="kpis">
      <div class="kpi"><div class="lbl">Est. Print Time</div><div class="val" id="kTime">—</div><div class="sub" id="kServo">Servo wait: —</div></div>
      <div class="kpi"><div class="lbl">Pen Strokes</div><div class="val" id="kStrokes">—</div><div class="sub" id="kPoints">Points: —</div></div>
      <div class="kpi"><div class="lbl">Draw Distance</div><div class="val" id="kDraw">—</div><div class="sub" id="kBounds">Bounds: —</div></div>
      <div class="kpi"><div class="lbl">Pen-Up Travel</div><div class="val" id="kTravel">—</div><div class="sub" id="kOpt">2-Opt saved: —</div></div>
    </div>

    <div class="canvas-wrap">
      <canvas id="bedCanvas" width="760" height="630"></canvas>
    </div>

    <div class="sim-bar">
      <button class="sec" style="flex:0 0 auto;" id="btnPlay" onclick="togglePlay()">&#9654; Play</button>
      <button class="sec" style="flex:0 0 auto;" onclick="resetSim()">Reset</button>
      <select id="simSpeed" style="width:82px;">
        <option value="1">1&times;</option>
        <option value="2" selected>2&times;</option>
        <option value="5">5&times;</option>
        <option value="10">10&times;</option>
      </select>
      <input type="range" id="simSlider" min="0" max="0" value="0" oninput="onScrub(this.value)" />
      <span id="simInfo" style="font-size:0.82rem;color:var(--muted);min-width:155px;text-align:right;">Stroke 0 / 0</span>
    </div>
  </div>
</div>

<script>
let currentKind = 'image';
let currentJobId = null;
let strokesMm = [];
let simIdx = 0;
let playing = false;
let simTimer = null;

function setKind(kind, btn) {
  currentKind = kind;
  document.querySelectorAll('.tab').forEach(b => b.classList.remove('active'));
  btn.classList.add('active');
  document.getElementById('pane-image').classList.toggle('hidden', kind !== 'image');
  document.getElementById('pane-pdf').classList.toggle('hidden', kind !== 'pdf');
  document.getElementById('pane-text').classList.toggle('hidden', kind !== 'text');
  document.getElementById('pane-tools').classList.toggle('hidden', kind !== 'tools');
  document.getElementById('pane-ttt').classList.toggle('hidden', kind !== 'ttt');
  document.getElementById('imgSettings').classList.toggle('hidden', kind === 'text' || kind === 'tools' || kind === 'ttt');
  document.getElementById('btnProcess').classList.toggle('hidden', kind === 'ttt');
  if (kind === 'tools') onToolTypeChange();
}
function onToolTypeChange() {
  const t = document.getElementById('toolType').value;
  document.getElementById('tool-maze').classList.toggle('hidden', t !== 'maze');
  document.getElementById('tool-equation').classList.toggle('hidden', t !== 'equation');
  document.getElementById('tool-csv').classList.toggle('hidden', t !== 'csv_reg');
  document.getElementById('tool-poster').classList.toggle('hidden', t !== 'poster');
  document.getElementById('tool-svggcode').classList.toggle('hidden', t !== 'svg_gcode');
}

function setStatus(msg, cls='') {
  const el = document.getElementById('statusBox');
  el.textContent = msg;
  el.className = 'status ' + cls;
}

function readFileBase64(file) {
  return new Promise((resolve, reject) => {
    const r = new FileReader();
    r.onload = () => resolve(r.result.split(',')[1]);
    r.onerror = () => reject(new Error('Failed to read file.'));
    r.readAsDataURL(file);
  });
}

async function processJob() {
  stopPlay();
  const btn = document.getElementById('btnProcess');
  btn.disabled = true;
  setStatus('Processing...');
  try {
    const payload = {
      input_kind: currentKind === 'text' ? document.getElementById('textStyle').value : currentKind,
      mode: document.getElementById('mode').value,
      width_mm: parseFloat(document.getElementById('widthMm').value),
      height_mm: parseFloat(document.getElementById('heightMm').value),
      margin_mm: parseFloat(document.getElementById('marginMm').value),
      offset_x: parseFloat(document.getElementById('offsetX').value),
      offset_y: parseFloat(document.getElementById('offsetY').value),
      feed: parseFloat(document.getElementById('feed').value),
      edge: parseFloat(document.getElementById('edge').value),
      min_stroke: parseFloat(document.getElementById('minStroke').value),
      simplify: parseFloat(document.getElementById('simplify').value),
      remove_stripes: document.getElementById('removeStripes').checked,
      use_2opt: document.getElementById('use2opt').checked,
    };

    if (currentKind === 'image') {
      const f = document.getElementById('imgFile').files[0];
      if (!f) throw new Error('Please choose an image file first.');
      payload.file_name = f.name;
      payload.file_b64 = await readFileBase64(f);
    } else if (currentKind === 'pdf') {
      const f = document.getElementById('pdfFile').files[0];
      if (!f) throw new Error('Please choose a PDF file first.');
      payload.file_name = f.name;
      payload.file_b64 = await readFileBase64(f);
      payload.page_num = parseInt(document.getElementById('pdfPage').value, 10) || 1;
    } else if (currentKind === 'tools') {
      const t = document.getElementById('toolType').value;
      payload.input_kind = t;
      payload.file_name = 'tool_' + t;
      if (t === 'maze') {
        payload.rows = parseInt(document.getElementById('mazeRows').value, 10) || 8;
        payload.cols = parseInt(document.getElementById('mazeCols').value, 10) || 10;
        payload.seed = parseInt(document.getElementById('mazeSeed').value, 10) || 11;
        payload.layer = document.getElementById('mazeLayer').value;
      } else if (t === 'equation') {
        payload.expr = document.getElementById('eqExpr').value;
        payload.x_min = parseFloat(document.getElementById('eqXmin').value);
        payload.x_max = parseFloat(document.getElementById('eqXmax').value);
      } else if (t === 'csv_reg') {
        payload.csv_text = document.getElementById('csvData').value;
        payload.degree = parseInt(document.getElementById('csvDeg').value, 10) || 1;
      } else if (t === 'poster') {
        payload.title = document.getElementById('posterTitle').value;
        payload.subtitle = document.getElementById('posterSub').value;
      } else if (t === 'svg_gcode') {
        const f = document.getElementById('vecFile').files[0];
        if (!f) throw new Error('Please choose a .svg or .gcode file first.');
        payload.file_name = f.name;
        payload.text = await f.text();
      }
    } else {
      payload.text = document.getElementById('textInput').value;
      payload.file_name = payload.input_kind === 'handwriting' ? 'web_handwriting.txt' : 'web_robotic_text.txt';
    }

    const res = await fetch('/api/process', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || 'Processing failed.');

    currentJobId = data.job_id;
    strokesMm = data.strokes_mm || [];
    const m = data.metrics;
    document.getElementById('kTime').textContent = m.duration_label;
    document.getElementById('kServo').textContent = `Servo wait: ${m.servo_wait_seconds}s (@ ${m.effective_feed_mm_min} mm/min cap)`;
    document.getElementById('kStrokes').textContent = m.stroke_count;
    document.getElementById('kPoints').textContent = `Points: ${m.point_count}`;
    document.getElementById('kDraw').textContent = `${m.draw_distance_mm} mm`;
    document.getElementById('kBounds').textContent = `X:${m.bbox_mm.min_x}..${m.bbox_mm.max_x} Y:${m.bbox_mm.min_y}..${m.bbox_mm.max_y}`;
    document.getElementById('kTravel').textContent = `${m.travel_distance_mm} mm`;
    document.getElementById('kOpt').textContent = (m.nn_vs_opt_saved_pct > 0)
      ? `2-Opt saved: ${m.nn_vs_opt_saved_pct}% (${m.opt_saved_mm} mm)`
      : `Opening move: ${m.opening_move_mm} mm`;

    const slider = document.getElementById('simSlider');
    slider.max = strokesMm.length;
    slider.value = strokesMm.length;
    simIdx = strokesMm.length;
    drawBed(simIdx);

    document.getElementById('btnDownload').disabled = false;
    document.getElementById('btnUgs').disabled = false;
    setStatus(data.summary || 'Ready to export G-code.', 'ok');
  } catch (err) {
    setStatus(err.message, 'err');
  } finally {
    btn.disabled = false;
  }
}

function drawBed(limitStrokes) {
  const canvas = document.getElementById('bedCanvas');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  const pad = 42;
  const scale = Math.min((W - 2 * pad) / 230, (H - 2 * pad) / 190);
  const bx = (W - 230 * scale) / 2;
  const by = (H - 190 * scale) / 2;
  const toX = x => bx + x * scale;
  const toY = y => by + (190 - y) * scale;

  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, W, H);

  ctx.strokeStyle = '#e2e8f0';
  ctx.lineWidth = 1;
  for (let x = 0; x <= 230; x += 10) {
    ctx.beginPath(); ctx.moveTo(toX(x), toY(0)); ctx.lineTo(toX(x), toY(190)); ctx.stroke();
  }
  for (let y = 0; y <= 190; y += 10) {
    ctx.beginPath(); ctx.moveTo(toX(0), toY(y)); ctx.lineTo(toX(230), toY(y)); ctx.stroke();
  }

  ctx.strokeStyle = '#334155';
  ctx.lineWidth = 2;
  ctx.strokeRect(toX(0), toY(190), 230 * scale, 190 * scale);

  ctx.fillStyle = '#475569';
  ctx.font = '11px system-ui';
  ctx.fillText('(0,0) Work Zero', toX(0) - 8, toY(0) + 18);
  ctx.fillText('X = 230 mm', toX(230) - 58, toY(0) + 18);
  ctx.fillText('Y = 190 mm', toX(0) - 8, toY(190) - 8);

  ctx.strokeStyle = '#e2e8f0';
  ctx.lineWidth = 1.2;
  for (let i = limitStrokes; i < strokesMm.length; i++) {
    const pts = strokesMm[i];
    ctx.beginPath();
    ctx.moveTo(toX(pts[0][0]), toY(pts[0][1]));
    for (let j = 1; j < pts.length; j++) ctx.lineTo(toX(pts[j][0]), toY(pts[j][1]));
    ctx.stroke();
  }

  let last = [0, 0];
  for (let i = 0; i < limitStrokes && i < strokesMm.length; i++) {
    const pts = strokesMm[i];
    ctx.save();
    ctx.strokeStyle = '#f59e0b';
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.moveTo(toX(last[0]), toY(last[1]));
    ctx.lineTo(toX(pts[0][0]), toY(pts[0][1]));
    ctx.stroke();
    ctx.restore();

    ctx.strokeStyle = (i === limitStrokes - 1 && playing) ? '#10b981' : '#1d4ed8';
    ctx.lineWidth = (i === limitStrokes - 1 && playing) ? 2.6 : 1.8;
    ctx.beginPath();
    ctx.moveTo(toX(pts[0][0]), toY(pts[0][1]));
    for (let j = 1; j < pts.length; j++) ctx.lineTo(toX(pts[j][0]), toY(pts[j][1]));
    ctx.stroke();
    last = pts[pts.length - 1];
  }

  ctx.fillStyle = '#ef4444';
  ctx.beginPath();
  ctx.arc(toX(last[0]), toY(last[1]), 4.5, 0, Math.PI * 2);
  ctx.fill();

  document.getElementById('simInfo').textContent =
    `Stroke ${limitStrokes} / ${strokesMm.length} | (${last[0].toFixed(1)}, ${last[1].toFixed(1)}) mm`;
}

function onScrub(v) { stopPlay(); simIdx = parseInt(v, 10) || 0; drawBed(simIdx); }
function resetSim() { stopPlay(); simIdx = 0; document.getElementById('simSlider').value = 0; drawBed(0); }
function stopPlay() {
  playing = false;
  if (simTimer) { clearTimeout(simTimer); simTimer = null; }
  document.getElementById('btnPlay').innerHTML = '&#9654; Play';
}
function togglePlay() {
  if (!strokesMm.length) return;
  if (playing) { stopPlay(); return; }
  if (simIdx >= strokesMm.length) simIdx = 0;
  playing = true;
  document.getElementById('btnPlay').innerHTML = '&#10074;&#10074; Pause';
  stepSim();
}
function stepSim() {
  if (!playing) return;
  const speed = parseInt(document.getElementById('simSpeed').value, 10) || 2;
  simIdx = Math.min(strokesMm.length, simIdx + Math.max(1, Math.ceil(speed / 2)));
  document.getElementById('simSlider').value = simIdx;
  drawBed(simIdx);
  if (simIdx >= strokesMm.length) { stopPlay(); }
  else { simTimer = setTimeout(stepSim, Math.max(20, Math.round(160 / speed))); }
}
function downloadGcode(pen) {
  if (!currentJobId) return;
  window.location.href = `/api/download?job_id=${encodeURIComponent(currentJobId)}&pen=${pen}`;
}
async function sendToUgs() {
  if (!currentJobId) return;
  try {
    const res = await fetch('/api/ugs_handoff', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({job_id: currentJobId}),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || 'UGS handoff failed.');
    setStatus(`Saved offline to UGS_Ready: ${data.filename}. Open in UGS to plot.`, 'ok');
  } catch (err) { setStatus(err.message, 'err'); }
}
let tttBoard = ['', '', '', '', '', '', '', '', ''];
let tttOver = false;

function renderTttBoard(winLine) {
  const cells = document.querySelectorAll('#tttGrid .ttt-cell');
  cells.forEach((btn, i) => {
    const v = tttBoard[i];
    btn.textContent = v;
    btn.className = 'ttt-cell' + (v === 'X' ? ' x' : v === 'O' ? ' o' : '') + (winLine && winLine.includes(i) ? ' win' : '');
  });
}

function applyProcessedResult(data) {
  currentJobId = data.job_id;
  strokesMm = data.strokes_mm || [];
  const m = data.metrics;
  document.getElementById('kTime').textContent = m.duration_label;
  document.getElementById('kServo').textContent = `Servo wait: ${m.servo_wait_seconds}s (@ ${m.effective_feed_mm_min} mm/min cap)`;
  document.getElementById('kStrokes').textContent = m.stroke_count;
  document.getElementById('kPoints').textContent = `Points: ${m.point_count}`;
  document.getElementById('kDraw').textContent = `${m.draw_distance_mm} mm`;
  document.getElementById('kBounds').textContent = `X:${m.bbox_mm.min_x}..${m.bbox_mm.max_x} Y:${m.bbox_mm.min_y}..${m.bbox_mm.max_y}`;
  document.getElementById('kTravel').textContent = `${m.travel_distance_mm} mm`;
  document.getElementById('kOpt').textContent = `Opening move: ${m.opening_move_mm} mm`;
  const slider = document.getElementById('simSlider');
  slider.max = strokesMm.length;
  slider.value = strokesMm.length;
  simIdx = strokesMm.length;
  drawBed(simIdx);
  document.getElementById('btnDownload').disabled = false;
  document.getElementById('btnUgs').disabled = false;
  setStatus(data.summary || 'Ready to export G-code.', 'ok');
}

function tttPhysPayload() {
  return {
    width_mm: parseFloat(document.getElementById('widthMm').value),
    height_mm: parseFloat(document.getElementById('heightMm').value),
    margin_mm: parseFloat(document.getElementById('marginMm').value),
    offset_x: parseFloat(document.getElementById('offsetX').value),
    offset_y: parseFloat(document.getElementById('offsetY').value),
    feed: parseFloat(document.getElementById('feed').value),
  };
}

function tttReset() {
  tttBoard = ['', '', '', '', '', '', '', '', ''];
  tttOver = false;
  renderTttBoard(null);
  setStatus('New Tic-Tac-Toe game. Plot empty grid or tap your X square.');
}

async function tttPlotGrid() {
  stopPlay();
  setStatus('Generating 3x3 Tic-Tac-Toe grid...');
  try {
    const res = await fetch('/api/process', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ ...tttPhysPayload(), input_kind: 'ttt_grid', file_name: 'ttt_grid' }),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || 'Grid generation failed.');
    applyProcessedResult(data);
  } catch (err) { setStatus(err.message, 'err'); }
}

async function tttAiFirst() {
  tttReset();
  await tttSendTurn(-1);
}

async function tttClick(idx) {
  if (tttOver || tttBoard[idx] !== '') return;
  await tttSendTurn(idx);
}

async function tttSendTurn(humanCell) {
  stopPlay();
  setStatus('Minimax AI thinking...');
  try {
    const res = await fetch('/api/process', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({
        ...tttPhysPayload(),
        input_kind: 'ttt_turn',
        board: tttBoard,
        human_cell: humanCell,
        file_name: 'ttt_ai_move',
      }),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.error || 'Tic-Tac-Toe move failed.');
    tttBoard = data.board;
    tttOver = Boolean(data.game_over);
    renderTttBoard(data.win_line);
    if (data.job_id) {
      applyProcessedResult(data);
    } else {
      setStatus(data.summary, 'ok');
    }
  } catch (err) { setStatus(err.message, 'err'); }
}

drawBed(0);
</script>
</body>
</html>
"""


def get_lan_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


class LocalWebDashboardServer:
    """Thread-safe local HTTP server for uploading jobs from a browser or phone."""

    def __init__(self, host="0.0.0.0", port=8080):
        self.host = host
        self.port = port
        self.jobs = {}
        self.lock = threading.Lock()
        self.httpd = None
        self.thread = None

    def start(self):
        if self.httpd is not None:
            return self.urls()
        server_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, _fmt, *_args):
                pass

            def _send_json(self, status, obj):
                raw = json.dumps(obj).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self):
                parsed = urllib.parse.urlparse(self.path)
                if parsed.path in ("/", "/index.html"):
                    body = WEB_DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if parsed.path == "/api/health":
                    self._send_json(
                        200,
                        {
                            "status": "ok",
                            "bed_mm": [MAX_X_MM, MAX_Y_MM],
                            "pen_up": PEN_UP,
                            "pen_down": PEN_DOWN,
                            "pdf_supported": bool(_pymupdf or _pypdfium2),
                        },
                    )
                    return

                if parsed.path == "/api/download":
                    qs = urllib.parse.parse_qs(parsed.query)
                    job_id = (qs.get("job_id") or [""])[0]
                    pen = (qs.get("pen") or ["1"])[0] != "0"
                    with server_ref.lock:
                        job = server_ref.jobs.get(job_id)
                    if not job:
                        self._send_json(404, {"error": "Job not found. Process again."})
                        return
                    code = job["code_pen"] if pen else job["code_preview"]
                    suffix = "_plot.gcode" if pen else "_preview.gcode"
                    fname = re.sub(r"[^a-zA-Z0-9_-]", "_", job["name"])[:36] + suffix
                    raw = code.encode("ascii")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/plain; charset=ascii")
                    self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                    return

                self._send_json(404, {"error": "Not found"})

            def do_POST(self):
                parsed = urllib.parse.urlparse(self.path)
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if length <= 0 or length > 25 * 1024 * 1024:
                        raise ValueError("Payload size invalid (max 25 MB).")
                    data = json.loads(self.rfile.read(length).decode("utf-8"))
                except Exception as exc:
                    self._send_json(400, {"error": str(exc)})
                    return

                if parsed.path == "/api/process":
                    try:
                        kind = data.get("input_kind", "image")
                        width_mm = float(data.get("width_mm", 80))
                        height_mm = float(data.get("height_mm", 80))
                        margin_mm = float(data.get("margin_mm", 5))
                        offset_x = float(data.get("offset_x", 0))
                        offset_y = float(data.get("offset_y", 0))
                        feed = float(data.get("feed", 1000))
                        file_name = Path(data.get("file_name", "web_job")).stem or "web_job"
                        opt_stats = None
                        summary = ""

                        if kind == "text":
                            image, paths, letters, rows = robotic_text_to_paths(
                                data.get("text", "")
                            )
                            summary = f"Robotic text: {letters} chars, {len(paths)} strokes, {rows} row(s)."
                        elif kind == "handwriting":
                            image, paths, letters, rows = handwriting_text_to_paths(
                                data.get("text", "")
                            )
                            summary = f"Natural handwriting: {letters} chars, {len(paths)} smooth strokes, {rows} row(s)."
                        elif kind in ("image", "pdf"):
                            raw_b64 = data.get("file_b64", "")
                            if not raw_b64:
                                raise ValueError("Missing uploaded file data.")
                            raw_bytes = base64.b64decode(raw_b64)
                            if kind == "pdf":
                                page_num = int(data.get("page_num", 1))
                                image, total_pages = render_pdf_page_to_bgr(
                                    raw_bytes, page_num=page_num
                                )
                                pdf_note = f" (PDF page {page_num}/{total_pages})"
                            else:
                                image = decode_image_bytes(raw_bytes)
                                pdf_note = ""
                            edge = float(data.get("edge", 100))
                            min_stroke = float(data.get("min_stroke", 12))
                            simplify = float(data.get("simplify", 1.0))
                            if not (30 <= edge <= 200) or min_stroke < 0 or simplify <= 0:
                                raise ValueError(
                                    "Check edge (30-200), min stroke (>=0), and simplify (>0)."
                                )
                            res = process_image_to_paths(
                                image,
                                requested_mode=data.get("mode", "auto"),
                                edge=edge,
                                min_stroke=min_stroke,
                                epsilon=simplify,
                                remove_stripes=bool(data.get("remove_stripes", True)),
                                use_2opt=bool(data.get("use_2opt", True)),
                            )
                            paths = res["paths"]
                            opt_stats = res["opt_stats"]
                            summary = (
                                f"{MODE_LABELS[res['effective_mode']]}{pdf_note} | "
                                f"Detected: {MODE_LABELS[res['detected_mode']]} ({res['confidence']}) | "
                                f"2-Opt saved {opt_stats['nn_vs_opt_saved_pct']:.1f}% travel."
                            )
                        elif kind == "calibration":
                            image, paths, info = generate_calibration_pattern_paths()
                            summary = f"Calibration pattern: {info['stroke_count']} strokes (use 110x70 mm, margin 5 for exact 50.0 mm square)."
                        elif kind == "maze":
                            image, paths, info = generate_maze_and_astar_paths(
                                rows=int(data.get("rows", 8)),
                                cols=int(data.get("cols", 10)),
                                seed=data.get("seed", 11),
                                layer=data.get("layer", "both"),
                            )
                            opt_stats = info["opt_stats"]
                            summary = (
                                f"AI Maze ({info['rows']}x{info['cols']}, {info['layer']}): "
                                f"A* path = {info['astar_steps']} cells ({info['astar_nodes_explored']} explored)."
                            )
                        elif kind == "equation":
                            image, paths, info = generate_equation_plot_paths(
                                expr=data.get("expr", "sin(x)"),
                                x_min=float(data.get("x_min", -6.28)),
                                x_max=float(data.get("x_max", 6.28)),
                            )
                            summary = f"Equation plot: y = {info['expression']} over [{info['x_range'][0]}, {info['x_range'][1]}]."
                        elif kind == "csv_reg":
                            image, paths, info = generate_csv_regression_paths(
                                csv_text=data.get("csv_text", ""),
                                degree=int(data.get("degree", 1)),
                            )
                            summary = f"CSV Regression ({info['points']} pts): {info['label']}."
                        elif kind == "poster":
                            image, paths, info = compose_poster_page_paths(
                                title_text=data.get("title", "FAST ISB\nGROUP 11"),
                                subtitle_text=data.get(
                                    "subtitle", "Arqam - Hammad - Ali\nM. Abdullah - Haider Ali"
                                ),
                            )
                            summary = f"Page Composer poster ready: {info['stroke_count']} strokes."
                        elif kind == "svg_gcode":
                            raw_txt = data.get("text", "")
                            if (
                                data.get("file_name", "").lower().endswith(".svg")
                                or "<svg" in raw_txt.lower()
                            ):
                                image, paths, info = parse_svg_to_paths(raw_txt)
                                opt_stats = info["opt_stats"]
                                summary = f"SVG imported: {info['stroke_count']} direct single-line vector strokes."
                            else:
                                image, paths, audit = parse_gcode_to_paths_and_audit(raw_txt)
                                verdict = (
                                    "SAFE"
                                    if audit["safe"]
                                    else f"WARNINGS ({audit['negative_moves']} neg, {audit['out_of_bounds_moves']} OOB)"
                                )
                                summary = (
                                    f"G-code audit: {verdict} | {audit['stroke_count']} strokes."
                                )
                        elif kind == "ttt_grid":
                            paths = ttt_grid_paths()
                            image = ttt_render_board_image([""] * 9)
                            summary = "Tic-Tac-Toe 3x3 grid ready! Download or Save to UGS_Ready."
                        elif kind == "ttt_turn":
                            board = list(data.get("board", [""] * 9))
                            if len(board) != 9:
                                raise ValueError("Invalid Tic-Tac-Toe board.")
                            human_cell = int(data.get("human_cell", -1))
                            if 0 <= human_cell <= 8:
                                if board[human_cell] != "":
                                    raise ValueError("Square is already occupied.")
                                board[human_cell] = "X"
                            winner, win_line = ttt_check_winner(board)
                            if winner:
                                self._send_json(
                                    200,
                                    {
                                        "board": board,
                                        "game_over": True,
                                        "win_line": list(win_line) if win_line else None,
                                        "summary": (
                                            "You win!" if winner == "X" else "Game ended in a Draw!"
                                        ),
                                        "job_id": None,
                                        "strokes_mm": [],
                                    },
                                )
                                return
                            ai_cell = ttt_best_move(board, "O", "X")
                            if ai_cell is None:
                                self._send_json(
                                    200,
                                    {
                                        "board": board,
                                        "game_over": True,
                                        "win_line": None,
                                        "summary": "Board full — Draw!",
                                        "job_id": None,
                                        "strokes_mm": [],
                                    },
                                )
                                return
                            board[ai_cell] = "O"
                            winner, win_line = ttt_check_winner(board)
                            paths = ttt_mark_paths(ai_cell, "O")
                            image = ttt_render_board_image(board, highlight_cell=ai_cell)
                            file_name = f"ttt_move_O_cell_{ai_cell + 1}"
                            end_msg = (
                                " and WON!"
                                if winner == "O"
                                else (" (Draw)" if winner == "Draw" else "")
                            )
                            summary = f"Minimax AI played O at cell {ai_cell + 1}{end_msg}. Ready to plot!"
                            metrics = estimate_job_metrics(
                                paths,
                                image.shape,
                                width_mm,
                                height_mm,
                                margin_mm,
                                feed,
                                offset_x,
                                offset_y,
                            )
                            code_pen, _ = generate_gcode(
                                paths,
                                image.shape,
                                width_mm,
                                height_mm,
                                margin_mm,
                                feed,
                                offset_x,
                                offset_y,
                                True,
                            )
                            code_preview, _ = generate_gcode(
                                paths,
                                image.shape,
                                width_mm,
                                height_mm,
                                margin_mm,
                                feed,
                                offset_x,
                                offset_y,
                                False,
                            )
                            job_id = uuid.uuid4().hex[:12]
                            with server_ref.lock:
                                if len(server_ref.jobs) >= 12:
                                    server_ref.jobs.pop(next(iter(server_ref.jobs)))
                                server_ref.jobs[job_id] = {
                                    "code_pen": code_pen,
                                    "code_preview": code_preview,
                                    "name": file_name,
                                }
                            strokes_mm = metrics.pop("strokes")
                            self._send_json(
                                200,
                                {
                                    "job_id": job_id,
                                    "summary": summary,
                                    "metrics": metrics,
                                    "strokes_mm": strokes_mm,
                                    "board": board,
                                    "game_over": bool(winner),
                                    "win_line": list(win_line) if win_line else None,
                                },
                            )
                            return
                        else:
                            raise ValueError(f"Unsupported input kind: {kind}")

                        metrics = estimate_job_metrics(
                            paths,
                            image.shape,
                            width_mm,
                            height_mm,
                            margin_mm,
                            feed,
                            offset_x,
                            offset_y,
                            opt_stats=opt_stats,
                        )
                        code_pen, _ = generate_gcode(
                            paths,
                            image.shape,
                            width_mm,
                            height_mm,
                            margin_mm,
                            feed,
                            offset_x,
                            offset_y,
                            with_pen_control=True,
                        )
                        code_preview, _ = generate_gcode(
                            paths,
                            image.shape,
                            width_mm,
                            height_mm,
                            margin_mm,
                            feed,
                            offset_x,
                            offset_y,
                            with_pen_control=False,
                        )
                        job_id = uuid.uuid4().hex[:12]
                        with server_ref.lock:
                            if len(server_ref.jobs) >= 12:
                                server_ref.jobs.pop(next(iter(server_ref.jobs)))
                            server_ref.jobs[job_id] = {
                                "code_pen": code_pen,
                                "code_preview": code_preview,
                                "name": file_name,
                            }

                        strokes_mm = metrics.pop("strokes")
                        self._send_json(
                            200,
                            {
                                "job_id": job_id,
                                "summary": summary,
                                "metrics": metrics,
                                "strokes_mm": strokes_mm,
                            },
                        )
                    except Exception as exc:
                        self._send_json(400, {"error": str(exc)})
                    return

                if parsed.path == "/api/ugs_handoff":
                    try:
                        job_id = data.get("job_id", "")
                        with server_ref.lock:
                            job = server_ref.jobs.get(job_id)
                        if not job:
                            raise ValueError("Job not found. Process again.")
                        saved = save_to_ugs_handoff(job["code_pen"], job["name"])
                        self._send_json(200, {"filename": saved.name, "path": str(saved)})
                    except Exception as exc:
                        self._send_json(400, {"error": str(exc)})
                    return

                self._send_json(404, {"error": "Not found"})

        self.httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()
        return self.urls()

    def urls(self):
        lan = get_lan_ip()
        return f"http://127.0.0.1:{self.port}", f"http://{lan}:{self.port}"

    def stop(self):
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None


class GRBLDiagnostics:
    """Read-only serial diagnostics ($I and $$ only); no motion or EEPROM writes."""

    def __init__(self, parent):
        if not PYSERIAL_AVAILABLE:
            messagebox.showerror(
                "PySerial missing",
                "Install pyserial to use Arduino Diagnostics: pip install pyserial",
                parent=parent,
            )
            return
        self.window = tk.Toplevel(parent)
        self.window.title("Arduino GRBL diagnostics - READ ONLY")
        self.window.geometry("780x610")
        self.window.minsize(560, 450)
        self.messages = queue.Queue()
        self.busy = False
        self.cancelled = threading.Event()
        self.window.protocol("WM_DELETE_WINDOW", self.on_close)

        outer = ttk.Frame(self.window, padding=14)
        outer.pack(fill="both", expand=True)
        ttk.Label(
            outer, text="Arduino Uno / GRBL read-only diagnostics", font=("Segoe UI", 15, "bold")
        ).pack(anchor="w")
        ttk.Label(
            outer,
            text=(
                "Reads $I and $$ only. Does NOT change settings or command X/Y/servo. "
                "Opening COM may reset the Arduino and move the servo."
            ),
            foreground="#a45300",
            wraplength=720,
            justify="left",
        ).pack(anchor="w", pady=(4, 12))

        controls = ttk.Frame(outer)
        controls.pack(fill="x", pady=(0, 8))
        ttk.Label(controls, text="Serial port:").pack(side="left")
        self.port_name = tk.StringVar()
        self.port_select = ttk.Combobox(
            controls, textvariable=self.port_name, width=35, state="readonly"
        )
        self.port_select.pack(side="left", padx=6)
        self.refresh_button = ttk.Button(controls, text="Refresh ports", command=self.refresh_ports)
        self.refresh_button.pack(side="left", padx=4)
        self.read_button = ttk.Button(controls, text="Read $I + $$", command=self.start_read)
        self.read_button.pack(side="left", padx=4)

        log_area = ttk.Frame(outer)
        log_area.pack(fill="both", expand=True)
        self.log = tk.Text(log_area, wrap="none", state="disabled", font=("Consolas", 10))
        yscroll = ttk.Scrollbar(log_area, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=yscroll.set)
        self.log.pack(side="left", fill="both", expand=True)
        yscroll.pack(side="right", fill="y")
        self.state = tk.StringVar(value="Ready to read. No port opened.")
        ttk.Label(outer, textvariable=self.state).pack(anchor="w", pady=(8, 0))
        self.refresh_ports()
        self.window.after(100, self.poll_results)

    def on_close(self):
        self.cancelled.set()
        self.window.destroy()

    def log_line(self, line):
        self.log.configure(state="normal")
        self.log.insert("end", line + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def refresh_ports(self):
        ports = list(list_ports.comports())
        self.ports = {f"{p.device} - {p.description}": p.device for p in ports}
        choices = list(self.ports)
        self.port_select["values"] = choices
        if self.port_name.get() not in choices:
            preferred = next((p for p in choices if "USB" in p.upper()), None)
            self.port_name.set(preferred or (choices[0] if choices else ""))
        if not choices:
            self.state.set("No COM ports found. Connect Arduino USB and refresh.")

    def start_read(self):
        if self.busy:
            return
        port = self.ports.get(self.port_name.get())
        if not port:
            messagebox.showwarning("Select port", "Select a COM port first.", parent=self.window)
            return
        confirmed = messagebox.askokcancel(
            "Read-only serial connection",
            f"Read GRBL information from {port}?\n\n"
            "Close UGS first and keep the servo linkage clear. Only $I and $$ will be sent.",
            parent=self.window,
        )
        if not confirmed:
            return
        self.cancelled.clear()
        self.busy = True
        self.read_button.configure(state="disabled")
        self.refresh_button.configure(state="disabled")
        self.port_select.configure(state="disabled")
        self.state.set(f"Reading from {port} at 115200 baud...")
        self.log_line(f"Connecting to {port} (read-only queries)...")
        threading.Thread(target=self.read_worker, args=(port,), daemon=True).start()

    def _choose_backup_path(self):
        filename = f"grbl_backup_{datetime.now():%Y%m%d_%H%M%S}.txt"
        for folder in (GRBL_BACKUP_DIR, Path.home() / "GRBL_Backups"):
            try:
                folder.mkdir(parents=True, exist_ok=True)
                return folder / filename
            except OSError:
                continue
        return Path.cwd() / filename

    def read_worker(self, port):
        results = []
        try:
            with serial.Serial(port, 115200, timeout=0.4, write_timeout=2) as conn:
                for _ in range(25):
                    if self.cancelled.is_set():
                        return
                    time.sleep(0.1)
                conn.reset_input_buffer()
                for cmd in ("$I", "$$"):
                    if self.cancelled.is_set():
                        return
                    self.messages.put(("line", f"Sending {cmd}"))
                    conn.write((cmd + "\n").encode("ascii"))
                    received = []
                    deadline = time.monotonic() + 9
                    finished = False
                    while time.monotonic() < deadline:
                        if self.cancelled.is_set():
                            return
                        line = conn.readline().decode("utf-8", errors="replace").strip()
                        if not line:
                            continue
                        self.messages.put(("line", line))
                        received.append(line)
                        if line == "ok":
                            finished = True
                            break
                        if line.startswith("error:") or line.startswith("ALARM:"):
                            break
                    if not finished:
                        raise RuntimeError(f"Incomplete response to {cmd}. No backup saved.")
                    if cmd == "$I" and not any(l.startswith("[VER:") for l in received):
                        raise RuntimeError("GRBL version not returned; verify COM port.")
                    if cmd == "$$" and not any(l.startswith("$100=") for l in received):
                        raise RuntimeError("GRBL settings not returned; backup not saved.")
                    results.append((cmd, received))
            if self.cancelled.is_set():
                return
            backup = self._choose_backup_path()
            text_output = "Read-only GRBL configuration backup\n"
            text_output += "Only $I and $$ were issued; EEPROM was not changed.\n\n"
            for cmd, lines in results:
                text_output += f"Command: {cmd}\n" + "\n".join(lines) + "\n\n"
            backup.write_text(text_output, encoding="utf-8")
            self.messages.put(("done", f"Complete. Backup saved: {backup}"))
        except (serial.SerialException, OSError, RuntimeError) as exc:
            if not self.cancelled.is_set():
                self.messages.put(("error", str(exc)))

    def poll_results(self):
        if not self.window.winfo_exists():
            return
        try:
            while True:
                kind, value = self.messages.get_nowait()
                self.log_line(value)
                if kind != "line":
                    self.state.set(value)
                    self.busy = False
                    self.read_button.configure(state="normal")
                    self.refresh_button.configure(state="normal")
                    self.port_select.configure(state="readonly")
        except queue.Empty:
            pass
        self.window.after(100, self.poll_results)


SKETCH_WIDTH = 760
SKETCH_HEIGHT = 530


def sketch_shape_points(tool, start, end):
    x1, y1 = start
    x2, y2 = end
    if tool == "Line":
        return [(x1, y1), (x2, y2)]
    if tool == "Rectangle":
        return [(x1, y1), (x2, y1), (x2, y2), (x1, y2), (x1, y1)]
    if tool == "Ellipse":
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        rx, ry = abs(x2 - x1) / 2, abs(y2 - y1) / 2
        count = 96
        points = [
            (
                cx + rx * math.cos(2 * math.pi * k / count),
                cy + ry * math.sin(2 * math.pi * k / count),
            )
            for k in range(count)
        ]
        return points + [points[0]]
    raise ValueError("Unknown drawing tool.")


def clean_sketch_stroke(points, epsilon=1.1):
    clean = []
    for x, y in points:
        x = max(0.0, min(float(x), float(SKETCH_WIDTH - 1)))
        y = max(0.0, min(float(y), float(SKETCH_HEIGHT - 1)))
        if not clean or math.hypot(clean[-1][0] - x, clean[-1][1] - y) > 0.7:
            clean.append((x, y))
    if len(clean) < 2:
        return []
    is_closed = len(clean) >= 4 and math.dist(clean[0], clean[-1]) < 1.0
    pts = np.array(clean, dtype=np.float32).reshape(-1, 1, 2)
    approx = cv2.approxPolyDP(pts, epsilon, is_closed).reshape(-1, 2)
    output = [tuple(float(v) for v in point) for point in approx]
    if is_closed and len(output) >= 3 and output[0] != output[-1]:
        output.append(output[0])
    return output if len(output) >= 2 else []


def sketch_to_image(paths):
    picture = np.full((SKETCH_HEIGHT, SKETCH_WIDTH, 3), 255, dtype=np.uint8)
    for path in paths:
        pts = np.rint(np.array(path, dtype=np.float32)).astype(np.int32)
        if len(pts) >= 2:
            cv2.polylines(picture, [pts], False, (0, 0, 0), 2, cv2.LINE_AA)
    return picture


class HandDrawingPad:
    def __init__(self, parent, on_accept, existing=None):
        self.on_accept = on_accept
        self.window = tk.Toplevel(parent)
        self.window.title("CNC Drawing Pad - design only (no machine motion)")
        self.window.geometry("900x660")
        self.window.minsize(700, 440)
        self.window.transient(parent)
        self.tool = tk.StringVar(value="Pencil")
        self.strokes = [list(stroke) for stroke in (existing or [])]
        self.current = []
        self.start = None
        self.preview_id = None
        self.status = tk.StringVar(value="Draw with the mouse; nothing is sent to the Arduino.")

        ttk.Label(self.window, text="Freehand CNC Drawing Pad", font=("Segoe UI", 17, "bold")).pack(
            side="top", pady=(8, 2)
        )
        ttk.Label(
            self.window,
            text="Pencil = drag | Shapes = drag corners | Each stroke is one pen-down path",
            foreground="#795000",
        ).pack(side="top", pady=(0, 5))
        toolbar = ttk.Frame(self.window)
        toolbar.pack(side="top", pady=4)
        for name in ("Pencil", "Line", "Rectangle", "Ellipse"):
            ttk.Radiobutton(toolbar, text=name, variable=self.tool, value=name).pack(
                side="left", padx=5
            )
        ttk.Button(toolbar, text="Undo", command=self.undo).pack(side="left", padx=7)
        ttk.Button(toolbar, text="Clear", command=self.clear).pack(side="left", padx=4)

        ttk.Label(self.window, textvariable=self.status, wraplength=800).pack(
            side="bottom", fill="x", padx=18, pady=(2, 5)
        )
        controls = ttk.Frame(self.window)
        controls.pack(side="bottom", fill="x", padx=18, pady=(5, 3))
        ttk.Button(controls, text="Save SVG (UGS Designer)", command=self.save_svg).pack(
            side="left", padx=5
        )
        ttk.Button(controls, text="Use This Drawing in CNC Studio", command=self.apply).pack(
            side="right", padx=5
        )
        ttk.Button(controls, text="Cancel", command=self.window.destroy).pack(side="right", padx=5)

        drawing_area = ttk.Frame(self.window)
        drawing_area.pack(side="top", fill="both", expand=True, padx=12, pady=5)
        drawing_area.rowconfigure(0, weight=1)
        drawing_area.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(
            drawing_area,
            width=SKETCH_WIDTH,
            height=SKETCH_HEIGHT,
            background="white",
            borderwidth=1,
            relief="solid",
            highlightthickness=0,
            cursor="crosshair",
            scrollregion=(0, 0, SKETCH_WIDTH, SKETCH_HEIGHT),
        )
        self.canvas.grid(row=0, column=0, sticky="nsew")
        y_scroll = ttk.Scrollbar(drawing_area, orient="vertical", command=self.canvas.yview)
        x_scroll = ttk.Scrollbar(drawing_area, orient="horizontal", command=self.canvas.xview)
        y_scroll.grid(row=0, column=1, sticky="ns")
        x_scroll.grid(row=1, column=0, sticky="ew")
        self.canvas.configure(yscrollcommand=y_scroll.set, xscrollcommand=x_scroll.set)
        self.canvas.bind(
            "<MouseWheel>",
            lambda e: (self.canvas.yview_scroll(-1 if e.delta > 0 else 1, "units"), "break")[1],
        )
        self.canvas.bind(
            "<Shift-MouseWheel>",
            lambda e: (self.canvas.xview_scroll(-1 if e.delta > 0 else 1, "units"), "break")[1],
        )
        self.canvas.bind("<ButtonPress-1>", self.mouse_down)
        self.canvas.bind("<B1-Motion>", self.mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self.mouse_up)
        self.redraw()

    def position(self, event):
        x = self.canvas.canvasx(event.x)
        y = self.canvas.canvasy(event.y)
        return (max(0, min(SKETCH_WIDTH - 1, x)), max(0, min(SKETCH_HEIGHT - 1, y)))

    def redraw(self):
        self.canvas.delete("all")
        for x in range(0, SKETCH_WIDTH, 50):
            self.canvas.create_line(x, 0, x, SKETCH_HEIGHT, fill="#f2f2f2")
        for y in range(0, SKETCH_HEIGHT, 50):
            self.canvas.create_line(0, y, SKETCH_WIDTH, y, fill="#f2f2f2")
        for path in self.strokes:
            self.draw_path(path)
        self.status.set(
            f"{len(self.strokes)} strokes recorded. Separate strokes use pen-UP travel."
        )

    def draw_path(self, points, color="#2563eb", tags=()):
        if len(points) < 2:
            return None
        coords = [v for pair in points for v in pair]
        return self.canvas.create_line(
            *coords, fill=color, width=2, capstyle="round", joinstyle="round", tags=tags
        )

    def mouse_down(self, event):
        point = self.position(event)
        self.start = point
        self.current = [point]
        self.preview_id = None

    def mouse_drag(self, event):
        if self.start is None:
            return
        point = self.position(event)
        if self.tool.get() == "Pencil":
            if math.dist(self.current[-1], point) >= 2.0:
                self.current.append(point)
                self.canvas.create_line(
                    *self.current[-2], *point, fill="#2563eb", width=2, capstyle="round"
                )
        else:
            if self.preview_id:
                self.canvas.delete(self.preview_id)
            shape = sketch_shape_points(self.tool.get(), self.start, point)
            self.preview_id = self.draw_path(shape, color="#2563eb")

    def mouse_up(self, event):
        if self.start is None:
            return
        finish = self.position(event)
        if self.tool.get() == "Pencil":
            if math.dist(self.current[-1], finish) > 0.7:
                self.current.append(finish)
            new_path = clean_sketch_stroke(self.current)
        else:
            new_path = clean_sketch_stroke(sketch_shape_points(self.tool.get(), self.start, finish))
        if new_path:
            self.strokes.append(new_path)
        self.start = None
        self.current = []
        self.preview_id = None
        self.redraw()

    def undo(self):
        if self.strokes:
            self.strokes.pop()
        self.redraw()

    def clear(self):
        if self.strokes and not messagebox.askyesno(
            "Clear canvas", "Remove every stroke?", parent=self.window
        ):
            return
        self.strokes.clear()
        self.redraw()

    def save_svg(self):
        if not self.strokes:
            messagebox.showwarning(
                "Empty drawing", "Draw something before saving SVG.", parent=self.window
            )
            return
        target = filedialog.asksaveasfilename(
            parent=self.window,
            defaultextension=".svg",
            initialfile="hand_drawing.svg",
            filetypes=[("SVG vector drawings", "*.svg")],
        )
        if not target:
            return
        parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {SKETCH_WIDTH} {SKETCH_HEIGHT}" '
            f'width="{SKETCH_WIDTH}" height="{SKETCH_HEIGHT}">',
            '  <g fill="none" stroke="black" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round">',
        ]
        for path in self.strokes:
            data = " ".join(
                ("M" if i == 0 else "L") + f"{x:.2f},{y:.2f}" for i, (x, y) in enumerate(path)
            )
            parts.append(f'    <path d="{data}" />')
        parts += ["  </g>", "</svg>"]
        Path(target).write_text("\n".join(parts) + "\n", encoding="utf-8")
        messagebox.showinfo("SVG saved", f"Saved vector drawing:\n{target}", parent=self.window)

    def apply(self):
        if not self.strokes:
            messagebox.showwarning(
                "Nothing to draw", "Draw at least one stroke first.", parent=self.window
            )
            return
        self.on_accept([list(stroke) for stroke in self.strokes])
        self.window.destroy()


TTT_CANVAS_SIZE = 300
TTT_WIN_LINES = [
    (0, 1, 2),
    (3, 4, 5),
    (6, 7, 8),
    (0, 3, 6),
    (1, 4, 7),
    (2, 5, 8),
    (0, 4, 8),
    (2, 4, 6),
]


def ttt_check_winner(board):
    for a, b, c in TTT_WIN_LINES:
        if board[a] and board[a] == board[b] == board[c]:
            return board[a], (a, b, c)
    if all(cell != "" for cell in board):
        return "Draw", None
    return None, None


def ttt_minimax(board, is_maximizing, ai_mark, human_mark, depth=0):
    winner, _ = ttt_check_winner(board)
    if winner == ai_mark:
        return 10 - depth
    if winner == human_mark:
        return depth - 10
    if winner == "Draw":
        return 0

    best = -999 if is_maximizing else 999
    for idx in range(9):
        if board[idx] == "":
            board[idx] = ai_mark if is_maximizing else human_mark
            score = ttt_minimax(board, not is_maximizing, ai_mark, human_mark, depth + 1)
            board[idx] = ""
            best = max(best, score) if is_maximizing else min(best, score)
    return best


def ttt_best_move(board, ai_mark="O", human_mark="X"):
    if all(cell == "" for cell in board):
        return 4
    best_score = -999
    best_idx = None
    for idx in range(9):
        if board[idx] == "":
            board[idx] = ai_mark
            score = ttt_minimax(board, False, ai_mark, human_mark, 0)
            board[idx] = ""
            if score > best_score:
                best_score = score
                best_idx = idx
    return best_idx


def ttt_grid_paths(size=TTT_CANVAS_SIZE):
    pad = 12.0
    step = (size - 2 * pad) / 3.0
    x1, x2 = pad + step, pad + 2 * step
    y1, y2 = pad + step, pad + 2 * step
    return [
        [(x1, pad), (x1, size - pad)],
        [(x2, pad), (x2, size - pad)],
        [(pad, y1), (size - pad, y1)],
        [(pad, y2), (size - pad, y2)],
    ]


def ttt_mark_paths(cell_index, mark, size=TTT_CANVAS_SIZE):
    pad = 12.0
    step = (size - 2 * pad) / 3.0
    row, col = divmod(cell_index, 3)
    cx = pad + (col + 0.5) * step
    cy = pad + (row + 0.5) * step
    r = step * 0.28
    if mark == "X":
        return [
            [(cx - r, cy - r), (cx + r, cy + r)],
            [(cx + r, cy - r), (cx - r, cy + r)],
        ]
    if mark == "O":
        segments = 36
        pts = [
            (
                cx + r * math.cos(2 * math.pi * k / segments),
                cy + r * math.sin(2 * math.pi * k / segments),
            )
            for k in range(segments)
        ]
        pts.append(pts[0])
        return [pts]
    raise ValueError(f"Unknown mark: {mark}")


def ttt_render_board_image(board, highlight_cell=None, size=TTT_CANVAS_SIZE):
    img = np.full((size, size, 3), 255, dtype=np.uint8)
    for stroke in ttt_grid_paths(size):
        pts = np.rint(np.array(stroke, dtype=np.float32)).astype(np.int32)
        cv2.polylines(img, [pts], False, (120, 120, 120), 2, lineType=cv2.LINE_AA)
    for idx, mark in enumerate(board):
        if not mark:
            continue
        color = (35, 96, 198) if idx == highlight_cell else (160, 160, 160)
        for stroke in ttt_mark_paths(idx, mark, size):
            pts = np.rint(np.array(stroke, dtype=np.float32)).astype(np.int32)
            cv2.polylines(img, [pts], False, color, 2, lineType=cv2.LINE_AA)
    return img


def strip_gcode_for_serial(gcode_text):
    commands = []
    for raw in gcode_text.splitlines():
        line = raw.split("(", 1)[0].strip()
        if line:
            commands.append(line)
    return commands


class GRBLStreamer:
    """Hardened USB serial streamer for Tic-Tac-Toe with GRBL handshake & Idle wait."""

    def __init__(self, baud=115200):
        self.baud = baud
        self.conn = None
        self.port = None
        self.busy = False
        self.stop_event = threading.Event()
        self.events = queue.Queue()

    @property
    def connected(self):
        return self.conn is not None and bool(getattr(self.conn, "is_open", False))

    def connect(self, port):
        if not PYSERIAL_AVAILABLE:
            raise RuntimeError("PySerial is not installed (pip install pyserial).")
        if self.connected:
            self.disconnect()
        try:
            conn = serial.Serial(port, self.baud, timeout=0.5, write_timeout=2)
        except (serial.SerialException, OSError) as exc:
            raise RuntimeError(
                f"Cannot open {port}: {exc}\nClose UGS or Arduino Serial Monitor first."
            ) from exc

        try:
            time.sleep(2.3)
            conn.reset_input_buffer()

            conn.write(b"$I\n")
            deadline = time.monotonic() + 4.0
            saw_ver = False
            while time.monotonic() < deadline:
                line = conn.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("[VER:") or "Grbl" in line:
                    saw_ver = True
                if line.lower() == "ok" and saw_ver:
                    break
            if not saw_ver:
                raise RuntimeError("No GRBL [VER:] response; check COM port and baud rate.")
            self.conn = conn
            self.port = port
        except Exception as exc:
            try:
                conn.close()
            except Exception:
                pass
            raise RuntimeError(f"GRBL handshake failed on {port}: {exc}") from exc

    def disconnect(self):
        self.stop_event.set()
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass
        self.conn = None
        self.port = None
        self.busy = False

    def send_immediate(self, command):
        if not self.connected:
            raise RuntimeError("Arduino is not connected.")
        if self.busy:
            raise RuntimeError("Plotter is currently busy.")
        self.conn.reset_input_buffer()
        self.conn.write((command.strip() + "\n").encode("ascii"))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            line = self.conn.readline().decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.lower() == "ok":
                return "ok"
            if line.startswith("error:") or line.startswith("ALARM:"):
                raise RuntimeError(f"GRBL rejected '{command}': {line}")
        raise RuntimeError(f"Timed out waiting for GRBL response to '{command}'.")

    def emergency_stop(self):
        """Decelerate with Feed Hold (!), soft-reset (0x18), unlock, and lift pen."""
        self.stop_event.set()
        if not self.connected:
            return
        try:
            self.conn.write(b"!")
            time.sleep(0.15)
            self.conn.write(b"\x18")
            time.sleep(0.9)
            self.conn.reset_input_buffer()
            self.conn.write(b"$X\n")
            time.sleep(0.1)
            self.conn.write((PEN_UP + "\n").encode("ascii"))
        except Exception:
            pass

    def _wait_until_idle(self, timeout_sec=30.0):
        """Poll GRBL real-time '?' status until motion buffer drains to <Idle>."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return
            try:
                self.conn.write(b"?")
                line = self.conn.readline().decode("utf-8", errors="replace").strip()
                if line.startswith("<Idle"):
                    return
            except Exception:
                return
            time.sleep(0.15)

    def start_stream(self, gcode_text, label="Job"):
        if not self.connected:
            raise RuntimeError("Connect to Arduino COM port first.")
        if self.busy:
            raise RuntimeError("Wait for the current plot to finish.")
        validate_gcode_program(gcode_text, with_pen_control=True)
        commands = strip_gcode_for_serial(gcode_text)
        if not commands:
            raise ValueError("Nothing to send (empty G-code).")
        self.stop_event.clear()
        self.busy = True
        threading.Thread(target=self._stream_worker, args=(commands, label), daemon=True).start()

    def _stream_worker(self, commands, label):
        total = len(commands)
        try:
            for idx, cmd in enumerate(commands, start=1):
                if self.stop_event.is_set():
                    self.events.put(("aborted", f"{label} stopped by user."))
                    return
                self.conn.write((cmd + "\n").encode("ascii"))
                deadline = time.monotonic() + 20.0
                got_ok = False
                while time.monotonic() < deadline:
                    if self.stop_event.is_set():
                        self.events.put(("aborted", f"{label} stopped by user."))
                        return
                    line = self.conn.readline().decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    if line.lower() == "ok":
                        got_ok = True
                        break
                    if line.startswith("error:") or line.startswith("ALARM:"):
                        try:
                            self.conn.write((PEN_UP + "\n").encode("ascii"))
                        except Exception:
                            pass
                        raise RuntimeError(f"GRBL {line} on command '{cmd}'")
                if not got_ok:
                    raise RuntimeError(f"GRBL timed out on '{cmd}' (step {idx}/{total}).")
                if idx == total or idx % 5 == 0:
                    self.events.put(("progress", f"{label}: {idx}/{total} commands"))

            self.events.put(("progress", f"{label}: waiting for motion to settle..."))
            self._wait_until_idle(timeout_sec=25.0)
            self.events.put(("done", f"{label} finished ({total} commands)."))
        except (serial.SerialException, OSError, RuntimeError) as exc:
            self.events.put(("error", str(exc)))
        finally:
            self.busy = False


class TicTacToeWindow:
    """Camera-free Human vs. Minimax AI Tic-Tac-Toe with hardened direct USB or UGS."""

    def __init__(self, parent, on_send_paths, get_settings):
        self.on_send_paths = on_send_paths
        self.get_settings = get_settings
        self.streamer = GRBLStreamer()
        self.ports = {}

        self.window = tk.Toplevel(parent)
        self.window.title("Tic-Tac-Toe vs Minimax AI (Offline AI + USB / UGS)")
        self.window.geometry("540x710")
        self.window.minsize(480, 620)
        self.window.transient(parent)
        self.window.protocol("WM_DELETE_WINDOW", self.on_close)

        self.board = [""] * 9
        self.human_mark = "X"
        self.ai_mark = "O"
        self.last_ai_cell = None
        self.game_over = False
        self.auto_plot = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar()
        self.usb_status = tk.StringVar(
            value=(
                "USB: Not connected (close UGS before connecting)"
                if PYSERIAL_AVAILABLE
                else "USB disabled (pyserial not installed); UGS buttons work."
            )
        )
        self.status = tk.StringVar(
            value="Offline Minimax AI ready. Connect Arduino to auto-plot, or use UGS buttons below."
        )

        outer = ttk.Frame(self.window, padding=14)
        outer.pack(fill="both", expand=True)

        ttk.Label(outer, text="Tic-Tac-Toe vs. Minimax AI", font=("Segoe UI", 16, "bold")).pack(
            anchor="w"
        )
        ttk.Label(
            outer,
            text="No camera or API needed: draw your X on paper, then click the matching square. "
            "Minimax searches all game states offline and plots O automatically.",
            foreground="#795000",
            wraplength=500,
            justify="left",
        ).pack(anchor="w", pady=(2, 8))

        usb_box = ttk.LabelFrame(
            outer, text="Direct Arduino USB (bypass UGS for this game)", padding=8
        )
        usb_box.pack(fill="x", pady=(0, 8))

        port_row = ttk.Frame(usb_box)
        port_row.pack(fill="x")
        self.port_combo = ttk.Combobox(
            port_row, textvariable=self.port_var, width=28, state="readonly"
        )
        self.port_combo.pack(side="left", padx=(0, 4))
        self.refresh_btn = ttk.Button(
            port_row,
            text="Refresh",
            command=self.refresh_ports,
            state="normal" if PYSERIAL_AVAILABLE else "disabled",
        )
        self.refresh_btn.pack(side="left", padx=2)
        self.connect_btn = ttk.Button(
            port_row,
            text="Connect",
            command=self.toggle_connection,
            state="normal" if PYSERIAL_AVAILABLE else "disabled",
        )
        self.connect_btn.pack(side="left", padx=2)

        cmd_row = ttk.Frame(usb_box)
        cmd_row.pack(fill="x", pady=(6, 2))
        self.zero_btn = ttk.Button(
            cmd_row, text="Set (0,0) Here", command=self.set_work_zero, state="disabled"
        )
        self.zero_btn.pack(side="left", padx=(0, 4))
        self.unlock_btn = ttk.Button(
            cmd_row, text="Unlock ($X)", command=self.unlock_grbl, state="disabled"
        )
        self.unlock_btn.pack(side="left", padx=4)
        self.stop_btn = tk.Button(
            cmd_row,
            text="STOP",
            bg="#dc2626",
            fg="white",
            font=("Segoe UI", 9, "bold"),
            command=self.emergency_stop,
            state="disabled",
        )
        self.stop_btn.pack(side="right")

        ttk.Checkbutton(
            usb_box,
            text="Auto-plot AI move directly to Arduino after my click",
            variable=self.auto_plot,
        ).pack(anchor="w", pady=(4, 0))
        ttk.Label(usb_box, textvariable=self.usb_status, foreground="#165d82", wraplength=490).pack(
            anchor="w", pady=(2, 0)
        )

        grid_frame = ttk.Frame(outer)
        grid_frame.pack(pady=6)
        self.buttons = []
        for idx in range(9):
            r, c = divmod(idx, 3)
            btn = tk.Button(
                grid_frame,
                text="",
                width=5,
                height=2,
                font=("Segoe UI", 20, "bold"),
                command=lambda i=idx: self.on_cell_click(i),
            )
            btn.grid(row=r, column=c, padx=4, pady=4)
            self.buttons.append(btn)

        ttk.Label(
            outer, textvariable=self.status, foreground="#165d82", wraplength=500, justify="left"
        ).pack(anchor="w", pady=(4, 8))

        actions = ttk.Frame(outer)
        actions.pack(fill="x", pady=2)
        self.plot_grid_btn = ttk.Button(
            actions,
            text="1. Plot Empty Grid Now (USB) / Send to Studio",
            command=self.handle_empty_grid,
        )
        self.plot_grid_btn.pack(fill="x", pady=2)
        self.send_move_btn = ttk.Button(
            actions,
            text="2. Plot / Send Last AI Move",
            command=self.handle_last_ai_move,
            state="disabled",
        )
        self.send_move_btn.pack(fill="x", pady=2)
        self.full_board_btn = ttk.Button(
            actions,
            text="Send Full Board to Studio (UGS)",
            command=self.send_full_board,
        )
        self.full_board_btn.pack(fill="x", pady=2)

        bottom = ttk.Frame(outer)
        bottom.pack(fill="x", pady=(8, 0))
        self.new_btn = ttk.Button(bottom, text="New Game", command=self.reset_game)
        self.new_btn.pack(side="left", padx=(0, 6))
        self.ai_first_btn = ttk.Button(bottom, text="Let AI Go First", command=self.ai_first)
        self.ai_first_btn.pack(side="left")
        ttk.Button(bottom, text="Close", command=self.on_close).pack(side="right")

        if PYSERIAL_AVAILABLE:
            self.refresh_ports()
        self.window.after(80, self.poll_usb_events)

    def refresh_ports(self):
        if not PYSERIAL_AVAILABLE:
            return
        ports = list(list_ports.comports())
        self.ports = {f"{p.device} - {p.description}": p.device for p in ports}
        choices = list(self.ports)
        self.port_combo["values"] = choices
        if self.port_var.get() not in choices:
            preferred = next(
                (p for p in choices if "USB" in p.upper() or "CH340" in p.upper()), None
            )
            self.port_var.set(preferred or (choices[0] if choices else ""))
        if not choices and not self.streamer.connected:
            self.usb_status.set("USB: No COM ports found. Plug in Arduino and click Refresh.")

    def set_controls_busy(self, busy):
        state = "disabled" if busy else "normal"
        for btn in self.buttons:
            btn.configure(state=state)
        self.plot_grid_btn.configure(state=state)
        self.new_btn.configure(state=state)
        self.ai_first_btn.configure(state=state)
        if not busy and self.last_ai_cell is not None:
            self.send_move_btn.configure(state="normal")
        elif busy:
            self.send_move_btn.configure(state="disabled")
        if self.streamer.connected:
            self.zero_btn.configure(state=state)
            self.unlock_btn.configure(state=state)
            self.connect_btn.configure(state=state)

    def toggle_connection(self):
        if self.streamer.connected:
            self.streamer.disconnect()
            self.connect_btn.configure(text="Connect")
            self.port_combo.configure(state="readonly")
            self.refresh_btn.configure(state="normal")
            self.zero_btn.configure(state="disabled")
            self.unlock_btn.configure(state="disabled")
            self.stop_btn.configure(state="disabled")
            self.usb_status.set("USB: Disconnected.")
            return

        port = self.ports.get(self.port_var.get())
        if not port:
            messagebox.showwarning(
                "Select port", "Select an Arduino COM port first.", parent=self.window
            )
            return
        ok = messagebox.askokcancel(
            "Connect Arduino for Direct Plotting",
            f"Connect to {port} at 115200 baud (with GRBL $I verification)?\n\n"
            "Make sure UGS is closed, paper is taped down, the pen is at (0,0), "
            f"and {PEN_UP} (pen up) is safe for your servo.",
            parent=self.window,
        )
        if not ok:
            return
        try:
            self.usb_status.set(f"USB: Connecting and verifying GRBL on {port}...")
            self.window.update_idletasks()
            self.streamer.connect(port)
            self.connect_btn.configure(text="Disconnect")
            self.port_combo.configure(state="disabled")
            self.refresh_btn.configure(state="disabled")
            self.zero_btn.configure(state="normal")
            self.unlock_btn.configure(state="normal")
            self.stop_btn.configure(state="normal")
            self.usb_status.set(f"USB: GRBL verified on {port} (ready for auto-plotting)")
        except RuntimeError as exc:
            self.usb_status.set("USB: Connection failed.")
            messagebox.showerror("USB Connection Error", str(exc), parent=self.window)

    def set_work_zero(self):
        try:
            self.streamer.send_immediate(PEN_UP)
            self.streamer.send_immediate("G92 X0 Y0")
            self.usb_status.set(
                f"USB: Work zero (0,0) set at current pen position on {self.streamer.port}."
            )
        except RuntimeError as exc:
            messagebox.showerror("GRBL Error", str(exc), parent=self.window)

    def unlock_grbl(self):
        try:
            self.streamer.send_immediate("$X")
            self.usb_status.set(f"USB: Unlocked ($X) on {self.streamer.port}.")
        except RuntimeError as exc:
            messagebox.showerror("GRBL Error", str(exc), parent=self.window)

    def emergency_stop(self):
        self.streamer.emergency_stop()
        self.usb_status.set("USB: EMERGENCY STOP sent (Feed Hold -> Reset -> Unlock -> Pen UP).")
        self.status.set(
            "Plot stopped. Soft-reset clears G92 (0,0) — re-zero before plotting again."
        )

    def poll_usb_events(self):
        if not self.window.winfo_exists():
            return
        try:
            while True:
                kind, msg = self.streamer.events.get_nowait()
                if kind == "progress":
                    self.usb_status.set(f"USB: {msg}")
                elif kind in ("done", "aborted"):
                    self.usb_status.set(f"USB: {msg}")
                    self.set_controls_busy(False)
                elif kind == "error":
                    self.usb_status.set(f"USB Error: {msg}")
                    self.set_controls_busy(False)
                    messagebox.showerror("Plotter Error", msg, parent=self.window)
        except queue.Empty:
            pass
        self.window.after(80, self.poll_usb_events)

    def _build_cell_gcode(self, paths):
        width, height, margin, offset_x, offset_y, feed = self.get_settings()
        img = np.full((TTT_CANVAS_SIZE, TTT_CANVAS_SIZE, 3), 255, dtype=np.uint8)
        code, _ = generate_gcode(
            paths,
            img.shape,
            width,
            height,
            margin,
            feed,
            offset_x,
            offset_y,
            with_pen_control=True,
        )
        return code

    def _stream_or_send(self, paths, preview_img, description, stem):
        self.on_send_paths(paths, preview_img, description, stem)
        if self.streamer.connected and self.auto_plot.get():
            try:
                gcode = self._build_cell_gcode(paths)
                self.set_controls_busy(True)
                self.usb_status.set(f"USB: Streaming {description}...")
                self.streamer.start_stream(gcode, label=description)
            except (ValueError, RuntimeError) as exc:
                self.set_controls_busy(False)
                messagebox.showerror("Auto-Plot Blocked", str(exc), parent=self.window)

    def refresh_board_ui(self, win_line=None):
        for idx, btn in enumerate(self.buttons):
            val = self.board[idx]
            fg = "#1d4ed8" if val == "X" else "#b91c1c" if val == "O" else "#111827"
            bg = (
                "#dcfce7"
                if win_line and idx in win_line
                else ("#dbeafe" if idx == self.last_ai_cell else "SystemButtonFace")
            )
            btn.configure(text=val, fg=fg, bg=bg)

    def reset_game(self):
        if self.streamer.busy:
            return
        self.board = [""] * 9
        self.last_ai_cell = None
        self.game_over = False
        self.send_move_btn.configure(state="disabled")
        self.refresh_board_ui()
        self.status.set("New game started. Your turn (X): draw on paper, then click a square.")

    def ai_first(self):
        if self.streamer.busy:
            return
        self.reset_game()
        move = ttt_best_move(self.board, self.ai_mark, self.human_mark)
        if move is not None:
            self.board[move] = self.ai_mark
            self.last_ai_cell = move
            self.send_move_btn.configure(state="normal")
            self.refresh_board_ui()
            self.status.set(f"Minimax AI played O at cell {move + 1}.")
            if self.streamer.connected and self.auto_plot.get():
                self.handle_last_ai_move()

    def on_cell_click(self, idx):
        if self.streamer.busy or self.game_over or self.board[idx] != "":
            return
        self.board[idx] = self.human_mark
        winner, win_line = ttt_check_winner(self.board)
        if winner:
            self.game_over = True
            self.refresh_board_ui(win_line)
            self.status.set("You win!" if winner == self.human_mark else "It's a draw!")
            return

        ai_idx = ttt_best_move(self.board, self.ai_mark, self.human_mark)
        if ai_idx is not None:
            self.board[ai_idx] = self.ai_mark
            self.last_ai_cell = ai_idx
            self.send_move_btn.configure(state="normal")

        winner, win_line = ttt_check_winner(self.board)
        self.refresh_board_ui(win_line)
        if winner == self.ai_mark:
            self.game_over = True
            self.status.set(f"Minimax AI played O at cell {ai_idx + 1} and WON!")
        elif winner == "Draw":
            self.game_over = True
            self.status.set(f"Minimax AI played O at cell {ai_idx + 1}. Game ended in a Draw.")
        else:
            self.status.set(f"Minimax AI played O at cell {ai_idx + 1}.")

        if ai_idx is not None and self.streamer.connected and self.auto_plot.get():
            self.handle_last_ai_move()

    def handle_empty_grid(self):
        paths = ttt_grid_paths()
        img = ttt_render_board_image([""] * 9)
        self._stream_or_send(paths, img, "Empty 3x3 Grid", "ttt_grid")

    def handle_last_ai_move(self):
        if self.last_ai_cell is None:
            messagebox.showinfo(
                "No AI move", "Play a turn first so the AI has a move to plot.", parent=self.window
            )
            return
        paths = ttt_mark_paths(self.last_ai_cell, self.ai_mark)
        img = ttt_render_board_image(self.board, highlight_cell=self.last_ai_cell)
        self._stream_or_send(
            paths,
            img,
            f"AI move ({self.ai_mark} in cell {self.last_ai_cell + 1})",
            f"ttt_move_{self.last_ai_cell + 1}",
        )

    def send_full_board(self):
        paths = list(ttt_grid_paths())
        for idx, mark in enumerate(self.board):
            if mark:
                paths.extend(ttt_mark_paths(idx, mark))
        img = ttt_render_board_image(self.board, highlight_cell=self.last_ai_cell)
        self.on_send_paths(paths, img, "Tic-Tac-Toe full board", "ttt_full_board")

    def on_close(self):
        self.streamer.disconnect()
        self.window.destroy()


class ToolpathSimulatorWindow:
    """Interactive stroke-by-stroke simulator on the physical 230 x 190 mm bed."""

    def __init__(self, parent, metrics):
        self.strokes = metrics["strokes"]
        self.metrics = metrics
        self.n = len(self.strokes)
        self.current_idx = self.n
        self.playing = False
        self.after_id = None

        self.window = tk.Toplevel(parent)
        self.window.title("Animated Toolpath Simulator — Physical 230 x 190 mm Bed")
        self.window.geometry("920x740")
        self.window.minsize(680, 560)
        self.window.protocol("WM_DELETE_WINDOW", self.on_close)

        summary = (
            f"Est. Time: {metrics['duration_label']}  |  "
            f"Strokes: {metrics['stroke_count']}  |  "
            f"Draw: {metrics['draw_distance_mm']} mm  |  "
            f"Pen-Up Travel: {metrics['travel_distance_mm']} mm  |  "
            f"Servo Wait: {metrics['servo_wait_seconds']} s"
        )
        ttk.Label(
            self.window,
            text=summary,
            font=("Segoe UI", 10, "bold"),
            foreground="#165d82",
            padding=(10, 8),
        ).pack(side="top", fill="x")

        controls = ttk.Frame(self.window, padding=(10, 4))
        controls.pack(side="bottom", fill="x")
        self.play_btn = ttk.Button(controls, text="Play", width=8, command=self.toggle_play)
        self.play_btn.pack(side="left", padx=4)
        ttk.Button(controls, text="Reset", width=7, command=self.reset).pack(side="left", padx=4)
        ttk.Label(controls, text="Speed:").pack(side="left", padx=(8, 2))
        self.speed_var = tk.StringVar(value="2x")
        ttk.Combobox(
            controls,
            textvariable=self.speed_var,
            values=["1x", "2x", "5x", "10x"],
            width=5,
            state="readonly",
        ).pack(side="left", padx=2)

        self.slider_var = tk.IntVar(value=self.n)
        self.slider = ttk.Scale(
            controls,
            from_=0,
            to=max(1, self.n),
            orient="horizontal",
            variable=self.slider_var,
            command=self.on_scrub,
        )
        self.slider.pack(side="left", fill="x", expand=True, padx=10)

        self.info_var = tk.StringVar()
        ttk.Label(self.window, textvariable=self.info_var, padding=(10, 4)).pack(
            side="bottom", fill="x"
        )

        self.canvas = tk.Canvas(
            self.window, background="white", highlightthickness=1, highlightbackground="#cbd5e1"
        )
        self.canvas.pack(side="top", fill="both", expand=True, padx=10, pady=6)
        self.canvas.bind("<Configure>", lambda _e: self.redraw())
        self.redraw()

    def on_close(self):
        self.stop_play()
        self.window.destroy()

    def stop_play(self):
        self.playing = False
        if self.after_id is not None:
            try:
                self.window.after_cancel(self.after_id)
            except Exception:
                pass
            self.after_id = None
        if self.window.winfo_exists():
            self.play_btn.config(text="Play")

    def toggle_play(self):
        if self.playing:
            self.stop_play()
            return
        if self.current_idx >= self.n:
            self.current_idx = 0
        self.playing = True
        self.play_btn.config(text="Pause")
        self.step()

    def reset(self):
        self.stop_play()
        self.current_idx = 0
        self.slider_var.set(0)
        self.redraw()

    def on_scrub(self, val):
        if self.playing:
            self.stop_play()
        self.current_idx = int(round(float(val)))
        self.redraw()

    def step(self):
        if not self.playing or not self.window.winfo_exists():
            return
        speed = int(self.speed_var.get().replace("x", ""))
        jump = max(1, speed // 2)
        self.current_idx = min(self.n, self.current_idx + jump)
        self.slider_var.set(self.current_idx)
        self.redraw()
        if self.current_idx >= self.n:
            self.stop_play()
        else:
            delay_ms = max(20, int(160 / speed))
            self.after_id = self.window.after(delay_ms, self.step)

    def redraw(self):
        self.canvas.delete("all")
        w = max(300, self.canvas.winfo_width())
        h = max(250, self.canvas.winfo_height())
        pad = 44
        scale = min((w - 2 * pad) / MAX_X_MM, (h - 2 * pad) / MAX_Y_MM)
        bx = (w - MAX_X_MM * scale) / 2.0
        by = (h - MAX_Y_MM * scale) / 2.0

        def tx(x_mm):
            return bx + x_mm * scale

        def ty(y_mm):
            return by + (MAX_Y_MM - y_mm) * scale

        for x in range(0, int(MAX_X_MM) + 1, 10):
            self.canvas.create_line(tx(x), ty(0), tx(x), ty(MAX_Y_MM), fill="#f1f5f9")
        for y in range(0, int(MAX_Y_MM) + 1, 10):
            self.canvas.create_line(tx(0), ty(y), tx(MAX_X_MM), ty(y), fill="#f1f5f9")

        self.canvas.create_rectangle(
            tx(0), ty(MAX_Y_MM), tx(MAX_X_MM), ty(0), outline="#334155", width=2
        )
        self.canvas.create_text(
            tx(0) + 4,
            ty(0) + 14,
            text="(0, 0) Work Zero",
            anchor="w",
            fill="#475569",
            font=("Segoe UI", 9),
        )
        self.canvas.create_text(
            tx(MAX_X_MM),
            ty(0) + 14,
            text="X = 230 mm",
            anchor="e",
            fill="#475569",
            font=("Segoe UI", 9),
        )
        self.canvas.create_text(
            tx(0) + 4,
            ty(MAX_Y_MM) - 12,
            text="Y = 190 mm",
            anchor="w",
            fill="#475569",
            font=("Segoe UI", 9),
        )

        for i in range(self.current_idx, self.n):
            coords = [v for x, y in self.strokes[i] for v in (tx(x), ty(y))]
            if len(coords) >= 4:
                self.canvas.create_line(*coords, fill="#e2e8f0", width=1)

        last = (0.0, 0.0)
        for i in range(min(self.current_idx, self.n)):
            pts = self.strokes[i]
            self.canvas.create_line(
                tx(last[0]),
                ty(last[1]),
                tx(pts[0][0]),
                ty(pts[0][1]),
                fill="#f59e0b",
                dash=(4, 4),
                width=1,
            )
            coords = [v for x, y in pts for v in (tx(x), ty(y))]
            is_active = i == self.current_idx - 1 and self.playing
            self.canvas.create_line(
                *coords,
                fill="#10b981" if is_active else "#1d4ed8",
                width=2.6 if is_active else 1.8,
                capstyle="round",
                joinstyle="round",
            )
            last = pts[-1]

        cx, cy = tx(last[0]), ty(last[1])
        self.canvas.create_oval(
            cx - 5, cy - 5, cx + 5, cy + 5, fill="#ef4444", outline="white", width=1
        )
        pen_state = f"PEN DOWN ({PEN_DOWN})" if self.playing else f"PEN UP ({PEN_UP})"
        self.info_var.set(
            f"Stroke {self.current_idx} / {self.n}  |  Pen: {pen_state}  |  "
            f"Head Position: X={last[0]:.1f} mm, Y={last[1]:.1f} mm  |  "
            "BLUE = draw, ORANGE = pen-up travel, RED = pen head"
        )


DP_BAUD = 115200
DP_PEN_DELAY = 0.3
DP_RX_BUFFER = 120
DP_WATCHDOG = 5.0
DP_STATUS_EVERY = 0.4
DP_SEARCH_BACK = 80
DP_ON_PATH_TOL = 0.35
DP_RETRY_WAIT = 2.0
DP_RESUME_DIR = Path(__file__).resolve().parent / "Plot_Resume"

DP_ERRORS = {
    1: "G-code letter with no number",
    2: "bad number format",
    3: "invalid $ statement",
    8: "not idle (machine busy)",
    9: "locked out by an alarm - unlock first",
    20: "unsupported or invalid G-code command",
    21: "two commands from the same group",
    22: "feed rate missing",
    23: "command needs an integer value",
    33: "invalid target position",
}


class PlotError(Exception):
    pass


class PauseRequest(Exception):
    """Raised inside the stream when the user asks to pause."""


class StopRequest(Exception):
    """Raised inside the stream when the user asks to stop."""


def dp_load_gcode_text(text):
    """-> list of (original line number, cleaned command)."""
    out = []
    for n, raw in enumerate(text.splitlines(), 1):
        s = re.sub(r"\(.*?\)", "", raw).split(";")[0].strip().upper().replace(" ", "")
        if s:
            out.append((n, s))
    return out


def dp_check_gcode(lines):
    """Refuse anything that could leave X 0..230 / Y 0..190."""
    for n, s in lines:
        if s.startswith("$"):
            raise PlotError(
                "line %d: '%s' is a GRBL setting, not allowed inside a plot file" % (n, s)
            )
        if re.search(r"G91(?!\.)", s):
            raise PlotError("line %d: relative mode G91 is not allowed (cannot verify limits)" % n)
        if re.search(r"G0*[23](?!\d)", s):
            raise PlotError("line %d: arcs G2/G3 are not allowed (cannot verify limits)" % n)
        if re.search(r"G20(?!\d)", s):
            raise PlotError("line %d: inch mode G20 is not allowed, use millimetres" % n)
        for axis, val in re.findall(r"([XY])([-+]?\d*\.?\d+)", s):
            v = float(val)
            top = MAX_X_MM if axis == "X" else MAX_Y_MM
            if v < 0 or v > top:
                raise PlotError(
                    "line %d: %s%g is outside the machine area (0..%g)" % (n, axis, v, top)
                )
    return len(lines)


def dp_fingerprint(lines):
    return hashlib.sha1("\n".join(s for _, s in lines).encode()).hexdigest()


def dp_analyze(lines):
    """Replay the file: for each line, where the pen is before/after it, pen state and feed."""
    x = y = 0.0
    down, feed = False, None
    out = []
    for n, s in lines:
        rec = dict(n=n, bx=x, by=y, bdown=down, bfeed=feed, move=False)
        m = re.search(r"M0*3(?!\d).*?S(\d+\.?\d*)", s)
        if m:
            down = float(m.group(1)) < (PEN_UP_S + PEN_DOWN_S) / 2
        f = re.search(r"F(\d+\.?\d*)", s)
        if f:
            feed = float(f.group(1))
        if re.search(r"G0*[01](?!\d)", s) and re.search(r"[XY]", s):
            for ax, val in re.findall(r"([XY])([-+]?\d*\.?\d+)", s):
                if ax == "X":
                    x = float(val)
                else:
                    y = float(val)
            rec["move"] = True
        rec.update(ax=x, ay=y)
        out.append(rec)
    return out


def dp_seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dp_find_resume_index(an, pos, ack_idx):
    """Index of the move line whose segment contains the last known pen position.
    The pen can never be ahead of the last acknowledged line, and the position report is a
    little old, so resuming at the START of that segment can only re-draw, never skip."""
    lo, hi = max(0, ack_idx - DP_SEARCH_BACK), min(len(an) - 1, ack_idx)
    cands = [
        (dp_seg_dist(pos[0], pos[1], a["bx"], a["by"], a["ax"], a["ay"]), i)
        for i, a in enumerate(an[lo : hi + 1], lo)
        if a["move"]
    ]
    if not cands:
        return max(0, ack_idx)
    best = min(d for d, _ in cands)
    return min(i for d, i in cands if d <= best + DP_ON_PATH_TOL)


def dp_resume_lines(an, lines, i):
    a = an[i]
    pre = [
        (0, "G21G90G17G94"),
        (0, PEN_UP),
        (0, "G4P%g" % DP_PEN_DELAY),
        (0, "G0X%.3fY%.3f" % (a["bx"], a["by"])),
    ]
    if a["bdown"]:
        pre += [(0, "M3S%d" % PEN_DOWN_S), (0, "G4P%g" % DP_PEN_DELAY)]
    if a["bfeed"]:
        pre.append((0, "F%g" % a["bfeed"]))
    return pre + lines[i:]


def dp_parse_skip(ans):
    """'s' -> 1 line, 's5' -> 5 lines."""
    digits = re.sub(r"\D", "", ans)
    return max(1, int(digits)) if digits else 1


class DPTracker:
    """Remembers where the pen is (in file coordinates) and saves it to the resume file."""

    def __init__(self, path, fp, total, no2idx, start_idx):
        self.path, self.fp, self.total, self.no2idx = Path(path), fp, total, no2idx
        self.ack_idx = start_idx
        self.pos = None
        self.m0 = None
        self.o = (0.0, 0.0)
        self.armed = False
        self.last_save = 0.0

    def on_status(self, mpos, wpos):
        if not self.armed:
            return
        if wpos:
            self.pos = wpos
        elif mpos and self.m0:
            self.pos = (mpos[0] - self.m0[0] + self.o[0], mpos[1] - self.m0[1] + self.o[1])

    def on_ack(self, no):
        if no in self.no2idx:
            self.ack_idx = self.no2idx[no]

    def save(self, force=False):
        now = time.time()
        if self.pos is None or (not force and now - self.last_save < 1.0):
            return
        self.last_save = now
        data = dict(
            version=1,
            fingerprint=self.fp,
            total=self.total,
            ack_idx=self.ack_idx,
            pos=list(self.pos),
            saved=time.strftime("%Y-%m-%d %H:%M:%S"),
        )
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = str(self.path) + ".tmp"
        Path(tmp).write_text(json.dumps(data))
        os.replace(tmp, self.path)

    def finish(self):
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass


def dp_read_saved_stop(rpath, fp, an, lines):
    """If an earlier run of THIS gcode stopped, return (start index, info dict). Otherwise None."""
    try:
        info = json.loads(Path(rpath).read_text())
    except Exception:
        return None
    if info.get("fingerprint") != fp or info.get("total") != len(lines):
        return None
    try:
        i = dp_find_resume_index(an, tuple(info["pos"]), int(info["ack_idx"]))
    except Exception:
        return None
    return i, info


def dp_resume_path_for(fp, source_path=None):
    """Resume file next to a real .gcode file, or in Plot_Resume/ for the drawing made in the app."""
    if source_path:
        return Path(str(source_path) + ".resume.json")
    return DP_RESUME_DIR / ("drawing_%s.resume.json" % fp[:12])


class DPGrbl:
    def __init__(self, ser):
        self.ser = ser
        self.buf = b""
        self.pending = []
        self.state = None
        self.status_count = 0
        self.mpos = None
        self.wpos = None
        self.acked = 0
        self.banner = False
        self.running = False
        self.tracker = None
        self.keys = None
        self.guard = False
        self.log = print
        self.last_rx = time.time()
        self.last_poll = 0.0

    def used(self):
        return sum(p[2] for p in self.pending)

    def pump(self, poll=True):
        data = self.ser.read(self.ser.in_waiting or 1)
        now = time.time()
        if data:
            self.last_rx = now
            self.buf += data
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                self.handle(line.decode("ascii", "replace").strip())
        if poll:
            if now - self.last_poll >= DP_STATUS_EVERY:
                self.ser.write(b"?")
                self.last_poll = now
            if now - self.last_rx > DP_WATCHDOG:
                raise PlotError(
                    "the Arduino has been silent for %.0f s (cable, power or crash?)" % DP_WATCHDOG
                )
            if self.running and self.keys:
                what = self.keys.pressed()
                if what == "stop":
                    raise StopRequest()
                if what:
                    raise PauseRequest()

    def handle(self, line):
        if not line:
            return
        if line == "ok":
            if self.pending:
                no = self.pending.pop(0)[0]
                self.acked += 1
                if self.tracker and self.running:
                    self.tracker.on_ack(no)
        elif line.startswith("error:"):
            code = int(re.sub(r"\D", "", line) or 0)
            src = self.pending[0] if self.pending else None
            where = "line %d '%s'" % (src[0], src[1]) if src else "a command"
            raise PlotError(
                "GRBL rejected %s: error %d (%s)"
                % (where, code, DP_ERRORS.get(code, "see GRBL docs"))
            )
        elif line.startswith("ALARM:"):
            raise PlotError("GRBL alarm: %s" % line)
        elif line.startswith("<"):
            self.state = line[1:].split("|")[0].split(":")[0]
            self.status_count += 1
            mp = re.search(r"MPos:([-\d.]+),([-\d.]+)", line)
            wp = re.search(r"WPos:([-\d.]+),([-\d.]+)", line)
            self.mpos = (float(mp.group(1)), float(mp.group(2))) if mp else None
            self.wpos = (float(wp.group(1)), float(wp.group(2))) if wp else None
            if self.tracker and self.running:
                self.tracker.on_status(self.mpos, self.wpos)
            if self.running and self.state == "Alarm":
                raise PlotError("GRBL went into ALARM state")
        elif line.startswith("Grbl"):
            if self.running:
                raise PlotError(
                    "the Arduino RESET in the middle of the job (power dip or USB glitch)"
                )
            if self.guard:
                raise PlotError(
                    "the Arduino RESET right after reconnecting, so the pen position was lost"
                )
            self.banner = True
        elif line.startswith("[MSG"):
            self.log("  " + line)

    def send_line(self, no, text):
        nb = len(text) + 1
        while self.used() + nb > DP_RX_BUFFER:
            self.pump()
        self.ser.write((text + "\n").encode("ascii"))
        self.pending.append((no, text, nb))

    def send_wait(self, text):
        self.send_line(0, text)
        while self.pending:
            self.pump()

    def read_position(self):
        """Ask for one status report and return (mpos, wpos)."""
        seq = self.status_count
        self.ser.write(b"?")
        end = time.time() + 2
        while self.status_count == seq and time.time() < end:
            self.pump(poll=False)
        return self.mpos, self.wpos


def dp_find_port():
    from serial.tools import list_ports as _lp

    cands = [
        p
        for p in _lp.comports()
        if re.search(
            r"arduino|ch340|ch341|usb serial|ttyusb|ttyacm|cp210|ftdi",
            " ".join(filter(None, [p.description, p.manufacturer, p.device])),
            re.I,
        )
    ]
    if len(cands) == 1:
        return cands[0].device
    ports = _lp.comports()
    raise PlotError(
        "could not pick the port automatically. Choose it by hand. Ports found: %s"
        % (", ".join("%s (%s)" % (p.device, p.description) for p in ports) or "none")
    )


def dp_connect(port, baud, unlock, log=print):
    if not PYSERIAL_AVAILABLE:
        raise PlotError("PySerial is not installed (pip install pyserial).")
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except (serial.SerialException, OSError) as exc:
        raise PlotError(
            "Cannot open %s: %s. Close UGS or the Arduino Serial Monitor first." % (port, exc)
        )
    g = DPGrbl(ser)
    g.log = log
    end = time.time() + 6
    while time.time() < end and not g.banner:
        g.pump(poll=False)
    if not g.banner:
        ser.write(b"\r\n?")
        end = time.time() + 2
        while time.time() < end and g.status_count == 0:
            g.pump(poll=False)
    if not g.banner and g.status_count == 0:
        ser.close()
        raise PlotError(
            "no answer from GRBL on %s at %d baud (wrong port, baud or firmware?)" % (port, baud)
        )
    g.last_rx = time.time()
    g.read_position()
    if g.state == "Alarm":
        if not unlock:
            ser.close()
            raise PlotError("GRBL is in ALARM state. Tick 'Unlock if alarm' if it is safe to do so")
        g.send_wait("$X")
    log("Connected to GRBL on %s" % port)
    return g


def dp_emergency_stop(g, log=print):
    """Hold, soft-reset, unlock, pen up. Never raises."""
    try:
        g.running = False
        g.guard = False
        g.ser.write(b"!")
        end = time.time() + 3
        seen = b""
        while time.time() < end and b"<Hold" not in seen and b"<Idle" not in seen:
            seen += g.ser.read(g.ser.in_waiting or 1)
            g.ser.write(b"?")
            time.sleep(0.1)
        g.ser.write(b"\x18")
        time.sleep(1.5)
        g.ser.reset_input_buffer()
        g.ser.write(b"$X\n")
        time.sleep(0.3)
        g.ser.write((PEN_UP + "\n").encode())
        time.sleep(0.5)
        log("Motion stopped and pen lifted (%s)." % PEN_UP)
    except Exception as e:
        log("Could not lift the pen automatically: %s" % e)


def dp_hold_machine(g, tracker):
    """Feed hold, read the exact pen position, then soft-reset to throw away the queued moves."""
    g.running = False
    g.guard = False
    seq = g.status_count
    g.ser.write(b"!")
    end = time.time() + 3
    while time.time() < end and not (g.status_count > seq and g.state in ("Hold", "Idle")):
        g.ser.write(b"?")
        g.pump(poll=False)
        time.sleep(0.05)
    mpos, wpos = g.read_position()
    if tracker:
        tracker.on_status(mpos, wpos)
        tracker.save(True)
    g.ser.write(b"\x18")
    time.sleep(1.5)
    g.ser.reset_input_buffer()
    g.pending = []
    g.buf = b""


def dp_fmt_time(t):
    return "%d:%02d" % (t // 60, t % 60)


class DPFlagKeys:
    """Pause/Stop requests set from another thread (the GUI buttons)."""

    on = True

    def __init__(self):
        self.pause_event = threading.Event()
        self.stop_event = threading.Event()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def pressed(self):
        if self.stop_event.is_set():
            return "stop"
        if self.pause_event.is_set():
            self.pause_event.clear()
            return "pause"
        return None


class DPKeyWatcher:
    """Terminal only: P or Space = pause. Works on Linux, macOS and Windows."""

    def __init__(self):
        self.on = False
        self.old = None
        self.fd = None

    def __enter__(self):
        try:
            if sys.stdin.isatty():
                if os.name == "nt":
                    self.on = True
                else:
                    import termios
                    import tty

                    self.fd = sys.stdin.fileno()
                    self.old = termios.tcgetattr(self.fd)
                    tty.setcbreak(self.fd)
                    self.on = True
        except Exception:
            self.on = False
        return self

    def __exit__(self, *exc):
        self.on = False
        if self.old is not None:
            try:
                import termios

                termios.tcsetattr(self.fd, termios.TCSAFLUSH, self.old)
            except Exception:
                pass
            self.old = None
        return False

    def pressed(self):
        if not self.on:
            return None
        hit = False
        try:
            if os.name == "nt":
                import msvcrt

                while msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch.lower() == "p" or ch == " ":
                        hit = True
            else:
                import select

                while select.select([self.fd], [], [], 0)[0]:
                    ch = os.read(self.fd, 1).decode("ascii", "ignore")
                    if not ch:
                        break
                    if ch.lower() == "p" or ch == " ":
                        hit = True
        except Exception:
            return None
        return "pause" if hit else None


class DPJob:
    """One plot job. attempt() plots until it finishes, fails, is paused or is stopped.

    attempt() returns one of:
      "done"    the drawing is finished
      "failed"  an error stopped it (see last_error); pen lifted, progress saved
      "paused"  the machine is holding still and the connection is kept open (pen_up/pen_down work)
      "quit"    stopped on purpose; pen lifted, progress saved
    After "failed" or "paused", change `start` with skip() if you like and call attempt() again."""

    def __init__(
        self, lines, rpath, port, baud=DP_BAUD, unlock=False, log=print, progress=None, keys=None
    ):
        self.lines = lines
        self.an = dp_analyze(lines)
        self.fp = dp_fingerprint(lines)
        self.rpath = Path(rpath)
        self.port = port
        self.baud = baud
        self.unlock = unlock
        self.log = log
        self.progress = progress or (lambda acked, total, elapsed: None)
        self.keys = keys
        self.start = 0
        self.origin = (0.0, 0.0)
        self.g = None
        self.last_error = ""
        self.no2idx = {no: i for i, (no, _) in enumerate(lines)}

    def line_no(self):
        return self.lines[self.start][0]

    def percent(self):
        return 100.0 * self.start / len(self.lines)

    def skip(self, count):
        count = max(1, int(count))
        self.start = min(self.start + count, len(self.lines) - 1)
        self.log("Skipping %d line(s). Resuming at G-code line %d." % (count, self.line_no()))

    def pen(self, up):
        """Move the pen up or down while paused."""
        g = self.g
        if g is None:
            self.log("The pen can only be moved while paused.")
            return
        try:
            g.last_rx = time.time()
            g.send_wait(PEN_UP if up else PEN_DOWN)
            time.sleep(DP_PEN_DELAY)
            self.log("Pen %s." % ("up" if up else "down"))
        except Exception as e:
            self.log("Could not move the pen: %s" % e)

    def lift_and_close(self):
        """Used when quitting from the paused state."""
        if self.g is not None:
            self.pen(True)
        self.close()

    def close(self):
        if self.g is not None:
            try:
                self.g.ser.close()
            except Exception:
                pass
            self.g = None

    def _stream(self, g, lines):
        total = len(lines)
        t0 = time.time()
        last = [0.0]

        def show(force=False):
            now = time.time()
            if g.tracker:
                g.tracker.save()
            if force or now - last[0] > 0.3:
                last[0] = now
                self.progress(g.acked, total, now - t0)

        g.running = True
        g.acked = 0
        for no, text in lines:
            g.send_line(no, text)
            show()
        while g.pending:
            g.pump()
            show()
        seq = g.status_count
        while not (g.status_count > seq + 1 and g.state == "Idle"):
            g.pump()
            show()
        show(True)
        g.running = False
        return time.time() - t0

    def attempt(self):
        g, self.g = self.g, None
        tracker = None
        try:
            run_lines = (
                self.lines if self.start == 0 else dp_resume_lines(self.an, self.lines, self.start)
            )
            dp_check_gcode(run_lines)
            if g is None:
                port = self.port or dp_find_port()
                g = dp_connect(port, self.baud, self.unlock, self.log)
            g.log = self.log
            g.last_rx = time.time()
            g.guard = True
            g.send_wait(PEN_UP)
            mpos, wpos = g.read_position()
            g.send_wait("G92 X%.3f Y%.3f" % self.origin)
            tracker = DPTracker(self.rpath, self.fp, len(self.lines), self.no2idx, self.start)
            tracker.m0 = mpos if mpos else (0.0, 0.0)
            tracker.o = self.origin
            tracker.armed = True
            g.tracker = tracker
            if self.start:
                self.log("Resuming at G-code line %d (%.0f%%)." % (self.line_no(), self.percent()))
            with self.keys if self.keys is not None else _DPNullCtx() as kw:
                g.keys = kw if self.keys is not None else None
                if (
                    self.keys is not None
                    and getattr(kw, "on", False)
                    and isinstance(kw, DPKeyWatcher)
                ):
                    self.log("Press P or Space to pause.")
                took = self._stream(g, run_lines)
            g.keys = None
            tracker.finish()
            self.log("Done in %s." % dp_fmt_time(took))
            try:
                g.ser.close()
            except Exception:
                pass
            return "done"
        except KeyboardInterrupt:
            self.log("Stopped by you (Ctrl+C).")
            status = "quit"
        except StopRequest:
            self.log("Stopping...")
            status = "quit"
        except PauseRequest:
            self.log("Pausing...")
            status = "paused"
            try:
                dp_hold_machine(g, tracker)
            except Exception as e:
                self.log("Could not pause cleanly: %s" % e)
                self.last_error = str(e)
                status = "failed"
        except PlotError as e:
            self.log("STOPPED: %s" % e)
            self.last_error = str(e)
            status = "failed"
        except Exception as e:
            self.log("STOPPED: %s" % e)
            self.last_error = str(e)
            status = "failed"

        if tracker:
            tracker.save(True)
            tracker.armed = False
            if tracker.pos is not None:
                self.log("Progress saved.")
                self.start = dp_find_resume_index(self.an, tracker.pos, tracker.ack_idx)
                self.origin = tuple(tracker.pos)
        if g is not None:
            g.keys = None
            if status == "paused":
                self.g = g
                return "paused"
            dp_emergency_stop(g, self.log)
            try:
                g.ser.close()
            except Exception:
                pass
        return status


class _DPNullCtx:
    def __enter__(self):
        return None

    def __exit__(self, *exc):
        return False


def dp_cli_run(args):
    """python cnc_plotter_studio.py --send drawing.gcode [--serial-port /dev/ttyUSB0] ..."""
    src = Path(args.send)
    if not src.exists():
        print("file not found: %s" % src)
        return 1
    try:
        lines = dp_load_gcode_text(src.read_text())
        n = dp_check_gcode(lines)
        print("%s: %d lines, all inside X0-%g Y0-%g - OK" % (src.name, n, MAX_X_MM, MAX_Y_MM))
        if args.dry_run:
            return 0

        def show_progress(acked, total, elapsed):
            sys.stdout.write(
                "\r  %5.1f%%  %d/%d lines  elapsed %s "
                % (100.0 * acked / total, acked, total, dp_fmt_time(elapsed))
            )
            sys.stdout.flush()

        def log(msg):
            sys.stdout.write("\n" + msg + "\n")
            sys.stdout.flush()

        rpath = dp_resume_path_for(dp_fingerprint(lines), src)
        job = DPJob(
            lines,
            rpath,
            args.serial_port,
            args.baud,
            args.unlock,
            log,
            show_progress,
            DPKeyWatcher(),
        )
        if args.restart:
            if rpath.exists():
                rpath.unlink()
        elif rpath.exists():
            saved = dp_read_saved_stop(rpath, job.fp, job.an, lines)
            if saved is None:
                print("note: ignoring an old resume file that belongs to a different file")
            else:
                i, info = saved
                print(
                    "A previous run of this file stopped (%s) at about X%.1f Y%.1f,"
                    % (info.get("saved", "?"), info["pos"][0], info["pos"][1])
                )
                print(
                    "  = G-code line %d, %.0f%% of the file."
                    % (lines[i][0], 100.0 * i / len(lines))
                )
                job.start = i
                if not args.resume:
                    ans = (
                        input(
                            "Resume from there? [Y/n/s]  (n = start from the beginning, "
                            "s = skip this line, s5 = skip 5) "
                        )
                        .strip()
                        .lower()
                    )
                    if ans.startswith("n"):
                        rpath.unlink()
                        job.start = 0
                    elif ans.startswith("s"):
                        job.skip(dp_parse_skip(ans))
        dp_check_gcode(
            job.lines if job.start == 0 else dp_resume_lines(job.an, job.lines, job.start)
        )
        if not args.yes:
            where = (
                "the SAME origin as the first time (bottom-left corner of the same paper)"
                if job.start
                else "the bottom-left corner of the paper (this becomes 0,0)"
            )
            input(
                "Move the pen BY HAND to %s,\npen up, and press Enter to start (Ctrl+C to cancel)... "
                % where
            )
    except PlotError as e:
        print("ERROR: %s" % e)
        return 1
    except KeyboardInterrupt:
        print("cancelled")
        return 1

    while True:
        status = job.attempt()
        if status == "done":
            return 0
        if status == "quit":
            print(
                "Progress is saved. To continue later, put the pen at the SAME origin (pen up)\n"
                "and run the same command again."
            )
            return 1
        if status == "paused":
            print("PAUSED. Do not touch the pen or the paper: the position is saved.")
            while True:
                try:
                    ans = (
                        input(
                            "[R] resume   [S] skip a line then resume   [U] pen up   "
                            "[D] pen down   [Q] quit  > "
                        )
                        .strip()
                        .lower()
                    )
                except (EOFError, KeyboardInterrupt):
                    ans = "q"
                if ans in ("", "r"):
                    break
                if ans.startswith("s"):
                    job.skip(dp_parse_skip(ans))
                    break
                if ans == "u":
                    job.pen(True)
                elif ans == "d":
                    job.pen(False)
                elif ans == "q":
                    job.lift_and_close()
                    print(
                        "Stopped. Progress is saved. To continue later, put the pen at the SAME origin\n"
                        "(pen up) and run the same command again."
                    )
                    return 1
                else:
                    print("Type R, S, U, D or Q.")
            time.sleep(0.2)
            continue

        try:
            ans = (
                input(
                    "\nResume from G-code line %d (%.0f%%)? [Y/n/s]  (s = skip this line, s5 = skip 5) "
                    % (job.line_no(), job.percent())
                )
                .strip()
                .lower()
            )
        except (EOFError, KeyboardInterrupt):
            ans = "n"
        if ans.startswith("n"):
            print(
                "Not resuming. Progress is saved. To continue later, put the pen at the SAME origin\n"
                "(pen up) and run the same command again."
            )
            return 1
        if ans.startswith("s"):
            job.skip(dp_parse_skip(ans))
        time.sleep(DP_RETRY_WAIT)


class DirectPlotController:
    """Runs a DPJob in a background thread. The window sends commands and reads events."""

    def __init__(self):
        self.events = queue.Queue()
        self.cmds = queue.Queue()
        self.keys = DPFlagKeys()
        self.job = None
        self.thread = None

    @property
    def alive(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, lines, rpath, port, baud, unlock, start_index=0):
        if self.alive:
            raise RuntimeError("A plot is already running.")
        self.keys.pause_event.clear()
        self.keys.stop_event.clear()
        while not self.cmds.empty():
            self.cmds.get_nowait()
        log = lambda msg: self.events.put(("log", msg))
        prog = lambda a, t, e: self.events.put(("progress", (a, t, e)))
        self.job = DPJob(lines, rpath, port, baud, unlock, log, prog, self.keys)
        self.job.start = start_index
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()

    def request_pause(self):
        self.keys.pause_event.set()

    def command(self, *cmd):
        self.cmds.put(cmd)

    def request_stop(self):
        self.keys.stop_event.set()
        self.cmds.put(("stop",))

    def _wait_command(self, paused):
        """Wait for the user. Returns "resume" or "stop". Handles pen commands and skip."""
        while True:
            try:
                cmd = self.cmds.get(timeout=0.2)
            except queue.Empty:
                if self.keys.stop_event.is_set():
                    return "stop"
                continue
            if cmd[0] == "stop":
                return "stop"
            if cmd[0] == "penup" and paused:
                self.job.pen(True)
            elif cmd[0] == "pendown" and paused:
                self.job.pen(False)
            elif cmd[0] == "resume":
                if len(cmd) > 1 and cmd[1]:
                    self.job.skip(cmd[1])
                return "resume"

    def _worker(self):
        ev = self.events.put
        job = self.job
        try:
            while True:
                self.keys.pause_event.clear()
                ev(("state", "running"))
                status = job.attempt()
                if status == "done":
                    ev(("state", "done"))
                    return
                if status == "quit":
                    ev(("state", "stopped"))
                    return
                if status == "paused":
                    ev(("state", "paused"))
                    action = self._wait_command(paused=True)
                else:
                    ev(("failed", job.last_error))
                    ev(("state", "failed"))
                    action = self._wait_command(paused=False)
                if action == "stop":
                    job.lift_and_close()
                    ev(("state", "stopped"))
                    return
                if status != "paused":
                    time.sleep(DP_RETRY_WAIT)
        except Exception as exc:
            ev(("log", "ERROR: %s" % exc))
            ev(("state", "failed"))
        finally:
            try:
                job.close()
            except Exception:
                pass


class DirectPlotWindow:
    """Plot straight to the Arduino with Pause, Resume, Skip lines and Pen up / Pen down."""

    def __init__(self, parent, get_current_gcode):
        if not PYSERIAL_AVAILABLE:
            messagebox.showerror(
                "PySerial missing",
                "Install pyserial to plot directly: pip install pyserial",
                parent=parent,
            )
            return
        self.get_current_gcode = get_current_gcode
        self.ctrl = DirectPlotController()
        self.lines = None
        self.source_path = None
        self.source_label = tk.StringVar(value="No G-code chosen yet.")
        self.state = "idle"
        self.ports = {}

        self.window = tk.Toplevel(parent)
        self.window.title("Plot Directly to Arduino (Pause / Resume / Skip / Pen)")
        self.window.geometry("700x640")
        self.window.minsize(600, 560)
        self.window.protocol("WM_DELETE_WINDOW", self.on_close)

        outer = ttk.Frame(self.window, padding=12)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="Plot Directly to Arduino", font=("Segoe UI", 15, "bold")).pack(
            anchor="w"
        )
        ttk.Label(
            outer,
            text=(
                "Close UGS first. Before you start, move the pen BY HAND to the bottom-left corner of the "
                "paper with the pen UP. That spot becomes 0,0."
            ),
            foreground="#a45300",
            wraplength=660,
            justify="left",
        ).pack(anchor="w", pady=(2, 8))

        src = ttk.LabelFrame(outer, text="1. G-code to plot", padding=6)
        src.pack(fill="x")
        row = ttk.Frame(src)
        row.pack(fill="x")
        self.btn_current = ttk.Button(row, text="Use current drawing", command=self.use_current)
        self.btn_current.pack(side="left")
        self.btn_file = ttk.Button(row, text="Open .gcode file...", command=self.open_file)
        self.btn_file.pack(side="left", padx=6)
        ttk.Label(src, textvariable=self.source_label, foreground="#0f4c81").pack(
            anchor="w", pady=(4, 0)
        )

        conn = ttk.LabelFrame(outer, text="2. Arduino port", padding=6)
        conn.pack(fill="x", pady=(8, 0))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var, width=48, state="readonly")
        self.port_combo.pack(side="left")
        self.btn_refresh = ttk.Button(conn, text="Refresh", command=self.refresh_ports)
        self.btn_refresh.pack(side="left", padx=6)
        self.unlock_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(conn, text="Unlock if alarm", variable=self.unlock_var).pack(
            side="left", padx=6
        )

        ctl = ttk.LabelFrame(outer, text="3. Control", padding=6)
        ctl.pack(fill="x", pady=(8, 0))
        r1 = ttk.Frame(ctl)
        r1.pack(fill="x")
        self.btn_start = ttk.Button(r1, text="Start plot", command=self.start_plot)
        self.btn_start.pack(side="left")
        self.btn_pause = ttk.Button(r1, text="Pause", command=self.pause, state="disabled")
        self.btn_pause.pack(side="left", padx=6)
        self.btn_resume = ttk.Button(r1, text="Resume", command=self.resume, state="disabled")
        self.btn_resume.pack(side="left")
        self.btn_stop = ttk.Button(r1, text="Stop", command=self.stop, state="disabled")
        self.btn_stop.pack(side="left", padx=6)
        r2 = ttk.Frame(ctl)
        r2.pack(fill="x", pady=(6, 0))
        self.btn_up = ttk.Button(
            r2, text="Pen up", command=lambda: self.ctrl.command("penup"), state="disabled"
        )
        self.btn_up.pack(side="left")
        self.btn_down = ttk.Button(
            r2, text="Pen down", command=lambda: self.ctrl.command("pendown"), state="disabled"
        )
        self.btn_down.pack(side="left", padx=6)
        ttk.Label(r2, text="Skip lines when resuming:").pack(side="left", padx=(16, 4))
        self.skip_var = tk.IntVar(value=0)
        self.skip_spin = ttk.Spinbox(
            r2, from_=0, to=500, width=5, textvariable=self.skip_var, state="disabled"
        )
        self.skip_spin.pack(side="left")
        ttk.Label(
            ctl,
            text=(
                "Pause holds the machine at once. While paused you can lift or lower the pen. Do not touch the pen "
                "or the paper: the position is saved. If the Arduino keeps resetting at the same place, "
                "set Skip lines to 1 or more and press Resume."
            ),
            foreground="#555555",
            wraplength=660,
            justify="left",
        ).pack(anchor="w", pady=(6, 0))

        self.progress_var = tk.DoubleVar(value=0.0)
        ttk.Progressbar(outer, variable=self.progress_var, maximum=100.0).pack(
            fill="x", pady=(10, 2)
        )
        self.state_var = tk.StringVar(value="Ready.")
        ttk.Label(outer, textvariable=self.state_var, font=("Segoe UI", 10, "bold")).pack(
            anchor="w"
        )

        log_area = ttk.Frame(outer)
        log_area.pack(fill="both", expand=True, pady=(6, 0))
        self.log = tk.Text(
            log_area, wrap="word", state="disabled", height=10, font=("Consolas", 10)
        )
        ys = ttk.Scrollbar(log_area, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=ys.set)
        self.log.pack(side="left", fill="both", expand=True)
        ys.pack(side="right", fill="y")

        self.refresh_ports()
        self.set_state("idle")
        self.window.after(100, self.poll_events)

    def write_log(self, text):
        self.log.config(state="normal")
        self.log.insert("end", text.rstrip("\n") + "\n")
        self.log.see("end")
        self.log.config(state="disabled")

    def refresh_ports(self):
        ports = list(list_ports.comports())
        self.ports = {"%s - %s" % (p.device, p.description): p.device for p in ports}
        choices = list(self.ports)
        self.port_combo["values"] = choices
        if self.port_var.get() not in choices:
            preferred = next(
                (p for p in choices if re.search(r"USB|CH340|ACM|Arduino", p, re.I)), None
            )
            self.port_var.set(preferred or (choices[0] if choices else ""))

    def set_state(self, state):
        self.state = state
        idle = state in ("idle", "done", "stopped")
        en = lambda cond: "normal" if cond else "disabled"
        self.btn_start.config(state=en(idle))
        self.btn_current.config(state=en(idle))
        self.btn_file.config(state=en(idle))
        self.btn_refresh.config(state=en(idle))
        self.port_combo.config(state="readonly" if idle else "disabled")
        self.btn_pause.config(state=en(state == "running"))
        self.btn_resume.config(state=en(state in ("paused", "failed")))
        self.btn_stop.config(state=en(state in ("running", "paused", "failed")))
        self.btn_up.config(state=en(state == "paused"))
        self.btn_down.config(state=en(state == "paused"))
        self.skip_spin.config(state=en(state in ("paused", "failed")))
        texts = {
            "idle": "Ready.",
            "running": "Plotting... press Pause to stop for a moment.",
            "paused": "PAUSED. Resume, skip lines, or move the pen up / down.",
            "failed": "STOPPED by an error. Press Resume to continue from the stopped point.",
            "done": "Finished.",
            "stopped": "Stopped. Progress is saved.",
        }
        self.state_var.set(texts.get(state, state))

    def _set_lines(self, text, label, source_path):
        lines = dp_load_gcode_text(text)
        n = dp_check_gcode(lines)
        self.lines = lines
        self.source_path = source_path
        self.source_label.set(
            "%s: %d lines, all inside X0-%g Y0-%g - OK" % (label, n, MAX_X_MM, MAX_Y_MM)
        )

    def use_current(self):
        try:
            text = self.get_current_gcode()
            if not text:
                return
            self._set_lines(text, "Current drawing", None)
        except Exception as exc:
            self.lines = None
            messagebox.showerror("G-code blocked", str(exc), parent=self.window)

    def open_file(self):
        path = filedialog.askopenfilename(
            parent=self.window, filetypes=[("G-code", "*.gcode *.nc *.txt"), ("All", "*.*")]
        )
        if not path:
            return
        try:
            self._set_lines(Path(path).read_text(), Path(path).name, path)
        except Exception as exc:
            self.lines = None
            messagebox.showerror("G-code blocked", str(exc), parent=self.window)

    def start_plot(self):
        if self.lines is None:
            messagebox.showinfo(
                "Plot", "Choose the G-code first (current drawing or a file).", parent=self.window
            )
            return
        port = self.ports.get(self.port_var.get())
        if not port:
            messagebox.showinfo("Plot", "Choose the Arduino port first.", parent=self.window)
            return
        fp = dp_fingerprint(self.lines)
        an = dp_analyze(self.lines)
        rpath = dp_resume_path_for(fp, self.source_path)
        start_index = 0
        saved = dp_read_saved_stop(rpath, fp, an, self.lines) if rpath.exists() else None
        if saved is not None:
            i, info = saved
            answer = messagebox.askyesnocancel(
                "Earlier run found",
                "An earlier run of this G-code stopped (%s) at about X%.1f Y%.1f.\n"
                "That is G-code line %d (%.0f%%).\n\n"
                "YES = resume from there (the pen must be at the SAME origin as before, pen UP)\n"
                "NO = start from the beginning\nCANCEL = do nothing"
                % (
                    info.get("saved", "?"),
                    info["pos"][0],
                    info["pos"][1],
                    self.lines[i][0],
                    100.0 * i / len(self.lines),
                ),
                parent=self.window,
            )
            if answer is None:
                return
            if answer:
                start_index = i
            else:
                try:
                    rpath.unlink()
                except OSError:
                    pass
        where = (
            "the SAME origin as the first time (bottom-left corner of the same paper)"
            if start_index
            else "the bottom-left corner of the paper (this becomes 0,0)"
        )
        if not messagebox.askokcancel(
            "Ready?",
            "Move the pen BY HAND to %s, pen UP.\n\nPress OK to start." % where,
            parent=self.window,
        ):
            return
        self.progress_var.set(0.0)
        try:
            self.ctrl.start(self.lines, rpath, port, DP_BAUD, self.unlock_var.get(), start_index)
        except Exception as exc:
            messagebox.showerror("Plot", str(exc), parent=self.window)
            return
        self.set_state("running")

    def pause(self):
        self.ctrl.request_pause()
        self.state_var.set("Pausing...")
        self.btn_pause.config(state="disabled")

    def resume(self):
        try:
            skip = max(0, int(self.skip_var.get()))
        except (tk.TclError, ValueError):
            skip = 0
        self.ctrl.command("resume", skip)
        self.skip_var.set(0)
        self.set_state("running")

    def stop(self):
        if messagebox.askyesno(
            "Stop",
            "Stop the plot? Progress is saved so you can continue later.",
            parent=self.window,
        ):
            self.ctrl.request_stop()
            self.state_var.set("Stopping...")

    def poll_events(self):
        try:
            while True:
                kind, payload = self.ctrl.events.get_nowait()
                if kind == "log":
                    self.write_log(payload)
                elif kind == "progress":
                    acked, total, elapsed = payload
                    pct = 100.0 * acked / max(1, total)
                    self.progress_var.set(pct)
                    self.state_var.set(
                        "Plotting... %5.1f%%  %d/%d lines  elapsed %s"
                        % (pct, acked, total, dp_fmt_time(elapsed))
                    )
                elif kind == "state":
                    self.set_state(payload)
                    if payload == "done":
                        self.progress_var.set(100.0)
        except queue.Empty:
            pass
        try:
            self.window.after(100, self.poll_events)
        except tk.TclError:
            pass

    def on_close(self):
        if self.ctrl.alive:
            if not messagebox.askyesno(
                "Close", "A plot is in progress. Stop it and close?", parent=self.window
            ):
                return
            self.ctrl.request_stop()
            self.ctrl.thread.join(timeout=6.0)
        self.window.destroy()


class PlotterApp:
    """Master desktop GUI combining all modules."""

    def __init__(self, root):
        self.root = root
        root.title(
            "CNC Plotter Studio — Master Build (AI Tic-Tac-Toe + Handwriting + PDF + 2-Opt + Web)"
        )
        root.geometry("1160x790")
        root.minsize(880, 620)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.image = None
        self.image_path = None
        self.paths = []
        self.sketch_paths = []
        self.last_opt_stats = None
        self.last_metrics = None
        self.web_server = None
        self.mode = tk.StringVar(value="auto")
        self.detected_mode = None
        self.detection_label = tk.StringVar(value="Auto Detect ready: upload an image or PDF.")
        self.input_kind = None
        self.processed_text = None

        self.width_mm = tk.StringVar(value="80")
        self.height_mm = tk.StringVar(value="80")
        self.margin_mm = tk.StringVar(value="5")
        self.offset_x = tk.StringVar(value="0")
        self.offset_y = tk.StringVar(value="0")
        self.feed = tk.StringVar(value="1000")
        self.edge = tk.StringVar(value="100")
        self.min_stroke = tk.StringVar(value="12")
        self.simplify = tk.StringVar(value="1.0")
        self.remove_stripes = tk.BooleanVar(value=True)
        self.use_2opt = tk.BooleanVar(value=True)
        self.handwriting_variation = tk.BooleanVar(value=True)
        self.job_summary_var = tk.StringVar(
            value="Process a drawing to see estimated time, distances, and 2-Opt savings."
        )
        self.status = tk.StringVar(
            value="Upload an Image, PDF, .txt, or open Drawing Pad / Tic-Tac-Toe / Web Dashboard."
        )

        ttk.Label(
            root, text="CNC Plotter Studio — Master Final Build", font=("Segoe UI", 19, "bold")
        ).pack(pady=(8, 0))
        ttk.Label(
            root,
            text=f"Images + PDF + Handwriting + Minimax Tic-Tac-Toe + Web Dashboard | {PEN_UP} UP / {PEN_DOWN} DOWN | X: 0..230, Y: 0..190 mm",
            foreground="#a15b00",
        ).pack(pady=(0, 8))

        body = ttk.Frame(root, padding=10)
        body.pack(fill="both", expand=True)

        sidebar = ttk.LabelFrame(body, text="Controls & Settings", padding=6)
        sidebar.pack(side="left", fill="y", padx=(0, 12))
        scroll_canvas = tk.Canvas(sidebar, width=265, highlightthickness=0)
        scroll_bar = ttk.Scrollbar(sidebar, orient="vertical", command=scroll_canvas.yview)
        scroll_canvas.configure(yscrollcommand=scroll_bar.set)
        scroll_canvas.pack(side="left", fill="both", expand=True)
        scroll_bar.pack(side="right", fill="y")
        left = ttk.Frame(scroll_canvas, padding=6)
        settings_window = scroll_canvas.create_window((0, 0), window=left, anchor="nw")
        left.bind(
            "<Configure>",
            lambda _e: scroll_canvas.configure(scrollregion=scroll_canvas.bbox("all")),
        )
        scroll_canvas.bind(
            "<Configure>", lambda e: scroll_canvas.itemconfigure(settings_window, width=e.width)
        )

        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)

        ttk.Button(left, text="Launch Local Web Dashboard", command=self.launch_web_dashboard).pack(
            fill="x", pady=(1, 4)
        )
        ttk.Button(
            left, text="Arduino Diagnostics (READ ONLY)", command=self.open_diagnostics
        ).pack(fill="x", pady=(1, 8))
        ttk.Button(left, text="1a. Upload Image (PNG/JPG/BMP)", command=self.upload).pack(
            fill="x", pady=3
        )
        ttk.Button(left, text="1b. Open Single-Page PDF", command=self.upload_pdf).pack(
            fill="x", pady=3
        )
        ttk.Button(left, text="1c. Open .txt File", command=self.open_text_file).pack(
            fill="x", pady=3
        )
        ttk.Button(left, text="1d. Open Freehand Drawing Pad", command=self.open_drawing_pad).pack(
            fill="x", pady=3
        )
        ttk.Button(
            left, text="1e. Play Tic-Tac-Toe (vs Minimax AI)", command=self.open_tictactoe
        ).pack(fill="x", pady=3)
        ttk.Button(
            left, text="1f. Calibration Pattern (50mm)", command=self.load_calibration_pattern
        ).pack(fill="x", pady=3)
        ttk.Button(left, text="1g. AI Maze + A* Solver", command=self.open_maze_dialog).pack(
            fill="x", pady=3
        )
        ttk.Button(
            left, text="1h. Equation / CSV Regression", command=self.open_math_csv_dialog
        ).pack(fill="x", pady=3)
        ttk.Button(left, text="1i. Page Composer (Poster)", command=self.open_poster_dialog).pack(
            fill="x", pady=3
        )
        ttk.Button(left, text="1j. Import .SVG / .GCODE", command=self.import_svg_or_gcode).pack(
            fill="x", pady=3
        )

        ttk.Label(left, text="Text to write (Robotic or Handwriting):").pack(
            anchor="w", pady=(7, 2)
        )
        self.text_editor = tk.Text(left, height=5, width=26, wrap="word", font=("Segoe UI", 10))
        self.text_editor.pack(fill="x", pady=(0, 4))
        self.text_editor.bind("<<Modified>>", self.on_text_modified)

        ttk.Label(left, text="Processing mode").pack(anchor="w", pady=(8, 2))
        for label_txt, val in [
            ("Auto Detect (recommended)", "auto"),
            ("Line art / logo", "drawing"),
            ("Colored logo / icon", "color"),
            ("Photo edges", "photo"),
            ("Photo Hatch Shading", "hatch"),
            ("Robotic text / .txt", "text"),
            ("Natural Handwriting", "handwriting"),
            ("Hand Drawing / Sketch", "sketch"),
        ]:
            ttk.Radiobutton(left, text=label_txt, variable=self.mode, value=val).pack(anchor="w")

        ttk.Label(
            left,
            textvariable=self.detection_label,
            foreground="#165d82",
            wraplength=235,
            justify="left",
        ).pack(anchor="w", pady=(4, 8))

        fields = [
            ("Drawing width (mm)", self.width_mm),
            ("Drawing height (mm)", self.height_mm),
            ("Margin (mm)", self.margin_mm),
            ("Drawing offset X (mm; >=0)", self.offset_x),
            ("Drawing offset Y (mm; >=0)", self.offset_y),
            ("Requested feed F (1..1000)", self.feed),
            ("Photo edge threshold (30-200)", self.edge),
            ("Minimum stroke (pixels)", self.min_stroke),
            ("Simplification (pixels)", self.simplify),
        ]
        for label, var in fields:
            ttk.Label(left, text=label).pack(anchor="w")
            ttk.Entry(left, textvariable=var, width=23).pack(fill="x", pady=(1, 5))

        ttk.Checkbutton(left, text="Use 2-Opt Path Optimizer", variable=self.use_2opt).pack(
            anchor="w", pady=(2, 2)
        )
        ttk.Checkbutton(
            left, text="Photo: remove horizontal stripes", variable=self.remove_stripes
        ).pack(anchor="w", pady=(2, 2))
        ttk.Checkbutton(
            left, text="Handwriting: human slant & variation", variable=self.handwriting_variation
        ).pack(anchor="w", pady=(2, 6))

        ttk.Button(left, text="2. Process and Preview", command=self.process).pack(
            fill="x", pady=(6, 4)
        )
        self.sim_button = ttk.Button(
            left, text="2b. Open Animated Simulator", command=self.open_simulator, state="disabled"
        )
        self.sim_button.pack(fill="x", pady=3)
        self.export_button = ttk.Button(
            left,
            text="3. Save UGS Preview G-code",
            command=lambda: self.export(False),
            state="disabled",
        )
        self.export_button.pack(fill="x", pady=3)
        self.hardware_export_button = ttk.Button(
            left,
            text="4. Save Pen-Control G-code",
            command=lambda: self.export(True),
            state="disabled",
        )
        self.hardware_export_button.pack(fill="x", pady=3)
        self.ugs_handoff_button = ttk.Button(
            left,
            text="5. Prepare for UGS (folder handoff)",
            command=self.prepare_for_ugs,
            state="disabled",
        )
        self.ugs_handoff_button.pack(fill="x", pady=3)
        ttk.Button(
            left, text="6. Plot Directly (Pause / Resume / Pen)", command=self.open_direct_plot
        ).pack(fill="x", pady=(8, 3))

        est_frame = ttk.LabelFrame(
            right, text="Job Estimator & 2-Opt Optimization Summary", padding=6
        )
        est_frame.pack(fill="x", pady=(0, 6))
        ttk.Label(
            est_frame,
            textvariable=self.job_summary_var,
            foreground="#0f4c81",
            font=("Segoe UI", 9, "bold"),
            justify="left",
            wraplength=820,
        ).pack(anchor="w")

        self.image_panes = ttk.PanedWindow(right, orient="vertical")
        self.image_panes.pack(fill="both", expand=True)
        f1 = ttk.LabelFrame(self.image_panes, text="Original input", padding=5)
        f2 = ttk.LabelFrame(
            self.image_panes, text="Path preview (BLUE = draw, ORANGE = pen-up travel)", padding=5
        )
        self.image_panes.add(f1, weight=1)
        self.image_panes.add(f2, weight=1)
        self.original_label, self.original_scroll = self.create_scrollable_image(
            f1, "No input selected"
        )
        self.preview_label, self.preview_scroll = self.create_scrollable_image(
            f2, "Click Process and Preview"
        )
        self.full_preview_image = None
        ttk.Label(root, textvariable=self.status, relief="sunken", padding=7).pack(
            fill="x", side="bottom"
        )

        self.mode.trace_add("write", self.on_mode_changed)
        for setting in (
            self.edge,
            self.min_stroke,
            self.simplify,
            self.remove_stripes,
            self.use_2opt,
        ):
            setting.trace_add("write", self.invalidate_processed_paths)
        self.handwriting_variation.trace_add("write", self.invalidate_handwriting_paths)
        for phys in (
            self.width_mm,
            self.height_mm,
            self.margin_mm,
            self.offset_x,
            self.offset_y,
            self.feed,
        ):
            phys.trace_add("write", self.refresh_job_estimator)

    def on_close(self):
        if self.web_server is not None:
            self.web_server.stop()
        self.root.destroy()

    def _set_export_buttons(self, state):
        for btn in (
            self.sim_button,
            self.export_button,
            self.hardware_export_button,
            self.ugs_handoff_button,
        ):
            btn.config(state=state)

    def invalidate_processed_paths(self, *_args):
        """Skip Text, Handwriting, Sketch, and Game modes so image settings never wipe them."""
        if self.mode.get() in ("sketch", "text", "handwriting", "game", "vector"):
            return
        if self.paths:
            self.paths = []
            self.last_metrics = None
            self.last_opt_stats = None
            self._set_export_buttons("disabled")
            self.preview_label.configure(
                image="", text="Settings changed - Process and Preview again"
            )
            self.preview_label.image = None
            self.job_summary_var.set("Image settings changed. Click Process and Preview again.")
            self.status.set("Image-processing settings changed. Process and Preview again.")

    def invalidate_handwriting_paths(self, *_args):
        if self.mode.get() == "handwriting" and self.paths:
            self.paths = []
            self.last_metrics = None
            self._set_export_buttons("disabled")
            self.preview_label.configure(
                image="", text="Handwriting style changed - Process and Preview again"
            )
            self.preview_label.image = None
            self.status.set("Handwriting variation changed. Click Process and Preview again.")

    def refresh_job_estimator(self, *_args):
        if not self.paths or self.image is None:
            return
        try:
            w, h, margin, ox, oy, feed = self.read_physical_settings()
            metrics = estimate_job_metrics(
                self.paths,
                self.image.shape,
                w,
                h,
                margin,
                feed,
                ox,
                oy,
                opt_stats=self.last_opt_stats,
            )
            self.last_metrics = metrics
            opt_txt = ""
            if metrics["nn_vs_opt_saved_pct"] > 0:
                opt_txt = (
                    f"  |  2-Opt Saved: {metrics['nn_vs_opt_saved_pct']}% "
                    f"({metrics['opt_saved_mm']} mm, {metrics['two_opt_swaps']} swaps)"
                )
            bb = metrics["bbox_mm"]
            self.job_summary_var.set(
                f"Est. Time: {metrics['duration_label']} (@ {metrics['effective_feed_mm_min']:.0f} mm/min GRBL cap)  |  "
                f"Strokes: {metrics['stroke_count']}  |  Draw: {metrics['draw_distance_mm']} mm  |  "
                f"Pen-Up Travel: {metrics['travel_distance_mm']} mm (Open: {metrics['opening_move_mm']} mm)  |  "
                f"Servo Wait: {metrics['servo_wait_seconds']} s{opt_txt}\n"
                f"Physical Bounds: X = {bb['min_x']}..{bb['max_x']} mm, Y = {bb['min_y']}..{bb['max_y']} mm"
            )
        except Exception as exc:
            self.last_metrics = None
            self.job_summary_var.set(f"Physical setting issue: {exc}")

    def on_mode_changed(self, *_args):
        if self.paths:
            self.paths = []
            self.last_metrics = None
            self.last_opt_stats = None
            self._set_export_buttons("disabled")
            self.preview_label.configure(image="", text="Mode changed - click Process and Preview")
            self.preview_label.image = None
        mode = self.mode.get()
        if mode == "auto":
            if self.detected_mode:
                self.detection_label.set(
                    "Auto selected: " + MODE_LABELS[self.detected_mode] + " | Press Process"
                )
            else:
                self.detection_label.set("Auto Detect ready: upload an image or PDF.")
        elif mode in MODE_LABELS:
            self.detection_label.set("Manual override: " + MODE_LABELS[mode] + " | Press Process")
        elif mode == "text":
            self.detection_label.set("Robotic lettering: editable text or .txt")
        elif mode == "handwriting":
            self.detection_label.set("Natural handwriting: smooth lowercase + uppercase curves")
        elif mode == "sketch":
            self.detection_label.set("Mouse drawing: direct vector paths, no image tracing")
        elif mode == "game":
            self.detection_label.set("Tic-Tac-Toe Minimax AI: cell-aligned vector strokes")

    def launch_web_dashboard(self):
        try:
            if self.web_server is None:
                self.web_server = LocalWebDashboardServer(host="0.0.0.0", port=8080)
            local_url, lan_url = self.web_server.start()
            webbrowser.open(local_url)
            self.status.set(f"Local Web Dashboard running: {local_url} | Phone/Wi-Fi: {lan_url}")
            messagebox.showinfo(
                "Local Web Dashboard Running",
                f"Dashboard opened in your browser:\n\n"
                f"  This laptop:  {local_url}\n"
                f"  Same Wi-Fi:   {lan_url}\n\n"
                "Instructors or teammates on the same hotspot/Wi-Fi can open the Wi-Fi link "
                "on their phone to upload an image, PDF, or text and simulate the toolpath.",
            )
        except Exception as exc:
            messagebox.showerror("Web Dashboard Error", str(exc))

    def open_drawing_pad(self):
        HandDrawingPad(self.root, self.accept_drawing, self.sketch_paths)

    def accept_drawing(self, strokes):
        self.sketch_paths = strokes
        self.image = sketch_to_image(strokes)
        self.image_path = Path("hand_drawing.png")
        self.input_kind = "sketch"
        self.detected_mode = None
        self.last_opt_stats = None
        self.mode.set("sketch")
        self.paths = [list(stroke) for stroke in strokes]
        rgb = cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB)
        self.show(Image.fromarray(rgb), self.original_label)
        self.show(make_plan_preview(self.image.shape, self.paths), self.preview_label)
        self.refresh_job_estimator()
        self._set_export_buttons("normal")
        self.status.set(f"Hand drawing ready: {len(self.paths)} direct vector strokes.")

    def open_tictactoe(self):
        TicTacToeWindow(self.root, self.accept_tictactoe_paths, self.read_physical_settings)

    def accept_tictactoe_paths(self, paths, preview_img, description, source_stem):
        self.image = preview_img
        self.image_path = Path(f"{source_stem}.png")
        self.input_kind = "game"
        self.detected_mode = None
        self.last_opt_stats = None
        self.mode.set("game")
        self.paths = [list(stroke) for stroke in paths]
        rgb = cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB)
        self.show(Image.fromarray(rgb), self.original_label)
        self.show(make_plan_preview(self.image.shape, self.paths), self.preview_label)
        self.refresh_job_estimator()
        self._set_export_buttons("normal")
        self.status.set(f"{description}: {len(self.paths)} stroke(s) ready.")

    def _load_direct_vector_job(self, img, paths, stem, status_msg, opt_stats=None):
        self.image = img
        self.image_path = Path(f"{stem}.png")
        self.input_kind = "vector"
        self.detected_mode = None
        self.last_opt_stats = opt_stats
        self.mode.set("vector")
        self.paths = [list(s) for s in paths]
        rgb = cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB)
        self.show(Image.fromarray(rgb), self.original_label)
        self.show(make_plan_preview(self.image.shape, self.paths), self.preview_label)
        self.refresh_job_estimator()
        self._set_export_buttons("normal")
        self.status.set(status_msg)

    def load_calibration_pattern(self):
        img, paths, info = generate_calibration_pattern_paths()
        self.width_mm.set(str(int(info["recommended_width_mm"])))
        self.height_mm.set(str(int(info["recommended_height_mm"])))
        self.margin_mm.set(str(int(info["recommended_margin_mm"])))
        self._load_direct_vector_job(
            img,
            paths,
            "calibration_50mm",
            f"Calibration Pattern loaded (50x50 mm square, 70.71 mm diagonals, F-A lift test): {info['stroke_count']} strokes.",
        )

    def open_maze_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("AI Maze Generator + A* Solver")
        win.geometry("340x280")
        win.transient(self.root)
        frm = ttk.Frame(win, padding=12)
        frm.pack(fill="both", expand=True)
        r_var, c_var, s_var = (
            tk.StringVar(value="8"),
            tk.StringVar(value="10"),
            tk.StringVar(value="11"),
        )
        l_var = tk.StringVar(value="both")
        for lbl, var in [
            ("Rows (4..20)", r_var),
            ("Cols (4..24)", c_var),
            ("Seed (integer)", s_var),
        ]:
            ttk.Label(frm, text=lbl).pack(anchor="w")
            ttk.Entry(frm, textvariable=var).pack(fill="x", pady=(0, 6))
        ttk.Label(frm, text="Export Layer (for 2-color pen swap)").pack(anchor="w")
        ttk.Combobox(
            frm, textvariable=l_var, values=["both", "walls", "solution"], state="readonly"
        ).pack(fill="x", pady=(0, 10))

        def run():
            try:
                img, paths, info = generate_maze_and_astar_paths(
                    int(r_var.get()), int(c_var.get()), int(s_var.get()), l_var.get()
                )
                self._load_direct_vector_job(
                    img,
                    paths,
                    f"ai_maze_{l_var.get()}",
                    f"AI Maze ({info['rows']}x{info['cols']}, {info['layer']}): A* path = {info['astar_steps']} cells ({info['astar_nodes_explored']} explored).",
                    opt_stats=info["opt_stats"],
                )
                win.destroy()
            except Exception as exc:
                messagebox.showerror("Maze Error", str(exc), parent=win)

        ttk.Button(frm, text="Generate Maze & Solve with A*", command=run).pack(fill="x")

    def open_math_csv_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("Equation & CSV Regression Plotter")
        win.geometry("420x360")
        win.transient(self.root)
        frm = ttk.Frame(win, padding=12)
        frm.pack(fill="both", expand=True)
        ttk.Label(frm, text="Option A: Math Equation y = f(x)", font=("Segoe UI", 10, "bold")).pack(
            anchor="w"
        )
        eq_var = tk.StringVar(value="sin(x) + 0.3*cos(3*x)")
        xmin_var, xmax_var = tk.StringVar(value="-6.28"), tk.StringVar(value="6.28")
        ttk.Entry(frm, textvariable=eq_var).pack(fill="x", pady=3)
        row = ttk.Frame(frm)
        row.pack(fill="x", pady=2)
        ttk.Label(row, text="x min:").pack(side="left")
        ttk.Entry(row, textvariable=xmin_var, width=8).pack(side="left", padx=4)
        ttk.Label(row, text="x max:").pack(side="left")
        ttk.Entry(row, textvariable=xmax_var, width=8).pack(side="left", padx=4)

        def plot_eq():
            try:
                img, paths, info = generate_equation_plot_paths(
                    eq_var.get(), float(xmin_var.get()), float(xmax_var.get())
                )
                self._load_direct_vector_job(
                    img, paths, "equation_plot", f"Equation plotted: y = {info['expression']}"
                )
                win.destroy()
            except Exception as exc:
                messagebox.showerror("Equation Error", str(exc), parent=win)

        ttk.Button(frm, text="Plot Equation", command=plot_eq).pack(fill="x", pady=(4, 12))

        ttk.Label(
            frm,
            text="Option B: 2-Column CSV + Polynomial Regression",
            font=("Segoe UI", 10, "bold"),
        ).pack(anchor="w")
        deg_var = tk.StringVar(value="1")
        row2 = ttk.Frame(frm)
        row2.pack(fill="x", pady=4)
        ttk.Label(row2, text="Degree (1=Linear, 2=Quad, 3=Cubic):").pack(side="left")
        ttk.Combobox(
            row2, textvariable=deg_var, values=["1", "2", "3"], width=5, state="readonly"
        ).pack(side="left", padx=6)

        def load_csv():
            fpath = filedialog.askopenfilename(
                parent=win, filetypes=[("CSV files", "*.csv"), ("All files", "*.*")]
            )
            if not fpath:
                return
            try:
                img, paths, info = generate_csv_regression_paths(
                    Path(fpath).read_text(encoding="utf-8-sig"), int(deg_var.get())
                )
                self._load_direct_vector_job(
                    img,
                    paths,
                    Path(fpath).stem + "_reg",
                    f"CSV Regression ({info['points']} pts): {info['label']}",
                )
                win.destroy()
            except Exception as exc:
                messagebox.showerror("CSV Error", str(exc), parent=win)

        ttk.Button(frm, text="Open .CSV & Fit Regression", command=load_csv).pack(fill="x", pady=4)

    def open_poster_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("Page Composer (Logo + Title + Team Sheet)")
        win.geometry("420x320")
        win.transient(self.root)
        frm = ttk.Frame(win, padding=12)
        frm.pack(fill="both", expand=True)
        ttk.Label(frm, text="Title (Robotic Block):").pack(anchor="w")
        t_box = tk.Text(frm, height=3, font=("Segoe UI", 10))
        t_box.insert("1.0", "FAST ISB\nGROUP 11")
        t_box.pack(fill="x", pady=(2, 8))
        ttk.Label(frm, text="Team Members / Subtitle (Natural Handwriting):").pack(anchor="w")
        s_box = tk.Text(frm, height=3, font=("Segoe UI", 10))
        s_box.insert("1.0", "Arqam - Hammad - Ali\nM. Abdullah - Haider Ali")
        s_box.pack(fill="x", pady=(2, 8))
        use_logo = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            frm, text="Use currently processed image paths as top-left logo", variable=use_logo
        ).pack(anchor="w", pady=(0, 8))

        def build():
            try:
                lp = (
                    self.paths
                    if (use_logo.get() and self.paths and self.image is not None)
                    else None
                )
                ls = self.image.shape if lp else None
                img, paths, info = compose_poster_page_paths(
                    t_box.get("1.0", "end-1c"), s_box.get("1.0", "end-1c"), lp, ls, True
                )
                self._load_direct_vector_job(
                    img,
                    paths,
                    "group11_poster",
                    f"Page Composer poster ready: {info['stroke_count']} strokes.",
                )
                win.destroy()
            except Exception as exc:
                messagebox.showerror("Composer Error", str(exc), parent=win)

        ttk.Button(frm, text="Compose Poster Sheet", command=build).pack(fill="x")

    def import_svg_or_gcode(self):
        fpath = filedialog.askopenfilename(
            title="Import External .SVG or .GCODE File",
            filetypes=[("Vector / G-code", "*.svg *.gcode *.nc"), ("All files", "*.*")],
        )
        if not fpath:
            return
        try:
            p = Path(fpath)
            txt = p.read_text(encoding="utf-8-sig", errors="replace")
            if p.suffix.lower() == ".svg" or "<svg" in txt.lower():
                img, paths, info = parse_svg_to_paths(txt)
                self._load_direct_vector_job(
                    img,
                    paths,
                    p.stem,
                    f"SVG imported ({p.name}): {info['stroke_count']} direct single-line vector strokes.",
                    opt_stats=info["opt_stats"],
                )
            else:
                img, paths, audit = parse_gcode_to_paths_and_audit(txt)
                bb = audit["bbox_mm"]
                self.width_mm.set(str(int(MAX_X_MM)))
                self.height_mm.set(str(int(MAX_Y_MM)))
                self.margin_mm.set("0")
                self.offset_x.set("0")
                self.offset_y.set("0")
                self._load_direct_vector_job(
                    img,
                    paths,
                    p.stem + "_audited",
                    f"External G-code audited ({p.name}): {'SAFE' if audit['safe'] else 'WARNINGS'} | {audit['stroke_count']} strokes.",
                )
                warn_txt = "\n".join(audit["warnings"]) if audit["warnings"] else "None"
                messagebox.showinfo(
                    "External G-Code Safety Audit",
                    f"File: {p.name}\n"
                    f"Verdict: {'SAFE FOR 230x190 BED' if audit['safe'] else 'NEEDS REVIEW'}\n"
                    f"Strokes: {audit['stroke_count']}\n"
                    f"Bounds: X={bb['min_x']}..{bb['max_x']} mm, Y={bb['min_y']}..{bb['max_y']} mm\n"
                    f"Negative moves: {audit['negative_moves']} | Out-of-bounds: {audit['out_of_bounds_moves']}\n"
                    f"Warnings:\n{warn_txt}",
                )
        except Exception as exc:
            messagebox.showerror("Import Error", str(exc))

    def open_diagnostics(self):
        GRBLDiagnostics(self.root)

    def _current_pen_gcode(self):
        """G-code of the drawing on screen (with pen control), for the Plot Directly window."""
        if self.image is None or not self.paths:
            messagebox.showinfo(
                "Plot Directly",
                "Process a drawing first, or use 'Open .gcode file...' in this window.",
            )
            return None
        width, height, margin, offset_x, offset_y, feed = self.read_physical_settings()
        code, _strokes = generate_gcode(
            self.paths,
            self.image.shape,
            width,
            height,
            margin,
            feed,
            offset_x,
            offset_y,
            with_pen_control=True,
        )
        return code

    def open_direct_plot(self):
        DirectPlotWindow(self.root, self._current_pen_gcode)

    def open_simulator(self):
        if not self.paths or self.image is None:
            messagebox.showinfo("Simulator", "Process a drawing first.")
            return
        self.refresh_job_estimator()
        if not self.last_metrics:
            messagebox.showerror("Simulator", "Fix physical bed settings before simulating.")
            return
        ToolpathSimulatorWindow(self.root, self.last_metrics)

    def create_scrollable_image(self, parent, initial_text):
        panel = ttk.Frame(parent)
        panel.pack(fill="both", expand=True)
        panel.rowconfigure(0, weight=1)
        panel.columnconfigure(0, weight=1)
        canvas = tk.Canvas(panel, background="white", highlightthickness=0)
        canvas.grid(row=0, column=0, sticky="nsew")
        sy = ttk.Scrollbar(panel, orient="vertical", command=canvas.yview)
        sx = ttk.Scrollbar(panel, orient="horizontal", command=canvas.xview)
        sy.grid(row=0, column=1, sticky="ns")
        sx.grid(row=1, column=0, sticky="ew")
        canvas.configure(yscrollcommand=sy.set, xscrollcommand=sx.set)
        label = ttk.Label(canvas, text=initial_text, anchor="nw")
        canvas.create_window(0, 0, window=label, anchor="nw")
        label.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        for ctrl in (canvas, label):
            ctrl.bind(
                "<MouseWheel>",
                lambda e: (canvas.yview_scroll(-1 if e.delta > 0 else 1, "units"), "break")[1],
            )
            ctrl.bind(
                "<Shift-MouseWheel>",
                lambda e: (canvas.xview_scroll(-1 if e.delta > 0 else 1, "units"), "break")[1],
            )
        return label, canvas

    def show(self, pil_image, label):
        if label is self.preview_label:
            self.full_preview_image = pil_image.copy()
        pic = pil_image.copy()
        pic.thumbnail((1000, 1000))
        photo = ImageTk.PhotoImage(pic)
        label.configure(image=photo, text="")
        label.image = photo
        canvas = self.preview_scroll if label is self.preview_label else self.original_scroll
        canvas.update_idletasks()
        canvas.configure(scrollregion=canvas.bbox("all"))
        canvas.xview_moveto(0)
        canvas.yview_moveto(0)

    def _load_bgr_image(self, image, source_path, label_suffix=""):
        self.image = image
        self.image_path = Path(source_path)
        self.input_kind = "image"
        self.sketch_paths = []
        self.last_opt_stats = None
        self.last_metrics = None
        self.detected_mode, confidence, reason = detect_image_mode(image)
        if self.mode.get() != "auto":
            self.mode.set("auto")
        self.detection_label.set(
            f"Detected: {MODE_LABELS[self.detected_mode]} | {confidence} confidence\n"
            f"Reason: {reason}\n(Manual override available)"
        )
        self.paths = []
        self._set_export_buttons("disabled")
        self.preview_label.config(image="", text="Click Process and Preview")
        self.preview_label.image = None
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        self.show(Image.fromarray(rgb), self.original_label)
        self.status.set(
            f"Loaded {self.image_path.name}{label_suffix} | Suggested: "
            f"{MODE_LABELS[self.detected_mode]} ({confidence}). Click Process and Preview."
        )

    def upload(self):
        path = filedialog.askopenfilename(
            filetypes=[("Images", "*.png *.jpg *.jpeg *.bmp"), ("All files", "*.*")]
        )
        if not path:
            return
        try:
            image = decode_image_bytes(Path(path).read_bytes())
            self._load_bgr_image(image, path)
        except Exception as exc:
            messagebox.showerror("Image error", str(exc))

    def upload_pdf(self):
        path = filedialog.askopenfilename(
            title="Select a PDF file (single-page import)",
            filetypes=[("PDF documents", "*.pdf"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            total = get_pdf_page_count(path)
            if total == 0:
                raise ValueError("This PDF contains 0 pages.")
            page_num = 1
            if total > 1:
                page_num = simpledialog.askinteger(
                    "Select PDF Page",
                    f"This PDF has {total} pages.\nEnter page number to import (1..{total}):",
                    initialvalue=1,
                    minvalue=1,
                    maxvalue=total,
                    parent=self.root,
                )
                if page_num is None:
                    return
            bgr, total = render_pdf_page_to_bgr(path, page_num=page_num)
            self._load_bgr_image(bgr, path, label_suffix=f" [PDF p.{page_num}/{total}]")
        except Exception as exc:
            messagebox.showerror("PDF import error", str(exc))

    def open_text_file(self):
        path = filedialog.askopenfilename(
            title="Open plain text to draw",
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            file = Path(path)
            if file.stat().st_size > 65536:
                raise ValueError("File is too large. Please use a short .txt file.")
            raw = file.read_bytes()
            try:
                txt = raw.decode("utf-8-sig")
            except UnicodeDecodeError:
                txt = raw.decode("cp1252")
            self.processed_text = None
            self.text_editor.delete("1.0", "end")
            self.text_editor.insert("1.0", txt)
            self.text_editor.edit_modified(False)
            self.detected_mode = None
            if self.mode.get() not in ("text", "handwriting"):
                self.mode.set("text")
            self.image_path = file
            self.image = None
            self.input_kind = "text"
            self.sketch_paths = []
            self.paths = []
            self.last_opt_stats = None
            self.last_metrics = None
            self._set_export_buttons("disabled")
            self.preview_label.config(image="", text="Click Process and Preview")
            self.preview_label.image = None
            self.status.set(f"Loaded text: {file.name}. Click Process and Preview.")
        except Exception as exc:
            messagebox.showerror("Text file error", str(exc))

    def on_text_modified(self, _event=None):
        if self.text_editor.edit_modified():
            self.text_editor.edit_modified(False)
            if self.mode.get() in ("text", "handwriting") and hasattr(self, "export_button"):
                current_text = self.text_editor.get("1.0", "end-1c")
                if current_text != self.processed_text:
                    self.paths = []
                    self.last_metrics = None
                    self._set_export_buttons("disabled")
                    self.status.set("Text changed. Click Process and Preview again.")

    def render_editor_text(self):
        text = self.text_editor.get("1.0", "end-1c")
        self.image, self.paths, letters, rows = robotic_text_to_paths(text)
        self.processed_text = text
        self.image_path = (
            self.image_path
            if self.input_kind == "text" and self.image_path
            else Path("typed_robotic_text.txt")
        )
        self.input_kind = "text"
        rgb = cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB)
        self.show(Image.fromarray(rgb), self.original_label)
        return letters, rows

    def read_physical_settings(self):
        """Validate physical bed & feed settings (applies to ALL modes)."""
        vals = [
            float(v.get())
            for v in (
                self.width_mm,
                self.height_mm,
                self.margin_mm,
                self.offset_x,
                self.offset_y,
                self.feed,
            )
        ]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("Physical bed settings must be finite numbers.")
        w, h, margin, ox, oy, feed = vals
        if w <= 0 or h <= 0 or margin < 0 or w <= 2 * margin or h <= 2 * margin:
            raise ValueError("Check drawing width, height, and margins.")
        if ox < 0 or oy < 0:
            raise ValueError("Offsets X and Y must be >= 0 (no negative coordinates).")
        if ox + w > MAX_X_MM + BOUND_EPS or oy + h > MAX_Y_MM + BOUND_EPS:
            raise ValueError(
                f"Drawing exceeds bed bounds X=0..{MAX_X_MM:.0f}, Y=0..{MAX_Y_MM:.0f} mm."
            )
        if feed < 1.0 or feed > MAX_REQUESTED_FEED_MM_MIN:
            raise ValueError(f"Feed must be between 1 and {MAX_REQUESTED_FEED_MM_MIN:.0f} mm/min.")
        return w, h, margin, ox, oy, feed

    def read_image_settings(self):
        vals = [float(v.get()) for v in (self.edge, self.min_stroke, self.simplify)]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("Image processing settings must be finite numbers.")
        edge, min_stroke, epsilon = vals
        if not (30 <= edge <= 200) or min_stroke < 0 or epsilon <= 0:
            raise ValueError("Edge threshold must be 30-200, min stroke >= 0, simplify > 0.")
        return edge, min_stroke, epsilon

    def process(self):
        mode = self.mode.get()
        if mode == "sketch" and not self.sketch_paths:
            messagebox.showwarning("No drawing", "Open the Freehand Drawing Pad first.")
            return
        if mode == "game" and not self.paths:
            messagebox.showwarning(
                "No game move", "Open Tic-Tac-Toe and send a grid or move first."
            )
            return
        saved_game_paths = [list(s) for s in self.paths] if mode in ("game", "vector") else []
        if (
            mode not in ("text", "handwriting", "sketch", "game", "vector")
            and self.input_kind != "image"
        ):
            messagebox.showwarning(
                "No input", "Upload an Image, PDF, or use Text/Handwriting/Drawing Pad/Tic-Tac-Toe."
            )
            return

        self.paths = []
        self.last_opt_stats = None
        self.last_metrics = None
        self._set_export_buttons("disabled")
        try:
            self.read_physical_settings()
            if mode == "sketch":
                self.image = sketch_to_image(self.sketch_paths)
                self.paths = [list(stroke) for stroke in self.sketch_paths]
                self.status.set(f"Freehand sketch: {len(self.paths)} direct vector strokes.")
            elif mode == "text":
                letters, rows = self.render_editor_text()
                self.status.set(
                    f"Robotic text: {letters} chars, {len(self.paths)} strokes, {rows} row(s)."
                )
            elif mode == "handwriting":
                text = self.text_editor.get("1.0", "end-1c")
                self.image, self.paths, letters, rows = handwriting_text_to_paths(
                    text, add_variation=self.handwriting_variation.get()
                )
                self.processed_text = text
                self.image_path = (
                    self.image_path
                    if self.input_kind == "text" and self.image_path
                    else Path("typed_handwriting.txt")
                )
                self.input_kind = "text"
                rgb = cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB)
                self.show(Image.fromarray(rgb), self.original_label)
                self.status.set(
                    f"Natural handwriting: {letters} chars, {len(self.paths)} smooth strokes, {rows} row(s)."
                )
            elif mode in ("game", "vector"):
                self.paths = saved_game_paths
                self.status.set(f"Vector tool strokes ready: {len(self.paths)} stroke(s).")
            else:
                edge, min_stroke, epsilon = self.read_image_settings()
                res = process_image_to_paths(
                    self.image,
                    requested_mode=mode,
                    edge=edge,
                    min_stroke=min_stroke,
                    epsilon=epsilon,
                    remove_stripes=self.remove_stripes.get(),
                    use_2opt=self.use_2opt.get(),
                )
                self.paths = res["paths"]
                self.last_opt_stats = res["opt_stats"]
                self.detected_mode = res["detected_mode"]
                if mode == "auto":
                    self.detection_label.set(
                        f"Detected: {MODE_LABELS[self.detected_mode]} | {res['confidence']} confidence\n"
                        f"Reason: {res['reason']}\n(Manual override available)"
                    )
                points = sum(len(p) for p in self.paths)
                eff = MODE_LABELS[res["effective_mode"]]
                opt_note = (
                    f" | 2-Opt saved {self.last_opt_stats['nn_vs_opt_saved_pct']:.1f}% travel"
                    if self.last_opt_stats["nn_vs_opt_saved_pct"] > 0
                    else ""
                )
                self.status.set(
                    f"{eff} ({'Auto' if mode == 'auto' else 'Manual'}): "
                    f"{len(self.paths)} strokes, {points} points{opt_note}."
                )

            self.show(make_plan_preview(self.image.shape, self.paths), self.preview_label)
            self.refresh_job_estimator()
            self._set_export_buttons("normal")
        except Exception as exc:
            messagebox.showerror("Processing error", str(exc))
            self.status.set("Processing failed. Please adjust settings.")

    def prepare_for_ugs(self):
        if self.image is None or not self.paths:
            messagebox.showwarning("No drawing", "Process an image, PDF, or text first.")
            return
        try:
            width, height, margin, offset_x, offset_y, feed = self.read_physical_settings()
            code, strokes = generate_gcode(
                self.paths,
                self.image.shape,
                width,
                height,
                margin,
                feed,
                offset_x,
                offset_y,
                with_pen_control=True,
            )
            feed_warning = (
                f"\nNOTE: Requested F{feed:g}; GRBL caps axis speed at {GRBL_AXIS_MAX_MM_MIN:.0f} mm/min."
                if feed > GRBL_AXIS_MAX_MM_MIN
                else ""
            )
            est = self.last_metrics["duration_label"] if self.last_metrics else "N/A"
            acknowledged = messagebox.askyesno(
                "Prepare pen-control job for UGS",
                "This writes an OFFLINE motion/servo G-code file; it does NOT start UGS or move hardware.\n\n"
                f"Strokes: {strokes} | Est. time: {est}\n"
                f"Box: X={offset_x:.1f}..{offset_x + width:.1f} mm, Y={offset_y:.1f}..{offset_y + height:.1f} mm\n"
                f"Pen UP: {PEN_UP} | Pen DOWN: {PEN_DOWN}\n"
                "Confirm physical work zero (0, 0) and pen UP before pressing Play in UGS."
                + feed_warning
                + "\n\nCreate file for UGS?",
            )
            if not acknowledged:
                return

            path = save_to_ugs_handoff(code, self.image_path.stem if self.image_path else "drawing")
            self.root.clipboard_clear()
            self.root.clipboard_append(str(path))
            self.root.update_idletasks()
            if os.name == "nt":
                try:
                    subprocess.Popen(["explorer.exe", f"/select,{path}"])
                except OSError:
                    pass
            self.status.set(f"UGS handoff ready: {path.name} | path copied. NOT sent to Arduino.")
            messagebox.showinfo(
                "Prepared for UGS",
                f"File created:\n{path}\n\nPath copied to clipboard. Open in UGS and press Play when ready.",
            )
        except Exception as exc:
            messagebox.showerror("UGS handoff blocked", str(exc))

    def export(self, with_pen_control=False):
        if self.image is None or not self.paths:
            messagebox.showwarning("No drawing", "Process an image, PDF, or text first.")
            return
        try:
            width, height, margin, x_offset, y_offset, feed = self.read_physical_settings()
            code, strokes = generate_gcode(
                self.paths,
                self.image.shape,
                width,
                height,
                margin,
                feed,
                x_offset,
                y_offset,
                with_pen_control=with_pen_control,
            )
            if with_pen_control:
                est = self.last_metrics["duration_label"] if self.last_metrics else "N/A"
                sure = messagebox.askyesno(
                    "Confirm physical G-code export",
                    f"Create OFFLINE pen-control G-code ({strokes} strokes, est. {est})?\n\n"
                    f" - Pen UP: {PEN_UP} | Pen DOWN: {PEN_DOWN}\n"
                    " - Bed: X=0..230 mm, Y=0..190 mm (no negative moves)\n"
                    " - Confirm physical work zero (0, 0) in UGS before running.",
                )
                if not sure:
                    return
            suffix = "_plot.gcode" if with_pen_control else "_preview.gcode"
            filename = (self.image_path.stem if self.image_path else "drawing") + suffix
            target = filedialog.asksaveasfilename(
                defaultextension=".gcode",
                initialfile=filename,
                filetypes=[("G-code files", "*.gcode")],
            )
            if not target:
                return
            Path(target).write_text(code, encoding="ascii")
            self.status.set(
                f"Exported {strokes} strokes to {Path(target).name} "
                f"({'PEN CONTROL' if with_pen_control else 'PREVIEW ONLY'})"
            )
            messagebox.showinfo("G-code exported", f"Saved validated G-code:\n{target}")
        except Exception as exc:
            messagebox.showerror("Export blocked", str(exc))


def main():
    parser = argparse.ArgumentParser(description="CNC Plotter Studio")
    parser.add_argument(
        "--web", action="store_true", help="Run Local Web Dashboard only (no Tkinter window)"
    )
    parser.add_argument(
        "--port", type=int, default=8080, help="Port for Local Web Dashboard (default: 8080)"
    )
    parser.add_argument(
        "--send",
        metavar="FILE.gcode",
        help="Plot a G-code file straight to the Arduino from the terminal (no window, no UGS)",
    )
    parser.add_argument(
        "--serial-port", help="Arduino serial port for --send (Windows COM3, Linux /dev/ttyUSB0)"
    )
    parser.add_argument(
        "--baud", type=int, default=DP_BAUD, help="Baud rate for --send (default: 115200)"
    )
    parser.add_argument(
        "--dry-run", action="store_true", help="--send: only check the file, do not connect"
    )
    parser.add_argument(
        "--yes", action="store_true", help="--send: skip the 'pen is at 0,0' question"
    )
    parser.add_argument(
        "--resume", action="store_true", help="--send: resume a stopped plot without asking"
    )
    parser.add_argument(
        "--restart", action="store_true", help="--send: forget a stopped plot and start over"
    )
    parser.add_argument(
        "--unlock", action="store_true", help="--send: send $X if GRBL starts in ALARM state"
    )
    args = parser.parse_args()

    if args.send:
        sys.exit(dp_cli_run(args))

    if args.web or not TKINTER_AVAILABLE:
        srv = LocalWebDashboardServer(host="0.0.0.0", port=args.port)
        local_url, lan_url = srv.start()
        print("CNC Plotter Studio Local Web Dashboard running:")
        print(f"  Local:   {local_url}")
        print(f"  Wi-Fi:   {lan_url}")
        print("Press Ctrl+C to stop.")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            srv.stop()
        return

    root = tk.Tk()
    PlotterApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

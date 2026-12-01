#!/usr/bin/env python3
"""Validate Nav2 map YAML metadata and the referenced PGM image."""
import argparse
import math
from pathlib import Path

import yaml


def _pgm_token(data, offset):
    """Read one PGM header token, skipping whitespace and # comments."""
    size = len(data)
    while offset < size:
        if data[offset] in b" \t\r\n\v\f":
            offset += 1
        elif data[offset:offset + 1] == b"#":
            newline = data.find(b"\n", offset)
            if newline < 0:
                raise ValueError("unterminated PGM comment")
            offset = newline + 1
        else:
            break
    start = offset
    while offset < size and data[offset] not in b" \t\r\n\v\f#":
        offset += 1
    if start == offset:
        raise ValueError("incomplete PGM header")
    return data[start:offset], offset


def inspect_pgm(path):
    """Return (magic, width, height, max_value), rejecting truncated images."""
    data = Path(path).read_bytes()
    magic, pos = _pgm_token(data, 0)
    if magic not in (b"P2", b"P5"):
        raise ValueError("map image must be a P2 or P5 PGM file")
    values = []
    for _ in range(3):
        token, pos = _pgm_token(data, pos)
        try:
            values.append(int(token))
        except ValueError as exc:
            raise ValueError("PGM width, height and max value must be integers") from exc
    width, height, max_value = values
    if width <= 0 or height <= 0 or not 1 <= max_value <= 65535:
        raise ValueError("PGM dimensions and max value are outside valid ranges")
    pixel_count = width * height
    if magic == b"P2":
        pixels = []
        while True:
            try:
                token, pos = _pgm_token(data, pos)
            except ValueError:
                break
            try:
                pixels.append(int(token))
            except ValueError as exc:
                raise ValueError("PGM contains a non-integer pixel") from exc
            if len(pixels) > pixel_count:
                raise ValueError("PGM contains more pixels than its dimensions")
        if len(pixels) != pixel_count:
            raise ValueError("PGM pixel count does not match its dimensions")
        if any(pixel < 0 or pixel > max_value for pixel in pixels):
            raise ValueError("PGM pixel value exceeds max value")
    else:
        if pos >= len(data) or data[pos] not in b" \t\r\n\v\f":
            raise ValueError("PGM binary header has no pixel-data separator")
        if data[pos:pos + 2] == b"\r\n":
            pos += 2
        else:
            pos += 1
        bytes_per_pixel = 1 if max_value < 256 else 2
        expected = pixel_count * bytes_per_pixel
        if len(data) - pos < expected:
            raise ValueError("PGM binary pixel data is truncated")
        pixels = data[pos:pos + expected]
        if bytes_per_pixel == 1:
            pixel_max = max(pixels, default=0)
        else:
            pixel_max = max((int.from_bytes(pixels[i:i + 2], "big")
                              for i in range(0, expected, 2)), default=0)
        if pixel_max > max_value:
            raise ValueError("PGM pixel value exceeds max value")
    return magic.decode("ascii"), width, height, max_value


def validate_map_yaml(yaml_path):
    yaml_path = Path(yaml_path).expanduser().resolve()
    if not yaml_path.is_file():
        raise ValueError(f"map YAML does not exist: {yaml_path}")
    try:
        data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"cannot read map YAML: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("map YAML root must be a mapping")
    image = data.get("image")
    if not isinstance(image, str) or not image.strip():
        raise ValueError("map YAML must contain a non-empty image path")
    image_path = Path(image).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    image_path = image_path.resolve()
    if not image_path.is_file():
        raise ValueError(f"referenced map image does not exist: {image_path}")

    resolution = data.get("resolution")
    if (isinstance(resolution, bool) or not isinstance(resolution, (int, float))
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError("resolution must be a finite positive number")
    origin = data.get("origin")
    if (not isinstance(origin, list) or len(origin) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in origin)):
        raise ValueError("origin must contain exactly three finite numbers")
    for key in ("occupied_thresh", "free_thresh"):
        value = data.get(key)
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not 0.0 <= value <= 1.0):
            raise ValueError(f"{key} must be a number between 0 and 1")
    if data["free_thresh"] >= data["occupied_thresh"]:
        raise ValueError("free_thresh must be lower than occupied_thresh")
    negate = data.get("negate", 0)
    if isinstance(negate, bool):
        negate = int(negate)
    if not isinstance(negate, int) or negate not in (0, 1):
        raise ValueError("negate must be 0 or 1")
    mode = data.get("mode", "trinary")
    if mode not in ("trinary", "scale", "raw"):
        raise ValueError("mode must be trinary, scale or raw")
    pgm = inspect_pgm(image_path) if image_path.suffix.lower() == ".pgm" else None
    return (yaml_path, image_path, float(resolution),
            tuple(float(v) for v in origin), pgm)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", help="Path to map.yaml")
    args = parser.parse_args()
    try:
        yaml_path, image_path, resolution, origin, pgm = validate_map_yaml(args.map_yaml)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"Map YAML: {yaml_path}")
    print(f"Map image: {image_path}")
    print(f"Resolution: {resolution} m/cell")
    print(f"Origin: {origin}")
    if pgm:
        print(f"PGM: {pgm[0]} {pgm[1]}x{pgm[2]}, max={pgm[3]}")
    print("Map metadata and image structure are valid; map quality still requires RViz inspection.")


if __name__ == "__main__":
    main()

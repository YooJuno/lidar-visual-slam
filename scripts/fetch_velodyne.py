#!/usr/bin/env python3
"""Download Velodyne scans for one sequence from the official KITTI Odometry ZIP."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path, PurePosixPath
import re
import shutil
from tempfile import NamedTemporaryFile
import time
from urllib.request import Request, urlopen
from zipfile import ZipFile


ARCHIVE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip"
INDEX_BYTES = 16_000_000
RANGE_BYTES = 128 * 1024 * 1024


def read_range(interval, archive, expected=None):
    for retry in range(4):
        try:
            with urlopen(Request(ARCHIVE, headers={"Range": f"bytes={interval}"}), timeout=45) as response:
                match = re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)", response.headers.get("Content-Range", ""))
                if response.status != 206 or match is None:
                    raise OSError("KITTI server did not honor byte ranges")
                start, end, size = map(int, match.groups())
                etag = response.headers.get("ETag")
                if expected is None:
                    if end != size - 1 or end - start + 1 != INDEX_BYTES:
                        raise OSError("Unexpected ZIP index range")
                elif (size, etag) != expected or interval != f"{start}-{end}":
                    raise OSError("KITTI archive or requested range changed")
                with archive.open("r+b") as stream:
                    stream.seek(start)
                    shutil.copyfileobj(response, stream, length=1024 * 1024)
                    if stream.tell() != end + 1:
                        raise OSError("Incomplete KITTI range")
                return size, etag
        except OSError:
            if retry == 3:
                raise
            time.sleep(2 ** retry)


def archive_ranges(members, partial):
    spans = [(item.header_offset, item.header_offset + item.compress_size + 512) for item in members]
    if partial:
        merged = []
        for start, end in sorted(spans):
            if merged and start <= merged[-1][1] + 1024 * 1024:
                merged[-1][1] = max(merged[-1][1], end)
            else:
                merged.append([start, end])
    else:
        merged = [(min(start for start, _ in spans), max(end for _, end in spans))]
    for start, end in merged:
        for left in range(start, end, RANGE_BYTES):
            yield left, min(left + RANGE_BYTES, end) - 1


def fetch(sequence, output, cache, workers, frames):
    cache.mkdir(parents=True, exist_ok=True)
    archive = cache / f"{sequence}.zip"
    reuse_ranges = archive.exists()
    archive.touch(exist_ok=True)
    fingerprint = read_range(f"-{INDEX_BYTES}", archive)
    prefix = f"dataset/sequences/{sequence}/velodyne/"
    with ZipFile(archive) as central:
        entries = {PurePosixPath(item.filename).name: item for item in central.infolist()
                   if item.filename.startswith(prefix) and re.fullmatch(r"\d{6}\.bin",
                                                                         item.filename[len(prefix):])}
        selected = {f"{frame:06d}.bin" for frame in frames} if frames else entries.keys()
        if not selected or not selected <= entries.keys():
            raise ValueError("Requested frame is absent from the official KITTI sequence")
        wanted = [entries[name] for name in sorted(selected)]
    ranges = tuple(archive_ranges(wanted, partial=bool(frames)))
    archive_stamp = re.sub(r"[^a-f0-9-]", "", fingerprint[1] or "") or str(fingerprint[0])
    range_cache = cache / f"ranges-{sequence}-{archive_stamp}"
    range_cache.mkdir(exist_ok=True)

    def fetch_range(bounds):
        start, end = bounds
        stamp = range_cache / f"{start}-{end}"
        if not reuse_ranges or not stamp.exists():
            read_range(stamp.name, archive, fingerprint)
            stamp.touch()

    transferred = sum(end - start + 1 for start, end in ranges)
    print(f"KITTI {sequence}: {len(wanted)} scans, up to {transferred / 1e9:.2f} GB across {len(ranges)} ranges",
          flush=True)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        for number, _ in enumerate(pool.map(fetch_range, ranges), 1):
            if number % 8 == 0 or number == len(ranges):
                print(f"Ranges: {number}/{len(ranges)}", flush=True)

    output.mkdir(parents=True, exist_ok=True)
    with ZipFile(archive) as source:
        for number, entry in enumerate(wanted, 1):
            destination = output / PurePosixPath(entry.filename).name
            if destination.is_file() and destination.stat().st_size == entry.file_size:
                continue
            with NamedTemporaryFile(dir=output, delete=False) as temporary:
                path = Path(temporary.name)
                try:
                    with source.open(entry) as scan:
                        shutil.copyfileobj(scan, temporary, length=1024 * 1024)
                    temporary.close()
                    path.replace(destination)
                finally:
                    path.unlink(missing_ok=True)
            if number % 500 == 0:
                print(f"Extracted {number}/{len(wanted)} scans", flush=True)
    print(f"Available: {len(wanted)} scans in {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence", type=int, choices=range(22), metavar="00–21")
    parser.add_argument("output", type=Path, help="destination velodyne directory")
    parser.add_argument("--cache", type=Path, default=Path("data/velodyne-cache"))
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--frame", type=int, action="append", default=[], help="download only this frame (repeatable)")
    args = parser.parse_args()
    if not 1 <= args.workers <= 16 or any(frame < 0 for frame in args.frame):
        parser.error("Use 1–16 workers and nonnegative frame indices")
    fetch(f"{args.sequence:02d}", args.output, args.cache, args.workers, args.frame)


if __name__ == "__main__":
    main()

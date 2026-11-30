#!/usr/bin/env python3
"""Stage a KITTI stereo recording with its official LiDAR extrinsics and reference."""

import argparse
import errno
from pathlib import Path
import shutil
from zipfile import ZipFile


def write_if_missing(path, data):
    if path.exists():
        if path.read_bytes() != data:
            raise FileExistsError(f"Existing data differs: {path}")
        return
    path.write_bytes(data)


def stage(sequence, cameras, calibration_zip, poses_zip, output):
    prefix = f"dataset/sequences/{sequence}/"
    with ZipFile(calibration_zip) as archive:
        calibration = archive.read(prefix + "calib.txt")
        timestamps = archive.read(prefix + "times.txt")
    if not any(line.startswith(b"Tr:") for line in calibration.splitlines()):
        raise ValueError("Use KITTI's separate calibration archive containing Tr")
    if (cameras / "times.txt").read_bytes().split() != timestamps.split():
        raise ValueError("Stereo timestamps differ from the official calibration archive")
    frame_count = len(timestamps.splitlines())
    with ZipFile(poses_zip) as archive:
        reference = archive.read(f"dataset/poses/{sequence}.txt")
    if len(reference.splitlines()) != frame_count:
        raise ValueError("Reference pose count does not match the recording")

    output.mkdir(parents=True, exist_ok=True)
    for folder in ("image_0", "image_1"):
        (output / folder).mkdir(exist_ok=True)
        for index in range(frame_count):
            filename = f"{index:06d}.png"
            source = cameras / folder / filename
            destination = output / folder / filename
            if destination.exists():
                if not source.samefile(destination) and source.read_bytes() != destination.read_bytes():
                    raise FileExistsError(f"Existing image differs: {destination}")
                continue
            try:
                destination.hardlink_to(source)
            except OSError as error:
                if error.errno != errno.EXDEV:
                    raise
                shutil.copy2(source, destination)
    write_if_missing(output / "calib.txt", calibration)
    write_if_missing(output / "times.txt", timestamps)
    write_if_missing(output / "groundtruth.txt", reference)
    print(f"Staged KITTI {sequence}: {frame_count} calibrated stereo pairs")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence", type=int, choices=range(11), metavar="00–10")
    parser.add_argument("stereo_directory", type=Path)
    parser.add_argument("calibration_zip", type=Path)
    parser.add_argument("poses_zip", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    stage(f"{args.sequence:02d}", args.stereo_directory, args.calibration_zip, args.poses_zip, args.output)


if __name__ == "__main__":
    main()

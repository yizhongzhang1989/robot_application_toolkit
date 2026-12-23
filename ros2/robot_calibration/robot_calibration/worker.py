"""Owned, cancellable offline calibration worker. No ROS or robot connections."""

import argparse
import json

from .sessions import CalibrationSessions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--toolkit", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    parser.add_argument("--session", required=True)
    args = parser.parse_args()
    import cv2

    cv2.setNumThreads(1)
    store = CalibrationSessions(args.root, args.toolkit, args.mode)
    result = store.solve(args.session)
    print(json.dumps({"id": result["id"], "status": result["status"]}))


if __name__ == "__main__":
    main()

"""Export YOLO11n weights to NCNN format for Raspberry Pi 5."""

import argparse
from pathlib import Path
from ultralytics import YOLO


ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = ROOT / "models"
WEIGHTS_PATH = MODELS_DIR / "yolo11n.pt"
MODEL_NAME = "yolo11n_ncnn_model"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export YOLO11n to NCNN.")
    parser.add_argument(
        "--imgsz",
        type=int,
        default=640,
        help="Square input size; positive multiple of 32 (640 for Pi FPS, 1280 for distant targets)",
    )
    parser.add_argument(
        "--weights",
        type=Path,
        default=WEIGHTS_PATH,
        help="Path to YOLO11n .pt weights",
    )
    args = parser.parse_args()
    if args.imgsz <= 0 or args.imgsz % 32 != 0:
        parser.error("--imgsz must be a positive multiple of 32")
    return args


def main() -> None:
    args = parse_args()
    MODELS_DIR.mkdir(parents=True, exist_ok=True)

    model = YOLO(str(args.weights))
    exported_path = model.export(
        format="ncnn",
        imgsz=args.imgsz,
        project=str(MODELS_DIR),
        name=MODEL_NAME,
        exist_ok=True,
    )
    output_dir = Path(exported_path)
    if not output_dir.is_absolute():
        output_dir = ROOT / output_dir

    required_files = (output_dir / "model.ncnn.param", output_dir / "model.ncnn.bin")
    missing_files = [path for path in required_files if not path.is_file()]
    if missing_files:
        missing = ", ".join(str(path) for path in missing_files)
        raise FileNotFoundError(f"NCNN export is missing required file(s): {missing}")

    print(f"NCNN model exported to: {output_dir} (imgsz={args.imgsz})")
    for path in required_files:
        print(f"Verified: {path} ({path.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()

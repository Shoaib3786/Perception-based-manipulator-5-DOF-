"""Fine-tune YOLO26n-seg on the six-class RoboArm dataset."""
import argparse
from pathlib import Path
from ultralytics import YOLO


def main():
    directory = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=directory.parent / "model_Fit_dataset/data.yaml")
    parser.add_argument("--weights", default="yolo26n-seg.pt")
    parser.add_argument("--epochs", type=int, default=1)
    parser.add_argument("--batch", type=int, default=2, help="Images per batch. Default: 2.")
    parser.add_argument("--workers", type=int, default=0, help="Data loader worker processes. Default: 0.")
    parser.add_argument("--device", help="CUDA device index or 'cpu'. Default: automatic.")
    parser.add_argument("--project", type=Path, default=directory / "runs")
    parser.add_argument("--name", default="yolo26n_seg_smoke")
    args = parser.parse_args()

    data = args.data.expanduser().resolve()
    if not data.is_file():
        parser.error(f"Dataset YAML does not exist: {data}")
    if args.epochs < 1 or args.batch < 1 or args.workers < 0:
        parser.error("--epochs and --batch must be positive, and --workers must be nonnegative")

    model = YOLO(args.weights)
    model.train(
        data=str(data),
        epochs=args.epochs,
        imgsz=640,
        batch=args.batch,
        workers=args.workers,
        cache=False,
        device=args.device,
        project=str(args.project.expanduser().resolve()),
        name=args.name,
    )


if __name__ == "__main__":
    main()

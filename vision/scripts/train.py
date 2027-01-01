"""Fine-tune a small YOLO-OBB model and export it to ONNX."""
import argparse
from pathlib import Path

from ultralytics import YOLO, settings


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--weights", default="yolo26n-obb.pt")
    p.add_argument("--epochs", type=int, default=100)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--batch", type=int, default=16)
    p.add_argument("--hours", type=float, help="stop after this many hours")
    p.add_argument("--device", default=None, help="0 for the first GPU, cpu, or mps")
    p.add_argument("--out", type=Path, default=Path("runs"))
    p.add_argument("--name", default="butts")
    p.add_argument("--resume", action="store_true", help="continue a stopped run, and skip a finished one")
    a = p.parse_args()
    settings.update({"sync": False})
    weights = a.out / a.name / "weights"
    if a.resume and weights.with_name("done").exists():
        return print(a.name, "is already done")
    if a.resume and (weights / "last.pt").exists():
        try:
            YOLO(weights / "last.pt").train(resume=True)
        except AssertionError as e:                        # training had finished, only the export was missing
            print(e)
    else:
        YOLO(a.weights).train(data=str(a.data), epochs=a.epochs, time=a.hours, imgsz=a.imgsz, batch=a.batch,
            device=a.device, project=str(a.out.resolve()), name=a.name, exist_ok=True,
            # Butts have no preferred direction on the ground, and light varies a lot outdoors.
            degrees=180, flipud=0.5, hsv_v=0.5, scale=0.4, mosaic=0.5, close_mosaic=3, workers=2, plots=False)
    best = YOLO(weights / "best.pt")
    print("exported", best.export(format="onnx", imgsz=a.imgsz, simplify=False))
    weights.with_name("done").touch()


if __name__ == "__main__":
    main()

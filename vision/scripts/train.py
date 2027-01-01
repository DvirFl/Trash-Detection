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
    a = p.parse_args()
    settings.update({"sync": False})
    model = YOLO(a.weights)
    model.train(data=str(a.data), epochs=a.epochs, time=a.hours, imgsz=a.imgsz, batch=a.batch,
                device=a.device, project=str(a.out.resolve()), name=a.name, exist_ok=True,
                # Butts have no preferred direction on the ground, and light varies a lot outdoors.
                degrees=180, flipud=0.5, hsv_v=0.5, scale=0.4, mosaic=0.5, close_mosaic=3, workers=2, plots=False)
    best = YOLO(a.out / a.name / "weights" / "best.pt")
    print("exported", best.export(format="onnx", imgsz=a.imgsz, simplify=False))


if __name__ == "__main__":
    main()

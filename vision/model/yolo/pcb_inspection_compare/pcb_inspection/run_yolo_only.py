"""PCB 사진마다 YOLO를 한 번 실행한다. config.py에서 PCB 학습 가중치를 선택한다."""
import numpy as np
from PIL import Image
from ultralytics import YOLO

import config


class YoloOnlyInspector:
    def __init__(self):
        self.yolo = YOLO(str(config.YOLO_WEIGHTS))

    def inspect(self, image_path):
        # 두 방식에 같은 PCB 영역, 색 순서, 신뢰도 기준을 적용한다.
        with Image.open(image_path) as source:
            image = source.convert("RGB")
        if config.ROI is not None:
            image = image.crop(config.ROI)
        bgr = np.array(image)[:, :, ::-1]
        prediction = self.yolo.predict(bgr, conf=config.YOLO_CONF, verbose=False)[0]
        detections = []
        for box in prediction.boxes:
            label = config.YOLO_CLASSES[int(box.cls.item())]
            confidence = float(box.conf.item())
            xyxy = tuple(map(int, box.xyxy[0].tolist()))
            detections.append((label, confidence, xyxy))

        # 박스가 없으면 정상 판정. 여러 개면 결합 방식과 같이 최고 확신도를 대표 판정으로 쓴다.
        label = max(detections, key=lambda item: item[1])[0] if detections else "normal"
        return {"label": label, "detections": detections}


if __name__ == "__main__":
    from run_compare import run
    run("yolo_only", YoloOnlyInspector)

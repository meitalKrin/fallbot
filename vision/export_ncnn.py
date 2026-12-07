from ultralytics import YOLO
YOLO("yolo26n-pose.pt").export(format="ncnn", imgsz=640)
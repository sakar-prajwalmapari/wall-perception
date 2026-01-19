from ultralytics import YOLO

# Load trained model
model = YOLO("yolo11n.pt")   # path to your trained weights

# Run inference
results = model.predict(
    source=0,  # image, folder, video, or webcam (0)
    conf=0.25,
    save=True,             # saves results
    show=True              # displays results
)

print("Prediction complete")

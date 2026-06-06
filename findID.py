import cv2

print("Scanning available cameras...")
print("Press 'q' to close current camera preview and move to next.\n")

available_cameras = []

for i in range(10):
    print(f"Trying camera ID {i}...")

    cap = cv2.VideoCapture(i)

    if not cap.isOpened():
        print(f"Camera ID {i} not available.\n")
        continue

    ret, frame = cap.read()

    if not ret:
        print(f"Camera ID {i} opened but cannot read frames.\n")
        cap.release()
        continue

    print(f"Camera ID {i} is working!")
    available_cameras.append(i)

    window_name = f"Camera ID {i}"

    while True:
        ret, frame = cap.read()

        if not ret:
            print(f"Lost connection to camera ID {i}")
            break

        cv2.imshow(window_name, frame)

        key = cv2.waitKey(1) & 0xFF

        # Nhấn q để chuyển sang camera tiếp theo
        if key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
    print()

print("Available cameras:", available_cameras)
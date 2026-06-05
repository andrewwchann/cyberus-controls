import cv2

for cam_id in [0, 1]:
    cap = cv2.VideoCapture(cam_id)
    ret, frame = cap.read()

    if ret:
        small = cv2.resize(frame, (820, 616))
        cv2.imshow(f"Camera {cam_id}", small)
        print(f"Showing camera {cam_id}. Cover one lens and press any key.")
        cv2.waitKey(0)

    cap.release()

cv2.destroyAllWindows()
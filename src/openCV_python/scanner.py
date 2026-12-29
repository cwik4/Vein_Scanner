import cv2
import numpy as np
import urllib.request
import os

ESP_IP = "10.25.16.236"
CAPTURE_URL = f"http://{ESP_IP}/capture"

def set_cam_param(var, val):
    try:
        urllib.request.urlopen(f"http://{ESP_IP}/control?var={var}&val={val}", timeout=1)
    except Exception:
        pass

# Kill auto exposure/gain/white balance & force higher quality
set_cam_param("aec", 0)
set_cam_param("aec2", 0)
set_cam_param("agc", 0)
set_cam_param("awb", 0)
set_cam_param("ae_level", -2)
set_cam_param("gainceiling", 0)
set_cam_param("agc_gain", 0)
set_cam_param("aec_value", 60)
set_cam_param("framesize", 8)   # 8 = VGA (640x480), 9 = SVGA (800x600)
set_cam_param("quality", 10)    # 10 = best quality / least compression

cv2.namedWindow("Tuning")
cv2.createTrackbar("Exposure", "Tuning", 60, 400, lambda x: set_cam_param("aec_value", max(1, x)))
cv2.createTrackbar("Gain", "Tuning", 0, 10, lambda x: set_cam_param("agc_gain", x))
cv2.createTrackbar("Clip Limit (x0.5)", "Tuning", 6, 20, lambda x: None)
cv2.createTrackbar("Tile Size", "Tuning", 8, 16, lambda x: None)

os.makedirs("captures", exist_ok=True)
save_count = 0

print("Live tuning active. Press 's' to save, 'q' to quit.")

while True:
    try:
        with urllib.request.urlopen(CAPTURE_URL, timeout=5) as resp:
            jpg = resp.read()
        frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            continue

        clip = max(1, cv2.getTrackbarPos("Clip Limit (x0.5)", "Tuning")) * 0.5
        tile = max(2, cv2.getTrackbarPos("Tile Size", "Tuning"))

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=(tile, tile))
        enhanced = clahe.apply(gray)

        veins_bright = cv2.bitwise_not(enhanced)
        cyber_render = cv2.applyColorMap(veins_bright, cv2.COLORMAP_OCEAN)

        cv2.imshow("1. Raw IR Grayscale", gray)
        cv2.imshow("2. CLAHE Enhanced", enhanced)
        cv2.imshow("3. Cyberpunk Render", cyber_render)
    except Exception as e:
        print(f"Frame error: {e}")

    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
        break
    elif key == ord("s"):
        cv2.imwrite(f"captures/raw_{save_count:03d}.png", gray)
        cv2.imwrite(f"captures/clahe_{save_count:03d}.png", enhanced)
        print(f"Saved frame pair #{save_count}")
        save_count += 1

cv2.destroyAllWindows()
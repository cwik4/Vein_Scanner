import cv2
import numpy as np
import urllib.request


URL = "http://192.168.1.51/stream"

print("Łączenie ze strumieniem wideo...")
cap = cv2.VideoCapture(URL)

clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

while True:
    ret, frame = cap.read()
    if not ret:
        print("Utracono klatkę lub połączenie. Sprawdź IP.")
        break

    # 1. Konwersja do skali szarości (odrzucamy ewentualny szum kolorów)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # 2. Lekkie rozmycie, żeby zlikwidować cyfrowe ziarno matrycy
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    # 3. Aplikacja CLAHE (Wyciąganie żył)
    enhanced = clahe.apply(blurred)
    cyber_render = cv2.applyColorMap(enhanced, cv2.COLORMAP_WINTER)

    # Wyświetlanie okien
    cv2.imshow("1. Surowy Obraz z Filtrem IR", gray)
    cv2.imshow("2. Analiza CLAHE (Czysty kontrast)", enhanced)
    cv2.imshow("3. Interfejs Koncowy (Cyberpunk)", cyber_render)

    # Naciśnij 'q' aby wyjść
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
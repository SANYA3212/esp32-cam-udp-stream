"""
Приёмник UDP-видео от ESP32-CAM.

Запуск:
    pip install opencv-python numpy
    python udp_receiver.py              # ищет плату широковещательно
    python udp_receiver.py 192.168.1.57 # или сразу по IP платы

Клавиши в окне:
    Esc / q  — выход
    b        — вкл/выкл программное осветление (CLAHE)
    n        — вкл/выкл шумоподавление
    + / -    — гамма (светлее / темнее)
    s        — сохранить текущий кадр в JPG
"""

import select
import socket
import struct
import sys
import os
import time

# Защита от «JPEG-бомб»: не декодировать картинки больше 2048x2048 (ставится ДО import cv2)
os.environ.setdefault("OPENCV_IO_MAX_IMAGE_PIXELS", str(2048 * 2048))

import cv2
import numpy as np

PORT = 5000
HEADER = struct.Struct("<HBB")  # frame_id, номер куска, всего кусков
HELLO_INTERVAL = 1.0            # раз в секунду напоминаем плате, куда слать
STALE_AFTER = 0.5               # недособранный кадр старше 0,5 с выбрасываем


def make_gamma_lut(gamma: float) -> np.ndarray:
    inv = 1.0 / gamma
    return np.array([((i / 255.0) ** inv) * 255 for i in range(256)], dtype=np.uint8)


def main() -> None:
    target = sys.argv[1] if len(sys.argv) > 1 else "255.255.255.255"

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind(("", PORT))
    sock.setblocking(False)

    print(f"Слушаю UDP-порт {PORT}, HELLO -> {target}:{PORT}")

    # Принимаем кадры только от одной платы: от указанного IP или от первой, что прислала кадр
    auto_pin = target == "255.255.255.255"
    camera_ip = None if auto_pin else target
    last_camera_packet = 0.0
    if auto_pin:
        print("Автопоиск: привязка к первой плате, приславшей кадр. "
              "Надёжнее указать IP платы: python udp_receiver.py <IP>")

    pending = {}          # frame_id -> {"count": n, "chunks": {i: bytes}, "t": время}
    last_hello = 0.0
    last_fid = None
    last_frame_time = 0.0
    frame = None

    shown = lost = broken = 0
    fps, fps_count, fps_t = 0.0, 0, time.time()

    enhance = True
    denoise = True
    gamma = 1.2
    lut = make_gamma_lut(gamma)
    clahe = cv2.createCLAHE(clipLimit=1.5, tileGridSize=(8, 8))  # больше clipLimit = сильнее и шумнее

    cv2.namedWindow("ESP32-CAM UDP", cv2.WINDOW_NORMAL)

    while True:
        now = time.time()
        if now - last_hello >= HELLO_INTERVAL:
            try:
                sock.sendto(b"HELLO", (target, PORT))
            except OSError as e:
                print("Не удалось отправить HELLO:", e)
            last_hello = now

        # Ждём пакеты не дольше 10 мс, затем забираем то, что уже пришло.
        # Ограничение по времени — чтобы окно обновлялось, даже если пакеты идут сплошным потоком.
        select.select([sock], [], [], 0.01)
        newest = None                     # (fid, jpeg) самого свежего собранного кадра
        deadline = time.time() + 0.02
        while time.time() < deadline:
            try:
                data, addr = sock.recvfrom(2048)
            except BlockingIOError:
                break                     # очередь пуста
            except ConnectionResetError:  # Windows иногда так сообщает о недоставке
                continue

            if len(data) < HEADER.size or data.startswith(b"HELLO"):
                continue  # своё же HELLO
            if camera_ip is not None and addr[0] != camera_ip:
                continue  # пакет не от нашей платы

            fid, idx, count = HEADER.unpack_from(data)
            if count == 0 or idx >= count:
                continue
            if camera_ip is None:
                camera_ip = addr[0]
                print(f"Плата найдена: {camera_ip}, пакеты от других адресов игнорируются")
            last_camera_packet = time.time()
            entry = pending.setdefault(fid, {"count": count, "chunks": {}, "t": time.time()})
            if count != entry["count"]:
                continue  # противоречивый пакет — не даём ему сломать сборку кадра
            entry["chunks"][idx] = data[HEADER.size:]

            if len(entry["chunks"]) == entry["count"]:
                jpeg = b"".join(entry["chunks"][i] for i in range(entry["count"]))
                del pending[fid]
                if last_fid is not None:
                    gap = (fid - last_fid) & 0xFFFF
                    if gap == 0 or gap >= 0x8000:
                        continue          # старый кадр пришёл позже нового — пропускаем
                    lost += gap - 1 if gap < 1000 else 0
                last_fid = fid
                fps_count += 1
                newest = jpeg             # декодируем только последний

        now = time.time()
        # Плата молчит 3 с (перезагрузилась, сменила IP) — в режиме автопоиска ищем заново
        if auto_pin and camera_ip is not None and now - last_camera_packet > 3.0:
            print(f"Плата {camera_ip} молчит — снова ищу плату")
            camera_ip = None
            pending.clear()
            last_fid = None
        if newest is not None:
            try:
                img = cv2.imdecode(np.frombuffer(newest, np.uint8), cv2.IMREAD_COLOR)
            except cv2.error:
                img = None    # повреждённый или слишком большой JPEG
            if img is None or img.shape[0] > 2048 or img.shape[1] > 2048:
                broken += 1
            else:
                frame = img
                last_frame_time = now
                shown += 1

        # Выбрасываем недособранные (потерянные) кадры
        for fid in [f for f, e in pending.items() if now - e["t"] > STALE_AFTER]:
            del pending[fid]

        if now - fps_t >= 1.0:
            fps = fps_count / (now - fps_t)
            fps_count, fps_t = 0, now

        if frame is not None:
            view = frame
            if denoise:
                # Сглаживает шум, но сохраняет края. Делаем ДО осветления, иначе шум усилится.
                view = cv2.bilateralFilter(view, 5, 35, 35)
            if enhance:
                lab = cv2.cvtColor(view, cv2.COLOR_BGR2LAB)
                l, a, b = cv2.split(lab)
                l = clahe.apply(l)
                view = cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)
            if gamma != 1.0:
                view = cv2.LUT(view, lut)
            view = view.copy()

            total = shown + lost
            loss_pct = 100.0 * lost / total if total else 0.0
            text = (f"FPS {fps:4.1f}  lost {lost} ({loss_pct:.1f}%)  gamma {gamma:.1f}  "
                    f"enhance {'on' if enhance else 'off'}  denoise {'on' if denoise else 'off'}")
            cv2.putText(view, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(view, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            if now - last_frame_time > 1.0:
                cv2.putText(view, "NO SIGNAL", (8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            cv2.imshow("ESP32-CAM UDP", view)
        else:
            blank = np.zeros((240, 480, 3), np.uint8)
            cv2.putText(blank, "Waiting for ESP32-CAM...", (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.imshow("ESP32-CAM UDP", blank)

        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            break
        if key == ord("b"):
            enhance = not enhance
        elif key == ord("n"):
            denoise = not denoise
        elif key in (ord("+"), ord("=")):
            gamma = min(3.0, gamma + 0.1)
            lut = make_gamma_lut(gamma)
        elif key == ord("-"):
            gamma = max(0.3, gamma - 0.1)
            lut = make_gamma_lut(gamma)
        elif key == ord("s") and frame is not None:
            name = time.strftime("esp32cam_%Y%m%d_%H%M%S.jpg")
            cv2.imwrite(name, view)
            print("Сохранено:", name)

        if cv2.getWindowProperty("ESP32-CAM UDP", cv2.WND_PROP_VISIBLE) < 1:
            break

    sock.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

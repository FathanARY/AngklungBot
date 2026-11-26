#!/usr/bin/env python3
import os
import sys


def _ensure_project_venv():
    """Alihkan ke .venv Python 3.12 jika interpreter saat ini belum memiliki cv2/mediapipe."""
    if os.environ.get("_ROBOTIK_VENV_REEXEC") == "1":
        return
    try:
        import cv2  # noqa: F401
        import mediapipe as mp  # noqa: F401

        if not hasattr(mp, "solutions"):
            raise ImportError("mediapipe.solutions tidak tersedia")
    except ImportError:
        project_dir = os.path.dirname(os.path.abspath(__file__))
        venv_python = os.path.join(project_dir, ".venv", "bin", "python")
        if os.path.exists(venv_python) and os.path.abspath(sys.executable) != os.path.abspath(venv_python):
            os.environ["_ROBOTIK_VENV_REEXEC"] = "1"
            os.execv(venv_python, [venv_python, os.path.abspath(__file__), *sys.argv[1:]])


_ensure_project_venv()

os.environ["TF_CPP_MIN_LOG_LEVEL"] = "3"
os.environ["GLOG_minloglevel"] = "2"
if sys.platform.startswith("linux") and os.environ.get("DISPLAY"):
    # Wheel PyPI opencv-contrib-python hanya menyertakan plugin Qt 'xcb' (via XWayland)
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")

import argparse
import time
import cv2
import mediapipe as mp
import numpy as np
import serial
import serial.tools.list_ports

# ==========================================
# 1. KONFIGURASI KOMUNIKASI SERIAL (ARDUINO/ESP32)
# ==========================================
BAUD_RATE = 9600
ARDUINO_BOOT_DELAY = 2.0
WINDOW_NAME = "Angklung Servo Controller (105-Points)"

NAMA_SERVO_NADA = {
    1: "Servo 1 (Do)",
    2: "Servo 2 (Re)",
    3: "Servo 3 (Mi)",
    4: "Servo 4 (Fa)",
    5: "Servo 5 (Sol)",
    6: "Servo 6 (La)",
    7: "Servo 7 (Si)",
    8: "Servo 8 (Do Tinggi)",
}


def deteksi_port_serial(port_override=None):
    """Cari port serial USB (Arduino/ESP32) secara otomatis sesuai OS."""
    if port_override:
        return port_override

    env_port = os.environ.get("SERIAL_PORT", "").strip()
    if env_port:
        return env_port

    for port in serial.tools.list_ports.comports():
        dev = port.device or ""
        desc = (port.description or "").lower()
        # Abaikan /dev/ttyS* bawaan motherboard Linux; prioritaskan perangkat USB serial
        if port.vid is not None or any(k in dev for k in ("ttyACM", "ttyUSB", "cu.usb")) or any(
            k in desc for k in ("arduino", "esp32", "ch340", "cp210", "ftdi", "usb")
        ):
            return dev
    return None


def buka_koneksi_serial(port_name, baud_rate=BAUD_RATE, silent_if_missing=False, wait_boot=True):
    if not port_name:
        if not silent_if_missing:
            print("[INFO] Tidak ada Arduino/ESP32 terdeteksi di port USB.")
            print("[INFO] Program berjalan dalam MODE SIMULASI (tanpa alat fisik).")
        return None, 0.0

    try:
        conn = serial.Serial(port_name, baud_rate, timeout=0.1, write_timeout=0.5)
        if wait_boot:
            time.sleep(ARDUINO_BOOT_DELAY)  # Tunggu mikrokontroler selesai reset saat koneksi dibuka
            conn.reset_input_buffer()
            conn.reset_output_buffer()
            ready_at = 0.0
        else:
            ready_at = time.monotonic() + ARDUINO_BOOT_DELAY
        print(f"[INFO] Berhasil terhubung ke mikrokontroler di {port_name} ({baud_rate} baud)")
        return conn, ready_at
    except Exception as e:
        if not silent_if_missing:
            print(f"[WARNING] Port {port_name} gagal dibuka ({e}).")
            print("[INFO] Program berjalan dalam MODE SIMULASI (tanpa alat fisik).")
        return None, 0.0


def tutup_serial_aman(ser):
    if ser is not None:
        try:
            if ser.is_open:
                ser.close()
        except Exception:
            pass


def kirim_perintah_servo(ser, kode_nada):
    """
    Mengirimkan karakter '1'-'8' untuk menggerakkan servo nada terkait,
    atau '0' untuk menghentikan semua servo.
    Mengembalikan (ser, berhasil). Jika koneksi putus, ser ditutup dan dikembalikan None.
    """
    pesan = f"{kode_nada}\n"
    if ser is not None and ser.is_open:
        try:
            if ser.in_waiting:
                ser.reset_input_buffer()
            ser.write(pesan.encode("utf-8"))
            print(f"[SERIAL TX] Mengirim kode: {kode_nada}")
            return ser, True
        except Exception as e:
            print(f"[ERROR] Gagal kirim serial ({e}). Koneksi putus, akan mencoba sambung ulang...")
            tutup_serial_aman(ser)
            return None, False
    print(f"[SERIAL TX] Mengirim kode: {kode_nada} (simulasi/terputus)")
    return ser, False


# ==========================================
# 2. ADAPTIVE VELOCITY SMOOTHER (ANTI-NYANGKUT)
# ==========================================
class AdaptivePointFilter:
    def __init__(self, min_alpha=0.40, max_alpha=0.95, velocity_scale=20.0):
        self.min_alpha = min_alpha
        self.max_alpha = max_alpha
        self.velocity_scale = velocity_scale
        self.prev_pts = None

    def update(self, raw_pts):
        if self.prev_pts is None:
            self.prev_pts = raw_pts.copy()
            return raw_pts

        smoothed = {}
        for i in range(21):
            curr = np.array(raw_pts[i], dtype=np.float32)
            prev = np.array(self.prev_pts[i], dtype=np.float32)
            dist = np.linalg.norm(curr - prev)

            dynamic_alpha = np.clip(
                self.min_alpha + (dist / self.velocity_scale) * (self.max_alpha - self.min_alpha),
                self.min_alpha,
                self.max_alpha,
            )

            new_pt = dynamic_alpha * curr + (1.0 - dynamic_alpha) * prev
            smoothed[i] = (int(new_pt[0]), int(new_pt[1]))

        self.prev_pts = smoothed.copy()
        return smoothed

    def reset(self):
        self.prev_pts = None


# ==========================================
# 3. ANALISIS 3D TEKUKAN & SUDUT JARI
# ==========================================
def sudut_3d(a, b, c):
    v1 = np.array([a.x - b.x, a.y - b.y, a.z - b.z])
    v2 = np.array([c.x - b.x, c.y - b.y, c.z - b.z])
    norm = np.linalg.norm(v1) * np.linalg.norm(v2)
    if norm < 1e-6:
        return 0.0
    return float(np.degrees(np.arccos(np.clip(np.dot(v1, v2) / norm, -1.0, 1.0))))


def jarak_3d(a, b):
    return float(np.linalg.norm(np.array([a.x - b.x, a.y - b.y, a.z - b.z])))


def evaluasi_jari_dan_sudut(world_landmarks, screen_landmarks):
    w_lm = world_landmarks.landmark
    s_lm = screen_landmarks.landmark
    fingers_open = []
    finger_angles = []

    # 1. Jempol
    angle_thumb = sudut_3d(w_lm[1], w_lm[2], w_lm[4])
    dist_thumb_pinky = jarak_3d(w_lm[4], w_lm[17])
    dist_mcp_pinky = jarak_3d(w_lm[2], w_lm[17])
    dist_thumb_index_mcp = jarak_3d(w_lm[4], w_lm[5])

    thumb_open = (angle_thumb > 135.0) and (dist_thumb_pinky > dist_mcp_pinky * 1.1) and (dist_thumb_index_mcp > 0.035)
    fingers_open.append(thumb_open)
    finger_angles.append(int(angle_thumb))

    # 2. Empat Jari Utama
    finger_specs = [
        (5, 6, 7, 8),     # Telunjuk
        (9, 10, 11, 12),  # Tengah
        (13, 14, 15, 16), # Manis
        (17, 18, 19, 20), # Kelingking
    ]

    for mcp, pip, dip, tip in finger_specs:
        angle_pip = sudut_3d(w_lm[mcp], w_lm[pip], w_lm[tip])
        dist_tip_wrist = jarak_3d(w_lm[tip], w_lm[0])
        dist_pip_wrist = jarak_3d(w_lm[pip], w_lm[0])
        not_curled_down = s_lm[tip].y < s_lm[pip].y

        is_open = (angle_pip > 135.0) and (dist_tip_wrist > dist_pip_wrist * 1.08) and not_curled_down
        fingers_open.append(is_open)
        finger_angles.append(int(angle_pip))

    return fingers_open, finger_angles


def tentukan_nada(fingers):
    jempol, telunjuk, tengah, manis, kelingking = fingers
    jumlah_terbuka = sum(fingers)

    if not jempol and telunjuk and not tengah and not manis and not kelingking:
        return 1
    elif not jempol and telunjuk and tengah and not manis and not kelingking:
        return 2
    elif not jempol and telunjuk and tengah and manis and not kelingking:
        return 3
    elif not jempol and telunjuk and tengah and manis and kelingking:
        return 4
    elif jumlah_terbuka == 5:
        return 5
    elif jempol and not telunjuk and not tengah and not manis and kelingking:
        return 6
    elif jempol and telunjuk and not tengah and not manis and not kelingking:
        return 7
    elif jumlah_terbuka == 0:
        return 8
    return 0  # 0 berarti tidak ada servo yang aktif (Diam)


# ==========================================
# 4. GENERATOR 105 TITIK (ULTRA-DENSE MESH)
# ==========================================
FINGER_CHAINS = [
    [0, 1, 2, 3, 4],     # Jempol
    [0, 5, 6, 7, 8],     # Telunjuk
    [0, 9, 10, 11, 12],  # Tengah
    [0, 13, 14, 15, 16], # Manis
    [0, 17, 18, 19, 20], # Kelingking
]

PALM_CONNECTIONS = [
    (5, 9), (9, 13), (13, 17), (1, 5), (0, 9), (0, 13),
]


def draw_ultra_dense_hand(frame, pts, fingers_open, finger_angles):
    palm_x = (pts[0][0] + pts[5][0] + pts[9][0] + pts[13][0] + pts[17][0]) // 5
    palm_y = (pts[0][1] + pts[5][1] + pts[9][1] + pts[13][1] + pts[17][1]) // 5
    palm_center = (palm_x, palm_y)

    for u, v in PALM_CONNECTIONS:
        cv2.line(frame, pts[u], pts[v], (130, 130, 130), 1, cv2.LINE_AA)
        for step in range(1, 4):
            t = step / 4.0
            px = int(pts[u][0] * (1 - t) + pts[v][0] * t)
            py = int(pts[u][1] * (1 - t) + pts[v][1] * t)
            cv2.circle(frame, (px, py), 3, (200, 200, 0), -1, cv2.LINE_AA)

    for base in [0, 1, 5, 9, 13, 17]:
        cv2.line(frame, palm_center, pts[base], (100, 100, 100), 1, cv2.LINE_AA)
        mid_palm = ((palm_center[0] + pts[base][0]) // 2, (palm_center[1] + pts[base][1]) // 2)
        cv2.circle(frame, mid_palm, 3, (255, 200, 0), -1, cv2.LINE_AA)

    cv2.circle(frame, palm_center, 6, (255, 255, 0), -1, cv2.LINE_AA)

    pip_joints = [3, 6, 10, 14, 18]

    for f_idx, chain in enumerate(FINGER_CHAINS):
        is_open = fingers_open[f_idx]
        angle = finger_angles[f_idx]

        line_color = (180, 255, 180) if is_open else (80, 120, 255)
        sub_pt_color = (0, 255, 120) if is_open else (0, 140, 255)

        for i in range(len(chain) - 1):
            u, v = chain[i], chain[i + 1]
            p1, p2 = pts[u], pts[v]

            cv2.line(frame, p1, p2, line_color, 2, cv2.LINE_AA)

            for step in range(1, 5):
                t = step / 5.0
                ix = int(p1[0] * (1 - t) + p2[0] * t)
                iy = int(p1[1] * (1 - t) + p2[1] * t)
                cv2.circle(frame, (ix, iy), 3, sub_pt_color, -1, cv2.LINE_AA)

        pip_pt = pts[pip_joints[f_idx]]
        text_color = (0, 255, 0) if is_open else (0, 80, 255)
        cv2.putText(
            frame,
            f"{angle}d",
            (pip_pt[0] + 8, pip_pt[1] - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            text_color,
            1,
            cv2.LINE_AA,
        )

    tip_indices = [4, 8, 12, 16, 20]
    for i in range(21):
        if i in tip_indices:
            f_idx = tip_indices.index(i)
            core_color = (0, 255, 0) if fingers_open[f_idx] else (0, 0, 255)
            cv2.circle(frame, pts[i], 7, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(frame, pts[i], 5, core_color, -1, cv2.LINE_AA)
        else:
            cv2.circle(frame, pts[i], 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(frame, pts[i], 4, (0, 0, 220), -1, cv2.LINE_AA)


# ==========================================
# 5. KONFIGURASI KAMERA LAPTOP
# ==========================================
def buka_kamera(camera_index=None):
    """Buka kamera laptop dengan backend V4L2 + MJPG di Linux agar resolusi 720p berjalan lancar."""
    if camera_index is None:
        env_cam = os.environ.get("CAMERA_INDEX", "").strip()
        kandidat = [int(env_cam)] if env_cam.isdigit() else [0, 1, 2, 3]
    else:
        kandidat = [camera_index]

    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY

    for idx in kandidat:
        cap = cv2.VideoCapture(idx, backend)
        if not cap.isOpened():
            cap.release()
            continue

        # Kamera laptop (HP Wide Vision HD) butuh FOURCC MJPG agar bisa 1280x720 (YUYV mentok 640x480)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS, 30)

        ok, frame = cap.read()
        if ok and frame is not None:
            actual_h, actual_w = frame.shape[:2]
            actual_fps = cap.get(cv2.CAP_PROP_FPS)
            print(f"[INFO] Kamera aktif di index {idx} ({actual_w}x{actual_h} @ {actual_fps:.0f} FPS)")
            return cap

        cap.release()

    return None


# ==========================================
# 6. PIPELINE UTAMA
# ==========================================
def parse_args():
    parser = argparse.ArgumentParser(description="Kontrol Servo Angklung via Hand Tracking")
    parser.add_argument("--camera", type=int, default=None, help="Index kamera (default: otomatis cari mulai dari 0)")
    parser.add_argument("--port", type=str, default=None, help="Port serial Arduino/ESP32 (mis. /dev/ttyUSB0 atau /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=BAUD_RATE, help=f"Baud rate serial (default: {BAUD_RATE})")
    return parser.parse_args()


def main():
    args = parse_args()

    port_name = deteksi_port_serial(args.port)
    ser, serial_ready_at = buka_koneksi_serial(port_name, baud_rate=args.baud, wait_boot=True)

    cap = buka_kamera(args.camera)
    if cap is None:
        print("[ERROR] Kamera laptop tidak bisa dibuka. Pastikan tidak sedang dipakai aplikasi lain.")
        tutup_serial_aman(ser)
        sys.exit(1)

    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        model_complexity=1,
        min_detection_confidence=0.70,
        min_tracking_confidence=0.55,
    )

    point_filter = AdaptivePointFilter()
    stable_servo = 0
    candidate_servo = 0
    gesture_counter = 0
    last_sent_servo = -1
    DEBOUNCE_FRAMES = 5
    failed_reads = 0
    had_serial = ser is not None
    last_reconnect_attempt = 0.0
    RECONNECT_INTERVAL = 2.0

    print("Sistem Kontrol Servo Angklung Aktif. Tekan 'q' atau ESC untuk keluar.")

    try:
        while cap.isOpened():
            now = time.monotonic()

            # Coba sambung ulang otomatis (non-blocking) jika sebelumnya terhubung lalu sempat putus
            if had_serial and ser is None and (now - last_reconnect_attempt >= RECONNECT_INTERVAL):
                last_reconnect_attempt = now
                new_port = deteksi_port_serial(args.port)
                if new_port:
                    ser, serial_ready_at = buka_koneksi_serial(
                        new_port, baud_rate=args.baud, silent_if_missing=True, wait_boot=False
                    )
                    if ser is not None:
                        last_sent_servo = -1  # Kirim ulang state terbaru setelah Arduino selesai boot

            # Selesaikan inisialisasi buffer setelah Arduino selesai reset pasca-reconnect
            if ser is not None and serial_ready_at > 0.0 and now >= serial_ready_at:
                try:
                    ser.reset_input_buffer()
                    ser.reset_output_buffer()
                    serial_ready_at = 0.0
                except Exception:
                    tutup_serial_aman(ser)
                    ser = None
                    serial_ready_at = 0.0

            success, frame = cap.read()
            if not success or frame is None:
                failed_reads += 1
                if failed_reads >= 10:
                    print("[ERROR] Gagal membaca frame dari kamera secara berulang.")
                    break
                continue
            failed_reads = 0

            frame = cv2.flip(frame, 1)
            h, w, _ = frame.shape
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            rgb_frame.flags.writeable = False
            results = hands.process(rgb_frame)
            rgb_frame.flags.writeable = True

            detected_servo = 0
            fingers_status = [False] * 5
            finger_angles = [0] * 5

            if results.multi_hand_landmarks and results.multi_hand_world_landmarks:
                hand_lm = results.multi_hand_landmarks[0]
                world_lm = results.multi_hand_world_landmarks[0]

                raw_pts = {i: (int(lm.x * w), int(lm.y * h)) for i, lm in enumerate(hand_lm.landmark)}
                smooth_pts = point_filter.update(raw_pts)

                fingers_status, finger_angles = evaluasi_jari_dan_sudut(world_lm, hand_lm)
                detected_servo = tentukan_nada(fingers_status)

                draw_ultra_dense_hand(frame, smooth_pts, fingers_status, finger_angles)
            else:
                point_filter.reset()
                detected_servo = 0

            # Debounce agar relay tidak berpindah liar saat transisi jari
            if detected_servo == candidate_servo:
                gesture_counter += 1
                if gesture_counter >= DEBOUNCE_FRAMES:
                    stable_servo = candidate_servo
            else:
                candidate_servo = detected_servo
                gesture_counter = 0

            # Kirim perintah ke Serial HANYA ketika state berubah dan Arduino siap
            if stable_servo != last_sent_servo:
                if ser is None or serial_ready_at == 0.0:
                    ser, _ = kirim_perintah_servo(ser, stable_servo)
                    last_sent_servo = stable_servo

            # Tampilan UI Status Servo
            if stable_servo != 0:
                label_text = f"Aktif: {NAMA_SERVO_NADA[stable_servo]} [Kode: {stable_servo}]"
                box_color = (0, 255, 0)
            else:
                label_text = "Standby: Semua Servo Berhenti [Kode: 0]"
                box_color = (0, 165, 255)

            cv2.rectangle(frame, (20, 20), (520, 115), (0, 0, 0), -1)
            cv2.putText(frame, label_text, (35, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.75, box_color, 2, cv2.LINE_AA)

            nama_jari = ["Jmp", "Tlj", "Tgh", "Mns", "Klk"]
            status_str = " | ".join([f"{n}:{'LURUS' if s else 'TEKUK'}" for n, s in zip(nama_jari, fingers_status)])
            cv2.putText(frame, status_str, (35, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (220, 220, 220), 1, cv2.LINE_AA)

            cv2.imshow(WINDOW_NAME, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        # Pastikan semua servo berhenti saat program ditutup
        if ser is not None and ser.is_open:
            ser, _ = kirim_perintah_servo(ser, 0)
        tutup_serial_aman(ser)
        cap.release()
        cv2.destroyAllWindows()
        hands.close()


if __name__ == "__main__":
    main()

"""Standalone chessboard capture for the Pi 5. Needs no other files from this repo.

Copy it anywhere on the Pi and run it from a desktop session (it opens a window):
    python3 capture_calibration.py
Images are saved to calib_images/ in the folder you run it from.
"""

from pathlib import Path
import cv2
import numpy as np
from libcamera import Transform
from picamera2 import Picamera2

# --- Configuration ---
OUTPUT_DIR = Path("calib_images")
TARGET_SHOTS = 25
BOARD_SIZE: tuple[int, int] = (8, 5)  # Inner corners (columns, rows)

# 1920x1080 sensor mode downscaled to 1280x720 output. The flight camera must use the same mode.
SENSOR_W, SENSOR_H = 1920, 1080
FRAME_W, FRAME_H = 1280, 720
VFLIP = False

WINDOW_NAME = "IMX219 Calibration Capture"
BAR_HEIGHT = 70

# Shared mouse click state
clicked_action: str | None = None
active_buttons: dict[str, tuple[int, int, int, int]] = {}


def on_mouse(event: int, x: int, y: int, flags: int, param: object) -> None:
    global clicked_action
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    for action, (x1, y1, x2, y2) in active_buttons.items():
        if x1 <= x <= x2 and y1 <= y <= y2:
            clicked_action = action
            break


def draw_button(
    canvas: np.ndarray,
    rect: tuple[int, int, int, int],
    label: str,
    bg_color: tuple[int, int, int],
) -> None:
    x1, y1, x2, y2 = rect
    cv2.rectangle(canvas, (x1, y1), (x2, y2), bg_color, -1)
    cv2.rectangle(canvas, (x1, y1), (x2, y2), (255, 255, 255), 2)
    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
    tx = x1 + (x2 - x1 - tw) // 2
    ty = y1 + (y2 - y1 + th) // 2
    cv2.putText(canvas, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)


def main() -> None:
    global clicked_action, active_buttons
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    # Start counting after any existing images in calib_images/
    saved_count = len(list(OUTPUT_DIR.glob("calib_*.jpg")))

    # Configure Picamera2 for 1920x1080 sensor mode downscaled to 1280x720 RGB888
    picam2 = Picamera2()
    has_sensor_mode = any(m.get("size") == (SENSOR_W, SENSOR_H) for m in picam2.sensor_modes)
    if not has_sensor_mode:
        available = [m.get("size") for m in picam2.sensor_modes]
        picam2.close()
        raise RuntimeError(
            f"Required sensor mode {(SENSOR_W, SENSOR_H)} is not available. "
            f"Available sensor modes: {available}"
        )

    config = picam2.create_preview_configuration(
        main={"format": "RGB888", "size": (FRAME_W, FRAME_H)},
        sensor={"output_size": (SENSOR_W, SENSOR_H)},
        transform=Transform(vflip=VFLIP),
    )
    picam2.configure(config)
    picam2.start()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, FRAME_W, FRAME_H + BAR_HEIGHT)
    cv2.setMouseCallback(WINDOW_NAME, on_mouse)

    mode = "LIVE"  # "LIVE" or "REVIEW"
    captured_raw: np.ndarray | None = None
    review_preview: np.ndarray | None = None
    corners_found = False

    try:
        while saved_count < TARGET_SHOTS:
            if mode == "LIVE":
                frame = picam2.capture_array()
                display = frame.copy()
                status_text = f"Shot {saved_count + 1} / {TARGET_SHOTS}  |  Hold board steady, then click CAPTURE (or press SPACE)"
                status_color = (240, 240, 240)
            else:
                display = review_preview.copy()
                if corners_found:
                    status_text = f"{BOARD_SIZE[0] * BOARD_SIZE[1]}/{BOARD_SIZE[0] * BOARD_SIZE[1]} corners detected! Click SAVE (S) or DELETE (D)"
                    status_color = (80, 230, 80)
                else:
                    status_text = "WARNING: Corners NOT found. Click DELETE (D) and retake"
                    status_color = (80, 80, 255)

            # Build bottom control bar
            bar = np.full((BAR_HEIGHT, FRAME_W, 3), 30, dtype=np.uint8)
            cv2.putText(
                bar, status_text, (20, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.65, status_color, 2
            )

            active_buttons = {}
            y1, y2 = FRAME_H + 12, FRAME_H + BAR_HEIGHT - 12

            if mode == "LIVE":
                cap_rect = (FRAME_W - 290, y1, FRAME_W - 130, y2)
                quit_rect = (FRAME_W - 115, y1, FRAME_W - 20, y2)
                active_buttons = {"CAPTURE": cap_rect, "QUIT": quit_rect}
                draw_button(bar, (cap_rect[0], 12, cap_rect[2], BAR_HEIGHT - 12), "CAPTURE", (180, 110, 20))
                draw_button(bar, (quit_rect[0], 12, quit_rect[2], BAR_HEIGHT - 12), "QUIT", (70, 70, 70))
            else:
                save_rect = (FRAME_W - 310, y1, FRAME_W - 170, y2)
                del_rect = (FRAME_W - 155, y1, FRAME_W - 20, y2)
                active_buttons = {"SAVE": save_rect, "DELETE": del_rect}
                draw_button(bar, (save_rect[0], 12, save_rect[2], BAR_HEIGHT - 12), "SAVE", (40, 150, 40))
                draw_button(bar, (del_rect[0], 12, del_rect[2], BAR_HEIGHT - 12), "DELETE", (40, 40, 190))

            canvas = np.vstack((display, bar))
            cv2.imshow(WINDOW_NAME, canvas)

            key = cv2.waitKey(1) & 0xFF
            action = clicked_action
            clicked_action = None

            if mode == "LIVE":
                if action == "QUIT" or key in (ord("q"), 27):
                    break
                if action == "CAPTURE" or key == 32:  # SPACE
                    captured_raw = frame.copy()
                    gray = cv2.cvtColor(captured_raw, cv2.COLOR_BGR2GRAY)
                    corners_found, corners = cv2.findChessboardCorners(
                        gray,
                        BOARD_SIZE,
                        cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
                    )
                    review_preview = captured_raw.copy()
                    if corners_found:
                        cv2.drawChessboardCorners(review_preview, BOARD_SIZE, corners, True)
                    mode = "REVIEW"

            elif mode == "REVIEW":
                if action == "SAVE" or key in (ord("s"), 13):  # S or Enter
                    saved_count += 1
                    out_path = OUTPUT_DIR / f"calib_{saved_count:02d}.jpg"
                    # Save the clean raw frame without the colored corner overlay
                    cv2.imwrite(str(out_path), captured_raw)
                    print(f"Saved: {out_path.name} ({saved_count}/{TARGET_SHOTS})")
                    mode = "LIVE"
                elif action == "DELETE" or key in (ord("d"), 8, 27):  # D, Backspace, or ESC
                    print("Discarded frame.")
                    mode = "LIVE"

    finally:
        picam2.stop()
        cv2.destroyAllWindows()
        print(f"Done. Total saved images in {OUTPUT_DIR.resolve()}: {saved_count}")


if __name__ == "__main__":
    main()

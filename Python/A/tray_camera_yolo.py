import os
import sys
os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")
os.environ.setdefault("YOLO_CONFIG_DIR", "/tmp/ultralytics")
import json
import time
import threading
import cv2 as cv
import numpy as np
Cam = int(os.environ.get("TRAY_CAM", 1))
Yolo_Conf = 0.35
Overlap_Thresh = 0.25
Tries = 10
Delay = 1.0
Gap = 0.5
Maxage = 1.0
Retry = 5.0
Scan_delay = 1.5
Scan_frames = 3
Dir = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(Dir, "slot_config.json")
POS_CFG = os.path.join(Dir, "slot_positions.json")
BEST_PT = os.path.join(Dir, "best.pt")
_X_VALS = [340.0, 420.0, 500.0, 580.0, 660.0]
def _build_default_coords():
    coords = {}
    slot_idx = 1
    for row, y in enumerate([-420.0, -280.0, -100.0]):
        for x in _X_VALS:
            coords[f"slot_{slot_idx}"] = [x, y, 180.0]
            slot_idx += 1
    return coords
def load_robot_coords():
    coords = _build_default_coords()
    if os.path.exists(POS_CFG):
        try:
            with open(POS_CFG, "r") as f:
                saved = json.load(f)
                if isinstance(saved, dict) and saved:
                    coords.update(saved)
        except Exception as e:
            print(f"[TRAY WARNING] Error reading {POS_CFG}: {e}")
    return coords
from aruco_tray_tracker import TrayArucoTracker
_tracker = TrayArucoTracker()
_ref_robot_coords = None
_ref_boxes = None

def get_tracker():
    return _tracker

def get_ref_robot_coords():
    global _ref_robot_coords
    if _ref_robot_coords is None:
        _ref_robot_coords = load_robot_coords()
    return _ref_robot_coords

def dynamic_robot_coords():
    ref = get_ref_robot_coords()
    return _tracker.transform_robot_coords(ref)

def dynamic_boxes():
    ref = boxes()
    return _tracker.transform_slot_boxes(ref)
_yolo_model = None
_yolo_failed = False
def get_yolo_model():
    global _yolo_model, _yolo_failed
    if _yolo_model is not None:
        return _yolo_model
    if _yolo_failed:
        return None
    if not os.path.exists(BEST_PT):
        print(f"[TRAY YOLO ERROR] Model file not found at: {BEST_PT}.")
        _yolo_failed = True
        return None
    try:
        from ultralytics import YOLO
        print(f"[TRAY YOLO] Loading YOLO model from {BEST_PT}...")
        model = YOLO(BEST_PT)
        print(f"[TRAY YOLO] Model loaded successfully: classes={model.names}")
        _yolo_model = model
        return _yolo_model
    except Exception as exc:
        print(f"[TRAY YOLO ERROR] Could not initialize YOLO: {exc}.")
        _yolo_failed = True
        return None
_cap = None
_frame = None
_view = None
_boxes = None
_st = {}                                                    
_cam = {}                                                    
_detected_cups = []                                                          
_lock = threading.RLock()
_scan_lock = threading.Lock()
_ul = threading.Lock()
_fl = threading.Lock()
_thr = None
_scan_thr = None
_pending_check = {}
_one_shot_done = set()
_go = False
_lost = False
_last = None
_t = 0.0
_next = 0.0
_warned = {}
def _warn(key, msg, every=10.0):
    now = time.time()
    if now - _warned.get(key, 0.0) >= every:
        _warned[key] = now
        print(msg)
def boxes():
    global _boxes
    if _boxes is None:
        _boxes = {}
        if os.path.exists(CFG):
            try:
                with open(CFG) as f:
                    _boxes = json.load(f)
            except Exception as e:
                print(f"[TRAY ERROR] Cannot load {CFG}: {e}")
    return _boxes
def report():
    b = boxes()
    coords = load_robot_coords()
    print(f"[TRAY] {len(b)} camera slot(s), {len(coords)} robot coordinate(s).")
    miss = sorted(set(b) - set(coords))
    if miss:
        print(f"[TRAY WARNING] No robot coordinates for {miss}, unused.")
check = report                                              
def _backends():
    if sys.platform.startswith("win"):
        return [cv.CAP_DSHOW, cv.CAP_MSMF]
    if sys.platform == "darwin":
        return [cv.CAP_AVFOUNDATION, cv.CAP_ANY]
    return [cv.CAP_ANY]
def _open():
    search_indices = [Cam] + [i for i in [0, 1, 2] if i != Cam]
    for idx in search_indices:
        for be in _backends():
            t = time.time()
            cap = cv.VideoCapture(idx, be)
            if not cap.isOpened():
                cap.release()
                continue
            if sys.platform != "darwin":
                cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
            for _ in range(15):
                ok, f = cap.read()
                if ok and f is not None and f.size > 0:
                    print(f"[TRAY] Camera {idx} ready in {time.time() - t:.1f}s")
                    return cap
                time.sleep(0.1)
            cap.release()
    return None
def _loop():
    global _last, _t, _lost
    fails = 0
    while _go:
        cap = _cap
        if cap is None or not cap.isOpened():
            time.sleep(0.05)
            continue
        ok, f = cap.read()
        if ok and f is not None:
            fails = 0
            with _fl:
                _last, _t = f, time.time()
        else:
            fails += 1
            time.sleep(0.02)
            if fails > 100:
                _lost = True
                fails = 0
def _up():
    global _cap, _thr, _scan_thr, _go, _lost, _next
    with _ul:
        if _cap is not None and _lost:
            print("[TRAY] Camera stopped delivering frames, reopening.")
            _cap.release()
            _cap, _lost = None, False
        if _cap is None or not _cap.isOpened():
            if time.time() < _next:
                return False
            _cap = _open()
            if _cap is None:
                _next = time.time() + RETRY
                _warn("open", f"[TRAY ERROR] Cannot open camera {Cam}.")
                return False
        if _thr is None or not _thr.is_alive():
            _go = True
            _thr = threading.Thread(target=_loop, daemon=True)
            _thr.start()
        if _scan_thr is None or not _scan_thr.is_alive():
            _scan_thr = threading.Thread(target=_scanner_loop, daemon=True)
            _scan_thr.start()
        return True
def _grab(wait=0.05, n=1):
    global _frame
    if not _up():
        return None
    if wait > 0:
        time.sleep(wait)
    deadline = time.time() + 1.0
    seen_ts = set()
    fs = []
    while len(fs) < n and time.time() < deadline:
        with _fl:
            f, t = _last, _t
        if f is not None and time.time() - t < Maxage and t not in seen_ts:
            seen_ts.add(t)
            fs.append(f.astype(np.float32))
        else:
            time.sleep(0.01)
    if not fs:
        _warn("noframe", "[TRAY ERROR] No camera frame.")
        return None
    _frame = (np.mean(fs, axis=0).astype(np.uint8) if len(fs) > 1 else fs[0].astype(np.uint8))
    return _frame
def _box_overlap_check(slot_box, cup_box):
    sx1, sy1, sx2, sy2 = slot_box
    cx1, cy1, cx2, cy2 = cup_box
    cup_mid_x = (cx1 + cx2) / 2.0
    cup_mid_y = (cy1 + cy2) / 2.0
    center_in = (sx1 <= cup_mid_x <= sx2 and sy1 <= cup_mid_y <= sy2)
    inter_x1 = max(sx1, cx1)
    inter_y1 = max(sy1, cy1)
    inter_x2 = min(sx2, cx2)
    inter_y2 = min(sy2, cy2)
    inter_w = max(0, inter_x2 - inter_x1)
    inter_h = max(0, inter_y2 - inter_y1)
    inter_area = inter_w * inter_h
    cup_area = max(1, (cx2 - cx1) * (cy2 - cy1))
    ratio = inter_area / float(cup_area)
    return (center_in or ratio >= Overlap_Thresh), ratio

def _assign_cups_to_slots(clamped_boxes, detected_cups):
    """Assign each detected cup to at most one slot (highest overlap, then center distance)."""
    assigned = {}
    for (cx1, cy1, cx2, cy2, conf, label) in detected_cups:
        cup_mid_x = (cx1 + cx2) / 2.0
        cup_mid_y = (cy1 + cy2) / 2.0
        best_slot = None
        best_score = None
        for k, sb in clamped_boxes.items():
            sx1, sy1, sx2, sy2 = sb
            match, ratio = _box_overlap_check(sb, (cx1, cy1, cx2, cy2))
            if not match:
                continue
            center_in = (sx1 <= cup_mid_x <= sx2 and sy1 <= cup_mid_y <= sy2)
            slot_mid_x = (sx1 + sx2) / 2.0
            slot_mid_y = (sy1 + sy2) / 2.0
            dist_sq = (cup_mid_x - slot_mid_x) ** 2 + (cup_mid_y - slot_mid_y) ** 2
            score = (1 if center_in else 0, ratio, -dist_sq)
            if best_score is None or score > best_score:
                best_score = score
                best_slot = k
        if best_slot is not None:
            assigned[best_slot] = max(assigned.get(best_slot, 0.0), conf)
    return assigned
SLOT_PRIORITY = [f"slot_{i}" for i in range(12, 18)] + [f"slot_{i}" for i in range(1, 7)] + [f"slot_{i}" for i in range(7, 12)]
ONE_SHOT_SLOTS = {"slot_12", "slot_13"}

def _ordered_slots(curr_boxes):
    """Return slot names in collision-free placement order (12-17, 1-6, 7-11, then any others)."""
    ordered = [n for n in SLOT_PRIORITY if n in curr_boxes]
    ordered.extend(n for n in curr_boxes if n not in ordered)
    return ordered

def _nxt():
    coords = dynamic_robot_coords()
    curr_boxes = dynamic_boxes()
    for n in _ordered_slots(curr_boxes):
        if _st.get(n) == "free" and n in coords:
            return n
    return None
def _draw():
    global _view
    with _fl:
        f = _last
    if f is None:
        return
    v = f.copy()
    coords = dynamic_robot_coords()
    nx = _nxt()
    curr_boxes = dynamic_boxes()
    with _lock:
        cups_to_draw = list(_detected_cups)
    for (cx1, cy1, cx2, cy2, conf, label) in cups_to_draw:
        cv.rectangle(v, (cx1, cy1), (cx2, cy2), (255, 120, 0), 2)
        cv.putText(v, f"cup {conf:.0%}", (cx1, max(cy1 - 5, 12)),
                   cv.FONT_HERSHEY_SIMPLEX, 0.5, (255, 120, 0), 1)
    for n, (x1, y1, x2, y2) in curr_boxes.items():
        s = _st.get(n, "free")
        if s == "sent":
            txt, col = "sent",      (0, 255, 255)
        elif s == "full":
            txt, col = "full",      (0, 0, 255)
        elif s == "bad":
            txt, col = "check",     (255, 0, 255)
        elif n not in coords:
            txt, col = "no coords", (160, 160, 160)
        elif n == nx:
            txt, col = "next",      (255, 255, 0)
        else:
            txt, col = "free",      (0, 255, 0)
        cv.rectangle(v, (x1, y1), (x2, y2), col, 2)
        cv.putText(v, f"{n}: {txt}", (x1, max(y1 - 10, 12)),
                   cv.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
    _tracker.draw(v)
    ref_coords = get_ref_robot_coords()
    if "slot_1" in ref_coords and "slot_1" in coords:
        r1 = ref_coords["slot_1"]
        c1 = coords["slot_1"]
        delta_str = f"slot_1 ref:{r1} -> live:{c1} (dX:{round(c1[0]-r1[0],1)}, dY:{round(c1[1]-r1[1],1)})"
        cv.putText(v, delta_str, (10, 52), cv.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
    status_text = f"[TRAY YOLO] Model: best.pt | Cups: {len(cups_to_draw)} | Next: {nx or 'None'}"
    cv.putText(v, status_text, (10, 25), cv.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    _view = v
def _scan(n=1, wait=0.05, quiet=False):
    global _detected_cups
    with _scan_lock:
        f = _grab(wait, n)
        if f is None:
            return False
        fh, fw = f.shape[:2]

        _tracker.detect(f)

        model = get_yolo_model()
        if model is None:
            _warn("noyolo", "[TRAY YOLO ERROR] YOLO model not available.")
            return False

        results = {}
        detected_cups = []
        out = []
        curr_boxes = dynamic_boxes()

        try:
            pred = model.predict(f, conf=Yolo_Conf, verbose=False)[0]
            boxes_data = pred.boxes
            if boxes_data is not None and len(boxes_data) > 0:
                for b in boxes_data:
                    xyxy = b.xyxy[0].cpu().numpy()
                    conf = float(b.conf[0].cpu().numpy())
                    cls_id = int(b.cls[0].cpu().numpy())
                    label = model.names.get(cls_id, "cup")
                    detected_cups.append((int(xyxy[0]), int(xyxy[1]), int(xyxy[2]), int(xyxy[3]), conf, label))
            clamped_boxes = {}
            for k, (x1, y1, x2, y2) in curr_boxes.items():
                x1c, y1c = max(0, x1), max(0, y1)
                x2c, y2c = min(fw, x2), min(fh, y2)
                if not (x1c < x2c and y1c < y2c):
                    results[k] = "unknown"
                    out.append(f"{k} unknown")
                    continue
                clamped_boxes[k] = (x1c, y1c, x2c, y2c)
            slot_confs = _assign_cups_to_slots(clamped_boxes, detected_cups)
            for k in clamped_boxes:
                if k in slot_confs:
                    results[k] = "occupied"
                    out.append(f"{k} occupied ({slot_confs[k]:.0%})")
                else:
                    results[k] = "free"
                    out.append(f"{k} free")
        except Exception as exc:
            print(f"[TRAY YOLO ERROR] Inference failed: {exc}.")
            return False
        with _lock:
            prev = dict(_cam)
            _cam.update(results)
            _detected_cups = detected_cups
            # if not quiet or prev != _cam:
            #     print("[SCAN-YOLO] " + ", ".join(out))
        return True
def rescan():
    if not _scan():
        return False
    with _lock:
        for n in boxes():
            if n in _one_shot_done:
                _st[n] = "full"
            elif _st.get(n) != "sent":
                _st[n] = "free" if _cam.get(n) == "free" else "full"
        _draw()
    return True
def start():
    with _lock:
        _st.clear()
        _pending_check.clear()
        _one_shot_done.clear()
    return rescan()
def has_free_slot():
    coords = get_ref_robot_coords()
    b = boxes()
    with _lock:
        for n in _ordered_slots(b):
            if n in _one_shot_done:
                continue
            if _st.get(n) in (None, "free") and n in coords:
                return True
    if rescan():
        with _lock:
            for n in _ordered_slots(b):
                if n in _one_shot_done:
                    continue
                if _st.get(n) in (None, "free") and n in coords:
                    return True
    return False
def take(delay=0.0, frames=2):
    if delay > 0:
        time.sleep(delay)
    if not _scan(n=frames, wait=0.02):
        print("[TRAY] Scan failed — cannot confirm slot occupancy.")
        return None
    coords = dynamic_robot_coords()
    curr_boxes = dynamic_boxes()
    with _lock:
        for slot in curr_boxes:
            if slot in _one_shot_done:
                _st[slot] = "full"
                continue
            if _st.get(slot) == "sent":
                continue
            _st[slot] = "full" if _cam.get(slot) == "occupied" else "free"
        skipped = []
        for n in _ordered_slots(curr_boxes):
            if n in _one_shot_done:
                skipped.append(f"{n}(one-shot done)")
                continue
            if _st.get(n) not in (None, "free"):
                skipped.append(f"{n}(st={_st.get(n)})")
                continue
            if _cam.get(n) == "occupied":
                skipped.append(f"{n}(cam=occupied)")
                continue
            if n not in coords:
                skipped.append(f"{n}(no coords)")
                continue
            _st[n] = "sent"
            _draw()
            if skipped:
                print(f"[TRAY] Skipped before '{n}': {', '.join(skipped)}")
            print(f"[TRAY] Slot '{n}' reserved @ {coords[n]}  |  next free: {_nxt()}")
            return n, [float(v) for v in coords[n]]
    print("[TRAY] No free slot available.")
    return None
reserve = take
def _scanner_loop():
    while _go:
        if _scan(n=1, wait=0.05, quiet=True):
            now = time.time()
            with _lock:
                for slot in dynamic_boxes():
                    if slot in _one_shot_done:
                        _st[slot] = "full"
                        continue
                    if _st.get(slot) == "sent":
                        continue
                    cam_state = _cam.get(slot, "free")
                    if cam_state == "occupied":
                        _st[slot] = "full"
                    else:
                        _st[slot] = "free"

                for n, deadline in list(_pending_check.items()):
                    if n in _one_shot_done:
                        _st[n] = "full"
                        del _pending_check[n]
                    elif _cam.get(n) == "occupied":
                        _st[n] = "full"
                        del _pending_check[n]
                        print(f"[TRAY] ✓ Cup confirmed by YOLO in '{n}'.")
                    elif now > deadline:
                        _st[n] = "free"
                        del _pending_check[n]
                        print(f"[TRAY] ✗ Cup not seen in '{n}' — slot freed for reuse.")
                _draw()
        time.sleep(Gap)
def done(n):
    if n in ONE_SHOT_SLOTS:
        with _lock:
            _one_shot_done.add(n)
            _pending_check.pop(n, None)
            _st[n] = "full"
            _draw()
        print(f"[TRAY] '{n}' marked full (one-shot slot; will not re-run).")
        return
    deadline = time.time() + Delay + Tries * Gap
    with _lock:
        _pending_check[n] = deadline
    print(f"[TRAY] Queued '{n}' for YOLO cup-placement verification (deadline in {Tries * Gap:.0f}s).")
def free(n):
    with _lock:
        if _st.get(n) == "sent":
            _st[n] = "free"
            _draw()
            print(f"[TRAY] Slot '{n}' returned to free (motion aborted).")
drop = free
def verify(n):
    with _lock:
        ok = _scan(n=Scan_frames, wait=0.05)
        _draw()
        if not ok:
            return None
        if _cam.get(n) == "occupied":
            _st[n] = "full"
            return True
        return False
def view():
    _up()
    with _fl:
        f = _last
    if f is not None:
        with _scan_lock:
            _tracker.detect(f)
    _draw()
    return _view
def close():
    global _cap, _go, _thr, _scan_thr
    with _ul:
        _go = False
        if _thr is not None:
            _thr.join(timeout=1.0)
            _thr = None
        if _scan_thr is not None:
            _scan_thr.join(timeout=1.0)
            _scan_thr = None
        if _cap is not None:
            _cap.release()
            _cap = None
def _click(img):
    bx, pts = [], []
    win = "Calibrate Slots | 2 clicks per slot | u undo | q done"
    def mouse(ev, x, y, fl, pr):
        if ev != cv.EVENT_LBUTTONDOWN:
            return
        pts.append((x, y))
        if len(pts) == 2:
            (a, b), (c, d) = pts
            pts.clear()
            if a != c and b != d:
                bx.append([min(a, c), min(b, d), max(a, c), max(b, d)])
                print(f"  slot_{len(bx)} -> {bx[-1]}")
    def draw():
        v = img.copy()
        for i, (x1, y1, x2, y2) in enumerate(bx):
            cv.rectangle(v, (x1, y1), (x2, y2), (0, 220, 60), 2)
            cv.putText(v, f"slot_{i + 1}", (x1, max(y1 - 6, 12)),
                       cv.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        for p in pts:
            cv.circle(v, p, 5, (0, 200, 255), -1)
        return v
    cv.namedWindow(win, cv.WINDOW_NORMAL)
    cv.setMouseCallback(win, mouse)
    while True:
        cv.imshow(win, draw())
        k = cv.waitKey(20) & 0xFF
        if k == ord("q") or cv.getWindowProperty(win, cv.WND_PROP_VISIBLE) < 1:
            break
        if k == ord("u") and bx:
            bx.pop()
            pts.clear()
    cv.destroyWindow(win)
    cv.waitKey(1)
    return bx
def calibrate():
    global _boxes
    print("[TRAY] Draw slot boxes on the tray view.")
    img = _grab(1.5, 5)
    if img is None:
        return False
    bx = _click(img)
    if not bx:
        print("[TRAY] No slots drawn. Nothing saved.")
        return False
    cfg = {f"slot_{i + 1}": b for i, b in enumerate(bx)}
    with open(CFG, "w") as f:
        json.dump(cfg, f, indent=4)
    with _lock:
        _boxes = cfg
        _st.clear()
        _cam.clear()
    print(f"[TRAY] Saved {len(cfg)} slot(s).")
    return True

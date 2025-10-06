#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calib_bev_web.py  —  BEV Calibration (รองรับกล้องเอียง)
- เลือก 4 มุมของสี่เหลี่ยมบน "ระนาบพื้น" (ซ้ายบน→ขวาบน→ขวาล่าง→ซ้ายล่าง)
- กำหนดขนาดจริง (เมตร) + scale (เมตร/พิกเซล)
- ดูพรีวิว BEV (มีกริดและสเกลบาร์) แล้วค่อยกด Save
- ได้ไฟล์ bev_calib.npz: H, scale, Wpx, Hpx, rot90, cam_index
"""
import cv2, numpy as np, time, io, os
from flask import Flask, request, jsonify, render_template_string, send_file

# =============== กล้องที่ใช้คาลิเบรต (หันลงพื้น/มองพื้นเอียงก็ได้) ===============
CAM_INDEX = 0
WIDTH, HEIGHT, FPS = 640, 480, 15

app = Flask(__name__)
cap = None

HTML = """
<!doctype html>
<html>
<head>
  <meta charset="utf-8"/>
  <title>BEV Calibration (Web, supports tilted camera)</title>
  <style>
    body{background:#0b0b0b;color:#eee;font-family:system-ui,sans-serif;margin:0}
    .wrap{max-width:1100px;margin:18px auto;padding:10px}
    .row{display:flex;gap:14px;flex-wrap:wrap}
    .card{background:#121212;border-radius:12px;padding:12px;flex:1;min-width:320px}
    img{max-width:100%;border-radius:8px;background:#000;display:block}
    label{font-size:14px;display:block;margin:6px 0 4px}
    input,select{width:100%;padding:8px;border-radius:8px;border:1px solid #333;background:#1b1b1b;color:#eee}
    button{padding:10px 14px;border:0;border-radius:10px;background:#2d6cdf;color:#fff;font-weight:600;cursor:pointer}
    .pts{font-family:ui-monospace,Menlo,monospace;font-size:12px;background:#0f1524;padding:8px;border-radius:8px}
    .warn{color:#ffcc66}
    .rowbtn{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
  </style>
</head>
<body>
<div class="wrap">
  <h2>BEV Calibration (คลิก 4 มุม: ซ้ายบน → ขวาบน → ขวาล่าง → ซ้ายล่าง)</h2>
  <div class="row">
    <div class="card">
      <p>กล้องเอียงจากพื้นได้ (Homography จัดการให้) — แต่อย่าให้กล้องขยับหลังคาลิเบรต</p>
      <img id="frame" src="/frame.jpg?ts={{ts}}" onclick="addPoint(event)"/>
      <div class="rowbtn">
        <button onclick="refreshImg()">Refresh</button>
        <button onclick="clearPts()">Clear points</button>
        <button onclick="previewBEV()">Preview BEV</button>
      </div>
      <p class="pts">Points: <span id="pts">[]</span></p>
    </div>

    <div class="card">
      <label>ความกว้างจริง (เมตร)</label>
      <input id="w" type="number" step="0.001" value="0.30">
      <label>ความสูงจริง (เมตร)</label>
      <input id="h" type="number" step="0.001" value="0.30">
      <label>สเกล (เมตร/พิกเซล) — 0.005 = 5 มม./px</label>
      <input id="scale" type="number" step="0.0001" value="0.005">
      <label>หมุนภาพก่อนแปลง (0, 90, 180, 270)</label>
      <input id="rot" type="number" value="0">
      <div class="rowbtn">
        <button onclick="saveCalib()">Save calib</button>
      </div>
      <p class="warn" id="msg"></p>
      <hr style="border-color:#222">
      <p style="font-size:13px;opacity:.9">
        เคล็ดลับ: คลิกให้ครบทิศ ซ้ายบน→ขวาบน→ขวาล่าง→ซ้ายล่าง บน “ระนาบพื้นเดียวกับการวิ่งจริง” <br>
        ถ้าพรีวิวยังเอียง ให้ลองใส่ค่า <b>หมุนภาพ</b> (เช่น 90/270) จนกริดตั้งฉากกับขอบ
      </p>
    </div>
  </div>

  <div class="row" style="margin-top:14px">
    <div class="card">
      <h3>BEV Preview</h3>
      <img id="preview" src="/blank.jpg">
    </div>
  </div>
</div>

<script>
let pts = []; // {x,y}*4

function refreshImg(){
  document.getElementById('frame').src = '/frame.jpg?ts=' + Date.now();
}

function addPoint(ev){
  const img = ev.target;
  const rect = img.getBoundingClientRect();
  const x = (ev.clientX - rect.left) * (img.naturalWidth  / img.clientWidth);
  const y = (ev.clientY - rect.top ) * (img.naturalHeight / img.clientHeight);
  if(pts.length >= 4) pts = [];
  pts.push({x:Math.round(x), y:Math.round(y)});
  document.getElementById('pts').innerText = JSON.stringify(pts);
}

function clearPts(){
  pts = [];
  document.getElementById('pts').innerText = '[]';
}

async function previewBEV(){
  const w = parseFloat(document.getElementById('w').value);
  const h = parseFloat(document.getElementById('h').value);
  const s = parseFloat(document.getElementById('scale').value);
  const rot = parseInt(document.getElementById('rot').value)||0;
  if(pts.length !== 4){ document.getElementById('msg').textContent = 'กรุณาคลิกให้ครบ 4 จุดก่อน'; return; }
  const body = JSON.stringify({points:pts,width_m:w,height_m:h,scale_m_per_px:s,rot90:rot, with_grid:true});
  const res = await fetch('/preview', {method:'POST', headers:{'Content-Type':'application/json'}, body});
  const blob = await res.blob();
  document.getElementById('preview').src = URL.createObjectURL(blob);
}

async function saveCalib(){
  const w = parseFloat(document.getElementById('w').value);
  const h = parseFloat(document.getElementById('h').value);
  const s = parseFloat(document.getElementById('scale').value);
  const rot = parseInt(document.getElementById('rot').value)||0;
  const msg = document.getElementById('msg');

  if(pts.length !== 4){ msg.textContent = 'กรุณาคลิกให้ครบ 4 จุดก่อน'; return; }
  try{
    const res = await fetch('/save', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({points:pts, width_m:w, height_m:h, scale_m_per_px:s, rot90:rot})
    });
    const j = await res.json();
    if(j.ok){
      msg.textContent = '✅ บันทึก bev_calib.npz เรียบร้อย (Wpx='+j.Wpx+', Hpx='+j.Hpx+')';
    }else{
      msg.textContent = '❌ ' + (j.error || 'save failed');
    }
  }catch(e){
    msg.textContent = '❌ ' + e;
  }
}
</script>
</body>
</html>
"""

# --------------------- Utils ---------------------
def ensure_camera():
    global cap
    if cap is None:
        cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FPS)
    return cap

def read_frame():
    c = ensure_camera()
    ok, frame = c.read()
    if not ok:
        frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    return frame

def rot90_apply(frame, rot90):
    if rot90 == 90:  return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    if rot90 == 180: return cv2.rotate(frame, cv2.ROTATE_180)
    if rot90 == 270: return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    return frame

def draw_grid(img, scale_m_per_px, step_m=0.05, color=(60,180,255)):
    """วาดกริดทุก step_m เมตร + สเกลบาร์ 0.1 m"""
    h, w = img.shape[:2]
    step_px = max(1, int(step_m / scale_m_per_px))
    # เส้นกริด
    for x in range(0, w, step_px):
        cv2.line(img, (x,0), (x,h), color, 1, cv2.LINE_AA)
    for y in range(0, h, step_px):
        cv2.line(img, (0,y), (w,y), color, 1, cv2.LINE_AA)
    # สเกลบาร์ 0.1 m
    bar_m = 0.1
    bar_px = max(1, int(bar_m / scale_m_per_px))
    pad = 12
    y0 = h - pad
    x0 = pad
    cv2.line(img, (x0,y0), (x0+bar_px,y0), (255,255,255), 2, cv2.LINE_AA)
    cv2.putText(img, f"{bar_m:.2f} m", (x0, y0-6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220,220,220), 1, cv2.LINE_AA)

# --------------------- Routes ---------------------
@app.route("/")
def home():
    return render_template_string(HTML, ts=int(time.time()))

@app.route("/blank.jpg")
def blank():
    img = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    ok, buf = cv2.imencode(".jpg", img)
    return send_file(io.BytesIO(buf.tobytes()), mimetype="image/jpeg")

@app.route("/frame.jpg")
def frame_jpg():
    frame = read_frame()
    ok, buf = cv2.imencode(".jpg", frame)
    return send_file(io.BytesIO(buf.tobytes()), mimetype="image/jpeg")

@app.route("/preview", methods=["POST"])
def preview():
    """
    รับ JSON: points(4), width_m, height_m, scale_m_per_px, rot90, with_grid
    คืน JPEG ของภาพ BEV (บวกกริดถ้าขอ)
    """
    try:
        data = request.get_json(force=True)
        pts = data["points"]
        Wm  = float(data["width_m"])
        Hm  = float(data["height_m"])
        s   = float(data["scale_m_per_px"])
        rot = int(data.get("rot90", 0))
        with_grid = bool(data.get("with_grid", True))

        if len(pts) != 4:
            raise ValueError("need 4 points")

        frame = rot90_apply(read_frame(), rot)
        src = np.array([[p["x"], p["y"]] for p in pts], dtype=np.float32)
        Wpx = int(max(1, round(Wm / s)))
        Hpx = int(max(1, round(Hm / s)))
        dst = np.array([[0,0],[Wpx-1,0],[Wpx-1,Hpx-1],[0,Hpx-1]], dtype=np.float32)
        H = cv2.getPerspectiveTransform(src, dst)
        bev = cv2.warpPerspective(frame, H, (Wpx, Hpx))

        if with_grid:
            draw_grid(bev, s)

        # ใส่คำอธิบายเล็กน้อย
        cv2.putText(bev, f"{Wm:.3f}m x {Hm:.3f}m, scale {s*1000:.1f} mm/px, rot {rot}",
                    (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230,230,230), 1, cv2.LINE_AA)

        ok, buf = cv2.imencode(".jpg", bev, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        return send_file(io.BytesIO(buf.tobytes()), mimetype="image/jpeg")
    except Exception as e:
        # ส่งภาพดำพร้อมข้อความเมื่อพรีวิวพัง
        img = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        cv2.putText(img, f"Preview error: {e}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,200,255), 2, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img)
        return send_file(io.BytesIO(buf.tobytes()), mimetype="image/jpeg")

@app.route("/save", methods=["POST"])
def save():
    try:
        data = request.get_json(force=True)
        pts = data["points"]
        Wm  = float(data["width_m"])
        Hm  = float(data["height_m"])
        s   = float(data["scale_m_per_px"])
        rot = int(data.get("rot90", 0))

        if len(pts) != 4:
            return jsonify(ok=False, error="need 4 points")

        frame = rot90_apply(read_frame(), rot)
        src = np.array([[p["x"], p["y"]] for p in pts], dtype=np.float32)
        Wpx = int(max(1, round(Wm / s)))
        Hpx = int(max(1, round(Hm / s)))
        dst = np.array([[0,0],[Wpx-1,0],[Wpx-1,Hpx-1],[0,Hpx-1]], dtype=np.float32)

        H = cv2.getPerspectiveTransform(src, dst)
        np.savez("bev_calib.npz", H=H, scale=s, Wpx=Wpx, Hpx=Hpx,
                 sq_w=Wm, sq_h=Hm, cam_index=CAM_INDEX, rot90=rot)

        return jsonify(ok=True, Wpx=Wpx, Hpx=Hpx)
    except Exception as e:
        return jsonify(ok=False, error=str(e))

# --------------------- Main ---------------------
if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5050, debug=False)

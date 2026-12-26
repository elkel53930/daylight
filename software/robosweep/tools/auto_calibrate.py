#!/usr/bin/env python3
"""Eiffel 俯瞰カメラの自動キャリブレーション補助ツール(ブラウザ UI)。

従来の手順は「POST /calibration/start で撮影 → ブラウザで基準点を順にクリック →
POST /calibration/save でホモグラフィ保存・スキャン開始」だった。この基準点
入力を OpenAI(vision)に自動で行わせるのがこのツール。

検出は OpenAI API(vision)方式。画像と基準点リストを OpenAI に渡し、各基準点の
画素座標を推定させる。APIキーは環境変数 OPENAI_API_KEY、モデルは環境変数
OPENAI_MODEL(既定 gpt-4o、vision 対応モデル)。

OpenAI の推定が外れたときは、ブラウザ UI で次のどちらかを人間が選べる:

  - 「手動クリック」: 既存 Eiffel UI と同様、基準点を表示順に画像上でクリックする。
  - 「OpenAI で再試行」: もう一度 OpenAI に推定させる。

いずれの場合も、検出結果は画像上にマーカーを描いてブラウザに表示し、人間が確認
して「保存」ボタンを押したときだけ /calibration/save を呼ぶ(自動保存はしない)。

HTTP(Eiffel への start/image/save、OpenAI API)は差し替え可能にしてあり、
pyserial も Flask も openai SDK も使わず標準ライブラリ(http.server/urllib)
だけで動く(画像処理は Pillow のみ)。テストはこれらをモックして実機・外部
API なしで全て走る。

    python3 auto_calibrate.py                 # http://127.0.0.1:8099 で UI 起動
    python3 auto_calibrate.py --port 8100 --bind 0.0.0.0
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import os
import sys
import threading
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, List, Optional, Sequence, Tuple

# 1号機/2号機の基準点(Eiffel 側 config に依存する格子交点座標 col,row)。
# UI で選択・手入力できるが、よく使う2台分を既定として持っておく。
PRESETS: Dict[str, List[Tuple[int, int]]] = {
    "eiffel_1": [(0, 4), (0, 8), (4, 0), (4, 4), (4, 8), (8, 0), (8, 4), (7, 7)],
    "eiffel_2": [(0, 2), (0, 4), (2, 0), (2, 2), (2, 4), (4, 0), (4, 2), (4, 4)],
}

DEFAULT_MODEL = "gpt-4o"
OPENAI_URL = "https://api.openai.com/v1/chat/completions"


# ---- 検出結果 ----


@dataclass
class DetectionResult:
    """基準点ごとの画素座標と、検出の品質指標。"""

    method: str                            # "openai" / "manual"
    points: List[dict]                     # [{col,row,px,py}, ...]
    reliable: bool
    warnings: List[str] = field(default_factory=list)

    def to_json(self) -> dict:
        return {
            "method": self.method,
            "points": self.points,
            "reliable": self.reliable,
            "warnings": self.warnings,
        }


# ---- 基準点のパース ----


def parse_reference_points(text: str) -> List[Tuple[int, int]]:
    """"c,r;c,r;..." または改行区切りを基準点リストへ。空要素は無視。"""
    pts: List[Tuple[int, int]] = []
    for chunk in text.replace("\n", ";").split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        try:
            c, r = (int(v) for v in chunk.split(","))
        except ValueError:
            raise ValueError(f"'col,row' 形式で指定してください: {chunk!r}")
        if c < 0 or r < 0:
            raise ValueError(f"負の座標は不可: {chunk!r}")
        pts.append((c, r))
    if len(pts) < 4:
        raise ValueError("基準点は4点以上必要です(ホモグラフィ推定のため)")
    return pts


def grid_dims(reference_points: Sequence[Tuple[int, int]]) -> Tuple[int, int]:
    """基準点から迷路の格子寸法(列数 C, 行数 R)を推定する。"""
    cols = max(c for c, _ in reference_points)
    rows = max(r for _, r in reference_points)
    return cols, rows


# ---- OpenAI API(vision) ----

# HTTP POST の型: (url, headers, body) -> (status, resp_bytes)。差し替え可能。
HttpPost = Callable[[str, Dict[str, str], bytes], Tuple[int, bytes]]


def urllib_post(url: str, headers: Dict[str, str], body: bytes) -> Tuple[int, bytes]:
    req = urllib.request.Request(url, data=body, headers=headers, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            return resp.getcode(), resp.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def _build_openai_body(image_png: bytes, reference_points, model: str) -> bytes:
    b64 = base64.standard_b64encode(image_png).decode("ascii")
    want = ", ".join(f"[{c},{r}]" for c, r in reference_points)
    prompt = (
        "この画像はロボット競技フィールドを俯瞰したものです。フィールドは格子状の"
        "壁で区切られ、壁の交点(柱)が格子点になります。格子座標 col は右方向、"
        "row は上方向(または下方向)に増えます。\n"
        f"次の格子交点の画像内ピクセル座標を推定してください: {want}\n"
        "必ず次の形式の JSON だけを返してください(説明文は不要):\n"
        '{"points":[{"col":0,"row":4,"px":123.4,"py":56.7}, ...]}\n'
        "px は画像左からの、py は画像上からのピクセル座標です。"
    )
    payload = {
        "model": model,
        "max_tokens": 2048,
        "messages": [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/png;base64,{b64}"},
                    },
                ],
            }
        ],
    }
    return json.dumps(payload).encode("utf-8")


def _extract_json_block(text: str) -> dict:
    """モデル応答のテキストから最初の JSON オブジェクトを取り出す。"""
    start = text.find("{")
    end = text.rfind("}")
    if start < 0 or end <= start:
        raise ValueError("応答に JSON が見つかりません")
    return json.loads(text[start : end + 1])


def _openai_text(data: dict) -> str:
    """OpenAI chat completions 応答から本文テキストを取り出す。

    content は文字列、または {type:"text", text:...} ブロックの配列であり得る。
    """
    msg = data["choices"][0]["message"]
    content = msg.get("content", "")
    if isinstance(content, list):
        return "".join(
            blk.get("text", "") for blk in content
            if isinstance(blk, dict) and blk.get("type") in (None, "text")
        )
    return content or ""


def openai_vision_detect(
    image_png: bytes,
    reference_points: Sequence[Tuple[int, int]],
    *,
    api_key: str,
    model: str = DEFAULT_MODEL,
    http_post: HttpPost = urllib_post,
) -> DetectionResult:
    """OpenAI(vision)に基準点の画素座標を推定させる。失敗時は例外。"""
    headers = {
        "Authorization": f"Bearer {api_key}",
        "content-type": "application/json",
    }
    body = _build_openai_body(image_png, reference_points, model)
    status, resp = http_post(OPENAI_URL, headers, body)
    if status != 200:
        raise RuntimeError(f"OpenAI API エラー status={status}: {resp[:300]!r}")
    data = json.loads(resp.decode("utf-8"))
    text = _openai_text(data)
    parsed = _extract_json_block(text)
    want = {(c, r) for c, r in reference_points}
    points = []
    for p in parsed.get("points", []):
        c, r = int(p["col"]), int(p["row"])
        if (c, r) in want:
            points.append(
                {"col": c, "row": r, "px": float(p["px"]), "py": float(p["py"])}
            )
    warnings = []
    missing = want - {(p["col"], p["row"]) for p in points}
    if missing:
        warnings.append(f"OpenAI が返さなかった基準点: {sorted(missing)}")
    # OpenAI の推定は信頼度を自動算出できないので、必ず人間確認を促す。
    warnings.append(
        "OpenAI 推定結果です。保存前に必ず目視で確認し、外れていれば"
        "「手動クリック」か「OpenAI で再試行」を使ってください。"
    )
    return DetectionResult(
        method="openai",
        points=points,
        reliable=False,
        warnings=warnings,
    )


def manual_detect(
    reference_points: Sequence[Tuple[int, int]],
    clicked: Sequence[dict],
) -> DetectionResult:
    """人間が基準点を順にクリックした座標から検出結果を組み立てる。

    clicked は表示順(reference_points と同じ順)の [{"px","py"}, ...]。
    基準点の数とクリック数が一致しなければ例外。
    """
    ref = list(reference_points)
    if len(clicked) != len(ref):
        raise ValueError(
            f"クリック数 {len(clicked)} が基準点数 {len(ref)} と一致しません"
        )
    points = [
        {"col": int(c), "row": int(r), "px": float(p["px"]), "py": float(p["py"])}
        for (c, r), p in zip(ref, clicked)
    ]
    return DetectionResult(
        method="manual",
        points=points,
        reliable=True,
        warnings=["手動クリックで入力した座標です。"],
    )


# ---- オーバーレイ描画(Pillow のみ) ----


def render_overlay(image_png: bytes, detection: Optional[DetectionResult]) -> bytes:
    """検出結果の基準点マーカーを重ねた PNG を返す。detection が None なら素の画像。"""
    from PIL import Image, ImageDraw

    img = Image.open(io.BytesIO(image_png)).convert("RGB")
    if detection is not None:
        draw = ImageDraw.Draw(img)
        for p in detection.points:
            x, y = p["px"], p["py"]
            rad = 7
            draw.ellipse([x - rad, y - rad, x + rad, y + rad], outline=(0, 255, 0), width=2)
            draw.line([x - rad - 4, y, x + rad + 4, y], fill=(0, 255, 0), width=1)
            draw.line([x, y - rad - 4, x, y + rad + 4], fill=(0, 255, 0), width=1)
            draw.text((x + rad + 2, y - rad - 2), f"{p['col']},{p['row']}", fill=(255, 255, 0))
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def to_png_and_size(image_bytes: bytes) -> Tuple[bytes, Tuple[int, int]]:
    """任意形式(PNG/JPEG)のバイト列を PNG へ正規化し、(png, (w,h)) を返す。"""
    from PIL import Image

    img = Image.open(io.BytesIO(image_bytes)).convert("RGB")
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue(), img.size


# ---- Eiffel キャリブレーション API クライアント ----

# (method, url, body, headers) -> (status, resp_bytes, content_type)
Transport = Callable[[str, str, Optional[bytes], Dict[str, str]], Tuple[int, bytes, str]]


def urllib_transport(
    method: str, url: str, body: Optional[bytes], headers: Dict[str, str]
) -> Tuple[int, bytes, str]:
    req = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=15) as resp:
            return (
                resp.getcode(),
                resp.read(),
                resp.headers.get("Content-Type", ""),
            )
    except urllib.error.HTTPError as e:
        return e.code, e.read(), e.headers.get("Content-Type", "") if e.headers else ""


class EiffelCalibClient:
    """Eiffel の /calibration/{start,image,save} を叩く薄いクライアント。"""

    def __init__(self, base_url: str, *, transport: Transport = urllib_transport):
        self.base_url = base_url.rstrip("/")
        self._transport = transport

    def start(self) -> None:
        status, resp, _ = self._transport(
            "POST", f"{self.base_url}/calibration/start", b"", {}
        )
        if status // 100 != 2:
            raise RuntimeError(f"/calibration/start 失敗 status={status}: {resp[:200]!r}")

    def get_image(self) -> bytes:
        status, resp, _ = self._transport(
            "GET", f"{self.base_url}/calibration/image", None, {}
        )
        if status // 100 != 2:
            raise RuntimeError(f"/calibration/image 失敗 status={status}")
        return resp

    def save(self, points: List[dict]) -> Tuple[int, bytes]:
        body = json.dumps({"points": points}).encode("utf-8")
        status, resp, _ = self._transport(
            "POST",
            f"{self.base_url}/calibration/save",
            body,
            {"Content-Type": "application/json"},
        )
        if status // 100 != 2:
            raise RuntimeError(f"/calibration/save 失敗 status={status}: {resp[:200]!r}")
        return status, resp


# ---- アプリ本体(HTTP ハンドラから切り離してテスト可能に) ----


class CalibApp:
    """UI の裏側。状態(取得画像・検出結果・接続先)を保持する。"""

    def __init__(
        self,
        *,
        transport: Transport = urllib_transport,
        http_post: HttpPost = urllib_post,
        api_key: Optional[str] = None,
        model: Optional[str] = None,
    ):
        self._transport = transport
        self._http_post = http_post
        self._api_key = api_key if api_key is not None else os.environ.get("OPENAI_API_KEY")
        self._model = model or os.environ.get("OPENAI_MODEL", DEFAULT_MODEL)
        self._lock = threading.Lock()
        self._client: Optional[EiffelCalibClient] = None
        self._image_png: Optional[bytes] = None
        self._detection: Optional[DetectionResult] = None
        self._reference_points: List[Tuple[int, int]] = []

    @property
    def openai_available(self) -> bool:
        return bool(self._api_key)

    # --- 各操作。例外は呼び出し側(ハンドラ)が 500 に変換する ---

    def start_capture(self, url: str) -> dict:
        client = EiffelCalibClient(url, transport=self._transport)
        client.start()
        raw = client.get_image()
        png, (w, h) = to_png_and_size(raw)
        with self._lock:
            self._client = client
            self._image_png = png
            self._detection = None
        return {"ok": True, "width": int(w), "height": int(h)}

    def detect_openai(self, reference_points: Sequence[Tuple[int, int]]) -> dict:
        with self._lock:
            png = self._image_png
        if png is None:
            raise RuntimeError("先に画像を取得してください")
        if not self._api_key:
            raise RuntimeError(
                "OPENAI_API_KEY が未設定です(手動クリックを使ってください)"
            )
        ref = list(reference_points)
        det = openai_vision_detect(
            png, ref, api_key=self._api_key, model=self._model,
            http_post=self._http_post,
        )
        with self._lock:
            self._detection = det
            self._reference_points = ref
        return det.to_json()

    def set_manual(
        self,
        reference_points: Sequence[Tuple[int, int]],
        clicked: Sequence[dict],
    ) -> dict:
        with self._lock:
            png = self._image_png
        if png is None:
            raise RuntimeError("先に画像を取得してください")
        det = manual_detect(reference_points, clicked)
        with self._lock:
            self._detection = det
            self._reference_points = list(reference_points)
        return det.to_json()

    def overlay_png(self) -> bytes:
        with self._lock:
            png = self._image_png
            det = self._detection
        if png is None:
            raise RuntimeError("画像がありません")
        return render_overlay(png, det)

    def image_png(self) -> bytes:
        with self._lock:
            png = self._image_png
        if png is None:
            raise RuntimeError("画像がありません")
        return png

    def save(self) -> dict:
        with self._lock:
            client = self._client
            det = self._detection
        if client is None or det is None:
            raise RuntimeError("保存する検出結果がありません")
        if not det.points:
            raise RuntimeError("検出された基準点が空です")
        status, resp = client.save(det.points)
        return {"ok": True, "status": status, "response": resp.decode("utf-8", "replace")}


# ---- HTML UI ----

INDEX_HTML = """<!doctype html>
<html lang="ja"><head><meta charset="utf-8">
<title>Eiffel 自動キャリブレーション</title>
<style>
 body{font-family:sans-serif;margin:1.5em;max-width:900px}
 label{display:inline-block;min-width:7em}
 .row{margin:.5em 0}
 #imgwrap{position:relative;display:inline-block;margin-top:.5em}
 #overlay{max-width:100%;border:1px solid #ccc;display:block}
 #imgwrap.manual #overlay{cursor:crosshair}
 .dot{position:absolute;width:14px;height:14px;margin:-7px 0 0 -7px;border:2px solid #0f0;
      border-radius:50%;background:rgba(0,255,0,.2);pointer-events:none}
 .dot span{position:absolute;left:14px;top:-4px;color:#ff0;font-size:11px;
      text-shadow:0 0 2px #000;white-space:nowrap}
 #status{white-space:pre-wrap;background:#f4f4f4;padding:.5em;border-radius:4px}
 button{padding:.4em .9em;margin-right:.5em}
 #save{background:#2a7;color:#fff;border:none;border-radius:4px}
 #save:disabled{background:#aaa}
 .hidden{display:none}
</style></head><body>
<h2>Eiffel 自動キャリブレーション</h2>
<div class="row">
  <label>接続先</label>
  <select id="preset">
    <option value="eiffel_1">1号機 (eiffel_1)</option>
    <option value="eiffel_2">2号機 (eiffel_2)</option>
    <option value="custom">手入力</option>
  </select>
  <input id="url" size="34" placeholder="http://172.20.10.4:5000">
</div>
<div class="row">
  <label>基準点</label>
  <input id="refpts" size="60" placeholder="0,4;0,8;4,0;...">
</div>
<div class="row">
  <button id="capture">1. 画像取得</button>
  <button id="run" disabled>2. OpenAI で自動検出</button>
  <button id="manual" disabled>手動クリック</button>
  <button id="save" disabled>保存 (/calibration/save)</button>
</div>
<div class="row" id="manualbar" style="display:none">
  <span id="manualmsg"></span>
  <button id="undo">1つ戻す</button>
  <button id="cancel">中止</button>
</div>
<div id="status">準備完了。接続先と基準点を指定して「画像取得」を押してください。</div>
<div id="imgwrap"><img id="overlay" style="display:none"><div id="dots"></div></div>
<script>
const PRESETS = __PRESETS__;
const OPENAI = __OPENAI__;
const $=id=>document.getElementById(id);
let manualMode=false, manualClicks=[], refList=[];

function refStr(a){return a.map(p=>p[0]+","+p[1]).join(";");}
function parseRef(s){
  const out=[];
  s.replace(/\\n/g,";").split(";").forEach(ch=>{
    ch=ch.trim(); if(!ch) return;
    const m=ch.split(","); out.push([parseInt(m[0],10),parseInt(m[1],10)]);
  });
  return out;
}
function applyPreset(){
  const k=$("preset").value;
  if(k==="custom"){return;}
  $("refpts").value=refStr(PRESETS[k]);
  $("url").value = k==="eiffel_1" ? "http://172.20.10.4:5000" : "http://172.20.10.5:5000";
}
$("preset").onchange=applyPreset; applyPreset();
if(!OPENAI){
  $("run").title="OPENAI_API_KEY 未設定のため無効";
}
async function post(path,body){
  const r=await fetch(path,{method:"POST",headers:{"content-type":"application/json"},
    body:JSON.stringify(body||{})});
  const j=await r.json(); if(!r.ok) throw new Error(j.error||("HTTP "+r.status)); return j;
}
function refreshOverlay(){
  const img=$("overlay"); img.src="/api/overlay.png?t="+Date.now(); img.style.display="block";
}
function showDetection(j){
  let s="方式="+j.method+"  信頼できる="+(j.reliable?"はい":"いいえ");
  if(j.warnings&&j.warnings.length) s+="\\n警告:\\n - "+j.warnings.join("\\n - ");
  s+="\\n検出点数: "+j.points.length;
  $("status").textContent=s;
  $("save").disabled = j.points.length===0;
}
$("capture").onclick=async()=>{
  try{
    exitManual();
    $("status").textContent="取得中...";
    const j=await post("/api/start",{url:$("url").value});
    $("status").textContent="取得しました "+j.width+"x"+j.height
      +"。OpenAI 自動検出、または手動クリックを押してください。";
    $("run").disabled = !OPENAI; $("manual").disabled=false; $("save").disabled=true;
    refreshOverlay();
  }catch(e){$("status").textContent="エラー: "+e.message;}
};
$("run").onclick=async()=>{
  try{
    exitManual();
    const refpts=$("refpts").value;
    $("status").textContent="OpenAI 検出中...";
    const j=await post("/api/detect_openai",{reference_points:refpts});
    showDetection(j);
    refreshOverlay();
  }catch(e){$("status").textContent="エラー: "+e.message
      +"\\n手動クリックで入力することもできます。";}
};
// --- 手動クリック ---
function renderDots(){
  const img=$("overlay"), box=$("dots");
  box.innerHTML="";
  const sx=img.clientWidth/img.naturalWidth, sy=img.clientHeight/img.naturalHeight;
  manualClicks.forEach((c,i)=>{
    const d=document.createElement("div"); d.className="dot";
    d.style.left=(c.px*sx)+"px"; d.style.top=(c.py*sy)+"px";
    const lab=document.createElement("span"); lab.textContent=refList[i].join(",");
    d.appendChild(lab); box.appendChild(d);
  });
}
function manualPrompt(){
  const n=manualClicks.length, total=refList.length;
  if(n<total){
    $("manualmsg").textContent="クリック "+n+"/"+total
      +"  次に打つ点: ["+refList[n].join(",")+"]";
  }else{
    $("manualmsg").textContent="クリック "+n+"/"+total+"  完了。保存できます。";
  }
}
function enterManual(){
  refList=parseRef($("refpts").value);
  if(refList.length<4){$("status").textContent="基準点は4点以上必要です";return;}
  manualMode=true; manualClicks=[];
  $("imgwrap").classList.add("manual");
  $("manualbar").style.display="block";
  $("status").textContent="手動クリックモード: 表示順に基準点をクリックしてください。";
  $("save").disabled=true; renderDots(); manualPrompt();
}
function exitManual(){
  manualMode=false;
  $("imgwrap").classList.remove("manual");
  $("manualbar").style.display="none";
  $("dots").innerHTML="";
}
$("manual").onclick=()=>{ if(manualMode){exitManual();}else{enterManual();} };
$("cancel").onclick=()=>{ exitManual(); $("status").textContent="手動クリックを中止しました。"; };
$("undo").onclick=()=>{ if(manualMode&&manualClicks.length){manualClicks.pop();renderDots();manualPrompt();} };
$("overlay").onclick=async(e)=>{
  if(!manualMode) return;
  const img=$("overlay"); const rect=img.getBoundingClientRect();
  const px=(e.clientX-rect.left)/rect.width*img.naturalWidth;
  const py=(e.clientY-rect.top)/rect.height*img.naturalHeight;
  if(manualClicks.length>=refList.length) return;
  manualClicks.push({px,py}); renderDots(); manualPrompt();
  if(manualClicks.length===refList.length){
    try{
      const j=await post("/api/manual",{reference_points:$("refpts").value,points:manualClicks});
      exitManual(); showDetection(j); refreshOverlay();
    }catch(err){$("status").textContent="エラー: "+err.message;}
  }
};
window.addEventListener("resize",()=>{ if(manualMode) renderDots(); });
$("save").onclick=async()=>{
  if(!confirm("この検出結果で /calibration/save を呼びます。よろしいですか?")) return;
  try{
    const j=await post("/api/save",{});
    $("status").textContent="保存しました(status="+j.status+")。\\n"+j.response;
    $("save").disabled=true;
  }catch(e){$("status").textContent="保存エラー: "+e.message;}
};
</script>
</body></html>
"""


def _render_index(app: CalibApp) -> bytes:
    presets = {k: [list(p) for p in v] for k, v in PRESETS.items()}
    html = INDEX_HTML.replace("__PRESETS__", json.dumps(presets))
    html = html.replace("__OPENAI__", "true" if app.openai_available else "false")
    return html.encode("utf-8")


def make_handler(app: CalibApp):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # ログ抑制(必要なら外す)
            pass

        def _send(self, status: int, body: bytes, ctype: str):
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, obj: dict):
            self._send(status, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                       "application/json; charset=utf-8")

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0") or "0")
            raw = self.rfile.read(length) if length else b"{}"
            return json.loads(raw.decode("utf-8") or "{}")

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            try:
                if path == "/":
                    self._send(200, _render_index(app), "text/html; charset=utf-8")
                elif path == "/api/image.png":
                    self._send(200, app.image_png(), "image/png")
                elif path == "/api/overlay.png":
                    self._send(200, app.overlay_png(), "image/png")
                else:
                    self._json(404, {"error": "not found"})
            except Exception as e:  # UI にメッセージを返す
                self._json(500, {"error": str(e)})

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            try:
                body = self._read_json()
                if path == "/api/start":
                    self._json(200, app.start_capture(body["url"]))
                elif path == "/api/detect_openai":
                    ref = parse_reference_points(body.get("reference_points", ""))
                    self._json(200, app.detect_openai(ref))
                elif path == "/api/manual":
                    ref = parse_reference_points(body.get("reference_points", ""))
                    self._json(200, app.set_manual(ref, body.get("points", [])))
                elif path == "/api/save":
                    self._json(200, app.save())
                else:
                    self._json(404, {"error": "not found"})
            except Exception as e:
                self._json(500, {"error": str(e)})

    return Handler


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Eiffel 自動キャリブレーション UI")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8099)
    args = ap.parse_args(argv)

    app = CalibApp()
    server = ThreadingHTTPServer((args.bind, args.port), make_handler(app))
    url = f"http://{args.bind}:{args.port}/"
    print(f"Eiffel 自動キャリブレーション UI: {url}")
    print(f"OpenAI 自動検出: {'有効' if app.openai_available else '無効(キー未設定→手動クリックのみ)'}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n停止します")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

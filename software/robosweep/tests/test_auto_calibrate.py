"""auto_calibrate.py のテスト(Eiffel・OpenAI API・画像はフェイク/合成)。

実機 Eiffel も外部 API も使わない。OpenAI 検出は HTTP POST をモックして
応答パースを確かめ、手動クリックはクリック座標の組み立てを確かめる。
画像は Pillow で合成した小さな PNG を使う(cv2/numpy 不要)。
"""

import io
import json
import sys
import unittest
from pathlib import Path

_ROBOSWEEP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROBOSWEEP / "tools"))
sys.path.insert(0, str(_ROBOSWEEP))

import auto_calibrate as ac  # noqa: E402


def make_png(w=640, h=480, color=(20, 20, 40)) -> bytes:
    """テスト用の単色 PNG バイト列を作る。"""
    from PIL import Image

    img = Image.new("RGB", (w, h), color)
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


class TestReferencePoints(unittest.TestCase):
    def test_parse_semicolon_and_newline(self):
        pts = ac.parse_reference_points("0,4; 0,8\n4,0;4,4")
        self.assertEqual(pts, [(0, 4), (0, 8), (4, 0), (4, 4)])

    def test_too_few_points(self):
        with self.assertRaises(ValueError):
            ac.parse_reference_points("0,0;1,1")

    def test_bad_format(self):
        with self.assertRaises(ValueError):
            ac.parse_reference_points("0,0;1;2,2;3,3")

    def test_negative_rejected(self):
        with self.assertRaises(ValueError):
            ac.parse_reference_points("0,0;-1,1;2,2;3,3")

    def test_grid_dims(self):
        self.assertEqual(ac.grid_dims(ac.PRESETS["eiffel_1"]), (8, 8))
        self.assertEqual(ac.grid_dims(ac.PRESETS["eiffel_2"]), (4, 4))


class TestOpenAIDetect(unittest.TestCase):
    def fake_post(self, points):
        def post(url, headers, body):
            self.assertEqual(url, ac.OPENAI_URL)
            self.assertIn("Authorization", headers)
            self.assertTrue(headers["Authorization"].startswith("Bearer "))
            req = json.loads(body.decode("utf-8"))
            self.assertEqual(req["model"], "test-model")
            # 画像が base64 data URI で入っている
            img_blk = req["messages"][0]["content"][1]
            self.assertEqual(img_blk["type"], "image_url")
            self.assertTrue(
                img_blk["image_url"]["url"].startswith("data:image/png;base64,")
            )
            resp = {"choices": [{"message": {"role": "assistant",
                    "content": "ここが座標です " + json.dumps({"points": points})}}]}
            return 200, json.dumps(resp).encode("utf-8")
        return post

    def test_parses_points_from_text(self):
        ref = [(0, 2), (2, 0), (2, 2), (4, 4)]
        pts = [{"col": c, "row": r, "px": c * 10.0, "py": r * 10.0} for c, r in ref]
        det = ac.openai_vision_detect(
            b"\x89PNG-fake", ref, api_key="k", model="test-model",
            http_post=self.fake_post(pts))
        self.assertEqual(det.method, "openai")
        self.assertFalse(det.reliable)  # 人間確認必須
        self.assertEqual(len(det.points), 4)
        self.assertTrue(any("目視" in w for w in det.warnings))

    def test_missing_points_warned(self):
        ref = [(0, 2), (2, 0), (2, 2), (4, 4)]
        pts = [{"col": 0, "row": 2, "px": 1.0, "py": 2.0}]  # 1点だけ返す
        det = ac.openai_vision_detect(
            b"png", ref, api_key="k", model="test-model", http_post=self.fake_post(pts))
        self.assertEqual(len(det.points), 1)
        self.assertTrue(any("返さなかった" in w for w in det.warnings))

    def test_parses_points_from_content_block_list(self):
        # content が {type:"text", text:...} ブロックの配列で返る場合
        ref = [(0, 2), (2, 0), (2, 2), (4, 4)]
        pts = [{"col": c, "row": r, "px": 1.0, "py": 2.0} for c, r in ref]

        def post(url, headers, body):
            resp = {"choices": [{"message": {"role": "assistant", "content": [
                {"type": "text", "text": json.dumps({"points": pts})}]}}]}
            return 200, json.dumps(resp).encode("utf-8")

        det = ac.openai_vision_detect(
            b"png", ref, api_key="k", model="test-model", http_post=post)
        self.assertEqual(len(det.points), 4)

    def test_http_error_raises(self):
        def post(url, headers, body):
            return 401, b'{"error":"bad key"}'
        with self.assertRaises(RuntimeError):
            ac.openai_vision_detect(b"png", [(0, 0), (1, 0), (0, 1), (1, 1)],
                                    api_key="k", http_post=post)


class TestManualDetect(unittest.TestCase):
    def test_pairs_clicks_with_reference_points_in_order(self):
        ref = [(0, 4), (4, 0), (4, 4), (8, 8)]
        clicks = [{"px": 10.0, "py": 20.0}, {"px": 30.0, "py": 40.0},
                  {"px": 50.0, "py": 60.0}, {"px": 70.0, "py": 80.0}]
        det = ac.manual_detect(ref, clicks)
        self.assertEqual(det.method, "manual")
        self.assertTrue(det.reliable)  # 人間が打った点
        self.assertEqual(det.points[0], {"col": 0, "row": 4, "px": 10.0, "py": 20.0})
        self.assertEqual(det.points[3], {"col": 8, "row": 8, "px": 70.0, "py": 80.0})

    def test_mismatched_click_count_raises(self):
        ref = [(0, 4), (4, 0), (4, 4), (8, 8)]
        with self.assertRaises(ValueError):
            ac.manual_detect(ref, [{"px": 1.0, "py": 2.0}])


class TestOverlay(unittest.TestCase):
    def test_overlay_renders_png_with_detection(self):
        png = make_png()
        det = ac.DetectionResult(method="manual", reliable=True, points=[
            {"col": 0, "row": 4, "px": 100.0, "py": 120.0},
            {"col": 4, "row": 4, "px": 300.0, "py": 200.0},
        ])
        out = ac.render_overlay(png, det)
        self.assertTrue(out.startswith(b"\x89PNG"))

    def test_overlay_without_detection_returns_image(self):
        png = make_png()
        out = ac.render_overlay(png, None)
        self.assertTrue(out.startswith(b"\x89PNG"))

    def test_to_png_and_size(self):
        png = make_png(320, 240)
        out, (w, h) = ac.to_png_and_size(png)
        self.assertTrue(out.startswith(b"\x89PNG"))
        self.assertEqual((w, h), (320, 240))


class FakeEiffel:
    """Eiffel の /calibration/{start,image,save} を模すトランスポート。"""

    def __init__(self, image_bytes):
        self.image_bytes = image_bytes
        self.started = False
        self.saved_points = None

    def __call__(self, method, url, body, headers):
        if url.endswith("/calibration/start"):
            self.started = True
            return 200, b'{"ok":true}', "application/json"
        if url.endswith("/calibration/image"):
            if not self.started:
                return 409, b'{"error":"not started"}', "application/json"
            return 200, self.image_bytes, "image/png"
        if url.endswith("/calibration/save"):
            self.saved_points = json.loads(body.decode("utf-8"))["points"]
            return 200, b'{"ok":true,"scan":"started"}', "application/json"
        return 404, b"", ""


class TestEiffelClientAndApp(unittest.TestCase):
    def setUp(self):
        self.png = make_png()
        self.eiffel = FakeEiffel(self.png)

    def test_client_start_image_save(self):
        c = ac.EiffelCalibClient("http://x:5000", transport=self.eiffel)
        c.start()
        self.assertTrue(self.eiffel.started)
        self.assertEqual(c.get_image(), self.png)
        c.save([{"col": 0, "row": 0, "px": 1.0, "py": 2.0}])
        self.assertEqual(self.eiffel.saved_points[0]["col"], 0)

    def test_app_full_flow_manual_method(self):
        app = ac.CalibApp(transport=self.eiffel)
        started = app.start_capture("http://x:5000")
        self.assertTrue(started["ok"])
        ref = ac.PRESETS["eiffel_1"]
        clicks = [{"px": float(c * 10), "py": float(r * 10)} for c, r in ref]
        det = app.set_manual(ref, clicks)
        self.assertEqual(det["method"], "manual")
        self.assertEqual(len(det["points"]), len(ref))
        # 保存は検出後にだけ成功し、Eiffel に points が渡る
        res = app.save()
        self.assertTrue(res["ok"])
        self.assertEqual(len(self.eiffel.saved_points), len(ref))
        self.assertIn("px", self.eiffel.saved_points[0])

    def test_app_save_requires_detection(self):
        app = ac.CalibApp(transport=self.eiffel)
        app.start_capture("http://x:5000")
        with self.assertRaises(RuntimeError):
            app.save()  # まだ検出していない

    def test_app_manual_requires_image(self):
        app = ac.CalibApp(transport=self.eiffel)
        with self.assertRaises(RuntimeError):
            app.set_manual(ac.PRESETS["eiffel_1"],
                           [{"px": 0.0, "py": 0.0}] * len(ac.PRESETS["eiffel_1"]))

    def test_app_openai_requires_image(self):
        app = ac.CalibApp(transport=self.eiffel, api_key="k")
        with self.assertRaises(RuntimeError):
            app.detect_openai(ac.PRESETS["eiffel_1"])

    def test_openai_method_requires_key(self):
        app = ac.CalibApp(transport=self.eiffel, api_key="")  # キー無し
        app.start_capture("http://x:5000")
        self.assertFalse(app.openai_available)
        with self.assertRaises(RuntimeError):
            app.detect_openai(ac.PRESETS["eiffel_1"])

    def test_app_openai_method_uses_injected_post(self):
        ref = ac.PRESETS["eiffel_2"]

        def post(url, headers, body):
            pts = [{"col": c, "row": r, "px": 1.0, "py": 2.0} for c, r in ref]
            return 200, json.dumps(
                {"choices": [{"message": {"content": json.dumps({"points": pts})}}]}
            ).encode("utf-8")

        app = ac.CalibApp(transport=self.eiffel, http_post=post,
                          api_key="k", model="m")
        app.start_capture("http://x:5000")
        det = app.detect_openai(ref)
        self.assertEqual(det["method"], "openai")
        self.assertFalse(det["reliable"])
        self.assertEqual(len(det["points"]), len(ref))

    def test_overlay_png_before_detection_is_plain_image(self):
        app = ac.CalibApp(transport=self.eiffel)
        app.start_capture("http://x:5000")
        out = app.overlay_png()
        self.assertTrue(out.startswith(b"\x89PNG"))

    def test_index_html_renders(self):
        app = ac.CalibApp(transport=self.eiffel)
        html = ac._render_index(app).decode("utf-8")
        self.assertIn("eiffel_1", html)
        self.assertIn("手動クリック", html)
        self.assertNotIn("__PRESETS__", html)  # プレースホルダは置換済み
        self.assertNotIn("__OPENAI__", html)

    def test_index_html_openai_flag_false_without_key(self):
        app = ac.CalibApp(transport=self.eiffel, api_key="")
        html = ac._render_index(app).decode("utf-8")
        self.assertIn("const OPENAI = false;", html)


if __name__ == "__main__":
    unittest.main()

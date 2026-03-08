#!/usr/bin/env python3
"""
ペンプロッタ ホストコントローラー

機能:
  1. PNG画像 → Gcode変換
  2. シリアル通信でデバイスへGcode送信
  3. 手動制御 (X/Y軸移動、ペンUp/Down)
"""

import sys
import os
import time
import argparse
import glob
import math

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("エラー: pyserial がインストールされていません")
    print("  pip install pyserial")
    sys.exit(1)

try:
    from PIL import Image
except ImportError:
    Image = None  # 画像変換機能は無効

try:
    from potrace import Bitmap as _PotraceBitmap, POTRACE_TURNPOLICY_MINORITY
    _HAS_POTRACE = True
except ImportError:
    _HAS_POTRACE = False

try:
    from svg_to_gcode.svg_parser import parse_file as svg_parse_file
    from svg_to_gcode.compiler import Compiler
    from svg_to_gcode.compiler.interfaces import Gcode as _GcodeBase
    _HAS_SVG_TO_GCODE = True
except ImportError:
    _HAS_SVG_TO_GCODE = False

import tempfile
import shutil


# ===== 定数 =====
DEFAULT_BAUD = 115200
DEFAULT_TIMEOUT = 2
STEPS_PER_MM = 50  # デバイス側と合わせる
FEED_RATE = 500     # mm/min (描画時)
TRAVEL_RATE = 1000  # mm/min (移動時)
JOG_STEP = 1.0      # 手動移動のステップ量 (mm)

# 画像変換パラメータ
DEFAULT_THRESHOLD = 128   # 2値化の閾値
DEFAULT_SCALE = 0.5       # 画像スケール (mm/pixel)
DEFAULT_MAX_WIDTH = 100   # 最大描画幅 (mm)
DEFAULT_MAX_HEIGHT = 100  # 最大描画高さ (mm)


# =============================================================
# シリアル通信
# =============================================================
class PlotterConnection:
    """プロッタデバイスとのシリアル通信を管理するクラス"""

    def __init__(self, port=None, baud=DEFAULT_BAUD):
        self.ser = None
        self.port = port
        self.baud = baud

    def connect(self, port=None):
        """シリアルポートに接続"""
        if port:
            self.port = port
        if not self.port:
            raise ValueError("ポートが指定されていません")

        self.ser = serial.Serial(self.port, self.baud, timeout=DEFAULT_TIMEOUT)
        time.sleep(2)  # Arduino リセット待ち

        # 起動メッセージを読み捨て
        while self.ser.in_waiting:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            print(f"  <- {line}")

        print(f"接続完了: {self.port} ({self.baud} baud)")

    def disconnect(self):
        """切断"""
        if self.ser and self.ser.is_open:
            self.ser.close()
            print("切断しました")

    def send(self, command):
        """コマンドを送信して応答を待つ"""
        if not self.ser or not self.ser.is_open:
            raise ConnectionError("シリアルポートが接続されていません")

        command = command.strip()
        self.ser.write((command + '\n').encode('utf-8'))
        self.ser.flush()

        # 応答を待機
        response = self.ser.readline().decode('utf-8', errors='ignore').strip()
        return response

    def send_and_print(self, command):
        """コマンド送信＋結果表示"""
        print(f"  -> {command}")
        resp = self.send(command)
        print(f"  <- {resp}")
        return resp

    @staticmethod
    def list_ports():
        """利用可能なシリアルポートを一覧表示"""
        ports = serial.tools.list_ports.comports()
        if not ports:
            print("シリアルポートが見つかりません")
            return []
        print("利用可能なポート:")
        for p in ports:
            print(f"  {p.device} - {p.description}")
        return [p.device for p in ports]


# =============================================================
# PNG → SVG → Gcode 変換 (Pillow + svg-to-gcode)
# =============================================================

# 斜線ハッチングのパラメータ
HATCH_LINE_SPACING_MIN = 6    # 最も暗いグレーの斜線間隔 (px)
HATCH_LINE_SPACING_MAX = 25   # 最も明るいグレーの斜線間隔 (px)

class PenPlotterGcode(_GcodeBase if _HAS_SVG_TO_GCODE else object):
    """
    ペンプロッタ用 Gcode インターフェース

    svg-to-gcode の Gcode インターフェースを継承し、
    レーザー制御コマンドをペンのUp/Down (M5/M3) に置き換える。
    また G0 (高速移動) と G1 (描画移動) を区別する。
    """

    def __init__(self):
        super().__init__()
        self._is_pen_down = False

    def laser_off(self):
        """ペンアップ (M5)"""
        self._is_pen_down = False
        return "M5"

    def set_laser_power(self, power):
        """ペンダウン (M3) — power > 0 でペンダウン"""
        if power > 0:
            self._is_pen_down = True
            return "M3"
        else:
            self._is_pen_down = False
            return "M5"

    def linear_move(self, x=None, y=None, z=None):
        """
        直線移動。ペンダウン中は G1、ペンアップ中は G0 を使用。
        Z 軸移動は無視する（ペンプロッタでは不要）。
        """
        if x is None and y is None:
            return ''

        if self._is_pen_down:
            # 描画中: G1 + フィードレート
            command = "G1"
            if self._next_speed is not None and self._current_speed != self._next_speed:
                self._current_speed = self._next_speed
                command += f" F{self._current_speed}"
        else:
            # 移動中: G0 (高速移動)
            command = "G0"

        if x is not None:
            command += f" X{x:.{self.precision}f}"
        if y is not None:
            command += f" Y{y:.{self.precision}f}"

        # Z 軸は無視（ペンプロッタでは M3/M5 で制御）

        if self.position is not None or (x is not None and y is not None):
            from svg_to_gcode.geometry import Vector
            if x is None:
                x = self.position.x
            if y is None:
                y = self.position.y
            self.position = Vector(x, y)

        return command

    def set_absolute_coordinates(self):
        return "G90"

    def set_relative_coordinates(self):
        return "G91"

    def set_origin_at_position(self):
        from svg_to_gcode.geometry import Vector
        self.position = Vector(0, 0)
        return "G92 X0 Y0"

    def home_axes(self):
        return "G28"


def _png_to_svg(image_path, threshold, scale, max_width, max_height,
                hatch_direction='right-up'):
    """
    PNG画像をSVGに変換する (Pillow + potrace)

    変換手順:
      1. グレースケール変換 & リサイズ
      2. 暗い領域 → potrace でベジェ曲線に変換 (輪郭線)
      3. 中間色領域 → 斜線ハッチングで濃淡を表現
      4. 明るい領域 → 描画しない
      5. SVG path として出力 (曲線は C コマンド、直線は L コマンド)

    Args:
        image_path: PNG画像ファイルのパス
        threshold: 2値化閾値 (0-255)
        scale: mm/pixel のスケール
        max_width: 最大描画幅 (mm)
        max_height: 最大描画高さ (mm)
        hatch_direction: ハッチング方向 ('right-up': 右斜め上 /, 'left-up': 左斜め上 \\)

    Returns:
        (svg_path, width_mm, height_mm) SVG一時ファイルのパスと描画サイズ (mm)
        エラー時は (None, 0, 0)
    """
    if Image is None:
        print("エラー: Pillow がインストールされていません")
        print("  pip install Pillow")
        return None, 0, 0

    if not _HAS_POTRACE:
        print("エラー: potracer がインストールされていません")
        print("  pip install potracer")
        return None, 0, 0

    if not os.path.exists(image_path):
        print(f"エラー: ファイルが見つかりません: {image_path}")
        return None, 0, 0

    # 画像読み込み & グレースケール変換
    img = Image.open(image_path).convert('L')
    img_w, img_h = img.size

    # 描画領域に収まるようにスケール調整
    draw_w = img_w * scale  # 実寸 mm
    draw_h = img_h * scale
    if draw_w > max_width or draw_h > max_height:
        fit = min(max_width / draw_w, max_height / draw_h)
        scale = scale * fit

    final_w_mm = img_w * scale
    final_h_mm = img_h * scale

    # ピクセル数が多すぎると処理が遅いのでリサイズ
    max_pixels = 500
    if img_w > max_pixels or img_h > max_pixels:
        pixel_fit = max_pixels / max(img_w, img_h)
        new_w = max(1, int(img_w * pixel_fit))
        new_h = max(1, int(img_h * pixel_fit))
        img = img.resize((new_w, new_h), Image.LANCZOS)
        img_w, img_h = img.size

    # mm/pixel を再計算 (リサイズ後)
    scale_x = final_w_mm / img_w
    scale_y = final_h_mm / img_h

    svg_paths = []  # SVG <path> 要素のリスト

    # --- 1. 暗い領域: potrace でベジェ曲線に変換 ---
    # threshold 以下のピクセルを前景として2値化
    blacklevel = threshold / 255.0
    bm = _PotraceBitmap(img, blacklevel=blacklevel)
    plist = bm.trace(
        turdsize=2,
        turnpolicy=POTRACE_TURNPOLICY_MINORITY,
        alphamax=1.0,
        opticurve=True,
        opttolerance=0.2,
    )

    potrace_path_count = 0
    for curve in plist:
        parts = []
        fs = curve.start_point
        # potrace 座標 (ピクセル) → mm に変換
        parts.append(f"M{fs.x * scale_x:.3f},{fs.y * scale_y:.3f}")
        for segment in curve.segments:
            if segment.is_corner:
                a = segment.c
                b = segment.end_point
                parts.append(
                    f"L{a.x * scale_x:.3f},{a.y * scale_y:.3f}"
                    f"L{b.x * scale_x:.3f},{b.y * scale_y:.3f}"
                )
            else:
                a = segment.c1
                b = segment.c2
                c = segment.end_point
                parts.append(
                    f"C{a.x * scale_x:.3f},{a.y * scale_y:.3f} "
                    f"{b.x * scale_x:.3f},{b.y * scale_y:.3f} "
                    f"{c.x * scale_x:.3f},{c.y * scale_y:.3f}"
                )
        # 閉じたパスにする (ペンプロッタは塗りつぶしではなく輪郭線を描く)
        parts.append("z")
        svg_paths.append(f'  <path d="{"".join(parts)}" />')
        potrace_path_count += 1

    # --- 2. 暗い領域＋中間色領域: 連続斜線ハッチングで濃淡を表現 ---
    # 画像全体を横断する45度の斜線を引き、ピクセルの明るさに応じて
    # 描画/非描画を切り替える。これにより連続した長い線が得られる。
    #
    # ヒストグラムの谷を自動検出してレベル境界とする。
    # これにより画像内の実際の色帯の境界でハッチング密度が変わり、
    # 濃度変化がはっきり見える。
    #
    # hatch_direction:
    #   'right-up' (/) : y が減る方向 = 左下→右上
    #   'left-up'  (\) : y が増える方向 = 左上→右下
    hatch_threshold_light = 240
    pixels = img.load()
    hatch_line_count = 0

    # --- ヒストグラムから谷を検出してレベル境界を決定 ---
    # 明るさ 0 ~ hatch_threshold_light のヒストグラムを作成
    hist = [0] * 256
    for py in range(img_h):
        for px in range(img_w):
            hist[pixels[px, py]] += 1

    # ヒストグラムを平滑化 (幅5のボックスフィルタ)
    smooth_radius = 5
    smoothed = [0.0] * 256
    for i in range(256):
        lo = max(0, i - smooth_radius)
        hi = min(255, i + smooth_radius)
        smoothed[i] = sum(hist[lo:hi + 1]) / (hi - lo + 1)

    # 谷を検出: ヒストグラムのピーク間の極小点を探す
    # 対象範囲: 0 ~ hatch_threshold_light
    min_peak_height = img_w * img_h * 0.0005  # ピクセル数の0.05%以上のピーク
    valleys = []

    # まずピーク (極大点) を検出
    peaks = []
    for i in range(1, hatch_threshold_light):
        if smoothed[i] >= smoothed[i - 1] and smoothed[i] >= smoothed[i + 1]:
            if smoothed[i] >= min_peak_height:
                peaks.append(i)

    # 近接ピークを統合 (10以内のピークはまとめる)
    merged_peaks = []
    for p in peaks:
        if merged_peaks and p - merged_peaks[-1] < 10:
            # より高い方を残す
            if smoothed[p] > smoothed[merged_peaks[-1]]:
                merged_peaks[-1] = p
        else:
            merged_peaks.append(p)
    peaks = merged_peaks

    # 隣接ピーク間の谷 (最小値) を検出
    for pi in range(len(peaks) - 1):
        p1, p2 = peaks[pi], peaks[pi + 1]
        if p2 - p1 < 3:
            continue
        min_val = smoothed[p1]
        min_idx = p1
        for i in range(p1, p2 + 1):
            if smoothed[i] < min_val:
                min_val = smoothed[i]
                min_idx = i
        # 谷がどちらかのピークより十分低い場合に採用
        lower_peak = min(smoothed[p1], smoothed[p2])
        if min_val < lower_peak * 0.5:
            valleys.append(min_idx)

    # 谷をレベル境界として使用
    # 常に最低レベル=最暗ピクセル付近、最高レベル=hatch_threshold_light を含める
    boundaries = sorted(set(valleys))
    # hatch_threshold_light を末尾に追加
    if not boundaries or boundaries[-1] != hatch_threshold_light:
        boundaries.append(hatch_threshold_light)

    # 各レベルの (spacing_px, brightness_limit) を決定
    # レベル数 = 境界数、spacing を均等に分配
    hatch_levels = []
    n = len(boundaries)
    for i, bl in enumerate(boundaries):
        t = i / max(1, n - 1)
        spacing_px = HATCH_LINE_SPACING_MIN + t * (HATCH_LINE_SPACING_MAX - HATCH_LINE_SPACING_MIN)
        hatch_levels.append((spacing_px, bl))

    print(f"  ハッチングレベル: {[(f'{s:.1f}px, <{b}') for s, b in hatch_levels]}")

    # 方向に応じた座標計算
    # 'right-up' (/): 斜線は (x, img_h-1-x+offset) 方向
    # 'left-up'  (\): 斜線は (x, x-offset) 方向
    is_right_up = (hatch_direction == 'right-up')

    for spacing_px, brightness_limit in hatch_levels:
        spacing_int = max(1, int(round(spacing_px)))

        # offset の範囲: -(img_h-1) ~ (img_w-1)
        offset_start = -(img_h - 1)
        offset_end = img_w - 1

        for offset in range(offset_start, offset_end + 1, spacing_int):
            # この斜線上の有効ピクセル x 範囲を決定
            x_start = max(0, offset)
            x_end = min(img_w - 1, offset + img_h - 1)

            if x_start > x_end:
                continue

            # 斜線上を走査し、描画すべき連続セグメントを収集
            seg_start = None  # セグメントの開始ピクセル x 座標

            for x in range(x_start, x_end + 2):  # +2: 終端でセグメントを閉じるため
                if x <= x_end:
                    if is_right_up:
                        # / 方向: x が増えると y が減る
                        y = (img_h - 1) - (x - offset)
                    else:
                        # \ 方向: x が増えると y が増える
                        y = x - offset
                    v = pixels[x, y]
                    draw = v < brightness_limit
                else:
                    draw = False  # 終端: セグメントを閉じる

                if draw:
                    if seg_start is None:
                        seg_start = x
                else:
                    if seg_start is not None:
                        # セグメント [seg_start, x-1] を SVG path として出力
                        seg_end = x - 1
                        x1_mm = seg_start * scale_x
                        x2_mm = seg_end * scale_x
                        if is_right_up:
                            y1_mm = ((img_h - 1) - (seg_start - offset)) * scale_y
                            y2_mm = ((img_h - 1) - (seg_end - offset)) * scale_y
                        else:
                            y1_mm = (seg_start - offset) * scale_y
                            y2_mm = (seg_end - offset) * scale_y

                        line_len = math.sqrt(
                            (x2_mm - x1_mm) ** 2 + (y2_mm - y1_mm) ** 2
                        )
                        if line_len > 0.1:
                            svg_paths.append(
                                f'  <path d="M {x1_mm:.3f} {y1_mm:.3f}'
                                f' L {x2_mm:.3f} {y2_mm:.3f}" />'
                            )
                            hatch_line_count += 1
                        seg_start = None

    if not svg_paths:
        print("警告: 描画する線がありません")
        return None, 0, 0

    # --- 3. SVG ファイルを生成 ---
    svg_fd, svg_path = tempfile.mkstemp(suffix='.svg')
    os.close(svg_fd)

    with open(svg_path, 'w') as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" '
                f'width="{final_w_mm:.4f}mm" height="{final_h_mm:.4f}mm" '
                f'viewBox="0 0 {final_w_mm:.4f} {final_h_mm:.4f}">\n')
        # 全パス共通: 線描画のみ (塗りつぶしなし)
        stroke_w = min(scale_x, scale_y) * 0.5
        f.write(f'<g fill="none" stroke="black" stroke-width="{stroke_w:.3f}">\n')

        for path_elem in svg_paths:
            f.write(path_elem + '\n')

        f.write('</g>\n')
        f.write('</svg>\n')

    print(f"SVG変換完了: {svg_path}")
    print(f"  画像サイズ: {img_w}x{img_h} px")
    print(f"  描画サイズ: {final_w_mm:.1f}x{final_h_mm:.1f} mm")
    print(f"  輪郭パス数: {potrace_path_count} (potrace ベジェ曲線)")
    print(f"  ハッチング線数: {hatch_line_count}")

    return svg_path, final_w_mm, final_h_mm


def image_to_gcode(image_path, threshold=DEFAULT_THRESHOLD,
                   scale=DEFAULT_SCALE,
                   max_width=DEFAULT_MAX_WIDTH,
                   max_height=DEFAULT_MAX_HEIGHT,
                   svg_output=None,
                   hatch_direction='right-up'):
    """
    PNG画像をGcodeに変換する (Pillow + potrace + svg-to-gcode パイプライン)

    変換フロー:
      1. PNG → グレースケール変換 & リサイズ (Pillow)
      2. 暗い領域 → potrace でベジェ曲線に変換 (輪郭線)
      3. 中間色領域 → 斜線ハッチング → SVG 生成
      4. SVG → Gcode (svg-to-gcode)

    Args:
        image_path: PNG画像ファイルのパス
        threshold: 2値化閾値 (0-255)
        scale: mm/pixel のスケール
        max_width: 最大描画幅 (mm)
        max_height: 最大描画高さ (mm)
        svg_output: SVG中間ファイルの保存先パス (None の場合は保存しない)
        hatch_direction: ハッチング方向 ('right-up' または 'left-up')

    Returns:
        Gcodeコマンドのリスト
    """
    if not _HAS_SVG_TO_GCODE:
        print("エラー: svg-to-gcode がインストールされていません")
        print("  pip install svg-to-gcode")
        return []

    # Step 1-3: PNG → SVG (Pillow + potrace)
    svg_path, width_mm, height_mm = _png_to_svg(
        image_path, threshold, scale, max_width, max_height,
        hatch_direction=hatch_direction
    )
    if svg_path is None:
        return []

    try:
        # Step 4: SVG → Gcode (svg-to-gcode)
        # ペンプロッタ用カスタムインターフェースを使用
        custom_header = [
            "G28        ; ホーミング",
            "M5         ; ペンアップ",
        ]
        custom_footer = [
            "M5         ; ペンアップ",
            "G0 X0 Y0   ; 原点に戻る",
        ]

        compiler = Compiler(
            interface_class=PenPlotterGcode,
            movement_speed=TRAVEL_RATE,
            cutting_speed=FEED_RATE,
            pass_depth=0,           # Z軸の深さ変更なし (ペンプロッタ)
            dwell_time=0,
            custom_header=custom_header,
            custom_footer=custom_footer,
        )

        # SVG パース
        curves = svg_parse_file(svg_path)
        print(f"SVGパース完了: {len(curves)} カーブ検出")

        # カーブをGcodeにコンパイル
        compiler.append_curves(curves)

        # Gcode生成
        gcode_text = compiler.compile()

        # コメントヘッダーを追加
        header_comments = [
            f"; Generated by Plotter Host (Pillow + svg-to-gcode)",
            f"; Image: {os.path.basename(image_path)}",
            f"; Drawing size: {width_mm:.1f}x{height_mm:.1f} mm",
            f"; Curves: {len(curves)}",
        ]

        gcode_lines = header_comments + gcode_text.split('\n')

        # 空行と末尾セミコロンをクリーンアップ
        cleaned = []
        for line in gcode_lines:
            line = line.rstrip(';').strip()
            if line:
                cleaned.append(line)
        cleaned.append("; END")

        # 統計
        line_count = sum(1 for l in cleaned if l.startswith('G1'))
        move_count = sum(1 for l in cleaned if l.startswith('G0'))
        print(f"Gcode生成完了: {len(cleaned)} 行 (描画: {line_count}, 移動: {move_count})")

        return cleaned

    finally:
        # SVG 中間ファイルの保存 or 削除
        if svg_output and os.path.exists(svg_path):
            shutil.copy2(svg_path, svg_output)
            print(f"SVGファイル保存: {svg_output}")
        if os.path.exists(svg_path):
            os.unlink(svg_path)


def save_gcode(gcode_lines, output_path):
    """GcodeをファイルにGcode保存"""
    with open(output_path, 'w') as f:
        for line in gcode_lines:
            f.write(line + '\n')
    print(f"Gcodeファイル保存: {output_path}")


def load_gcode(file_path):
    """Gcodeファイルを読み込む"""
    if not os.path.exists(file_path):
        print(f"エラー: ファイルが見つかりません: {file_path}")
        return []
    with open(file_path, 'r') as f:
        lines = [line.strip() for line in f if line.strip() and not line.startswith(';')]
    print(f"Gcode読み込み完了: {len(lines)} コマンド")
    return lines


# =============================================================
# Gcode送信
# =============================================================
def send_gcode(conn, gcode_lines):
    """Gcodeコマンドリストをデバイスに送信"""
    total = len(gcode_lines)
    print(f"\n--- Gcode送信開始 ({total} コマンド) ---")

    for i, line in enumerate(gcode_lines):
        # コメント行はスキップ
        if line.startswith(';'):
            continue

        # コメント部分を除去
        cmd = line.split(';')[0].strip()
        if not cmd:
            continue

        progress = (i + 1) / total * 100
        print(f"  [{progress:5.1f}%] -> {cmd}")

        resp = conn.send(cmd)
        print(f"           <- {resp}")

        if resp.startswith("ERR"):
            print(f"  *** エラー発生: {resp} ***")
            answer = input("  続行しますか? (y/n): ").strip().lower()
            if answer != 'y':
                print("送信を中断しました")
                return False

    print("--- Gcode送信完了 ---\n")
    return True


# =============================================================
# 手動制御モード
# =============================================================
def manual_control(conn):
    """
    対話型の手動制御モード

    キーボードでX/Y軸を微調整し、ペンの上げ下げを操作する
    """
    jog = JOG_STEP
    current_x = 0.0
    current_y = 0.0

    print("\n===== 手動制御モード =====")
    print("コマンド一覧:")
    print("  w / s     : Y軸 前進/後退")
    print("  a / d     : X軸 左/右")
    print("  u         : ペンアップ")
    print("  j         : ペンダウン")
    print("  o         : 現在位置を原点(0,0)に設定")
    print("  h         : ホーミング (原点リセット)")
    print("  p         : 現在位置を表示")
    print("  +/-       : 移動量を増減 (現在: {:.1f} mm)".format(jog))
    print("  g <gcode> : Gcodeコマンドを直接送信")
    print("  q         : 終了")
    print("=" * 30)

    while True:
        try:
            cmd = input("\n手動制御> ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            print("\n手動制御を終了します")
            break

        if not cmd:
            continue

        if cmd == 'q':
            print("手動制御を終了します")
            break
        elif cmd == 'w':
            current_y += jog
            conn.send_and_print(f"G0 X{current_x:.2f} Y{current_y:.2f}")
        elif cmd == 's':
            current_y -= jog
            conn.send_and_print(f"G0 X{current_x:.2f} Y{current_y:.2f}")
        elif cmd == 'a':
            current_x -= jog
            conn.send_and_print(f"G0 X{current_x:.2f} Y{current_y:.2f}")
        elif cmd == 'd':
            current_x += jog
            conn.send_and_print(f"G0 X{current_x:.2f} Y{current_y:.2f}")
        elif cmd == 'u':
            conn.send_and_print("M5")
        elif cmd == 'j':
            conn.send_and_print("M3")
        elif cmd == 'h':
            conn.send_and_print(f"G0 X0.00 Y0.00")
            current_x = 0.0
            current_y = 0.0
        elif cmd == 'o':
            # 現在位置を原点(0,0)に設定
            conn.send_and_print("G92")
            current_x = 0.0
            current_y = 0.0
            print("  現在位置を原点 (0, 0) に設定しました")
        elif cmd == 'p':
            conn.send_and_print("M114")
        elif cmd == '+':
            jog *= 2
            print(f"  移動量: {jog:.1f} mm")
        elif cmd == '-':
            jog /= 2
            if jog < 0.1:
                jog = 0.1
            print(f"  移動量: {jog:.1f} mm")
        elif cmd.startswith('g '):
            raw_gcode = cmd[2:].strip().upper()
            conn.send_and_print(raw_gcode)
        else:
            print("  不明なコマンドです。'q' で終了")


# =============================================================
# メインメニュー
# =============================================================
def interactive_menu():
    """対話型メインメニュー"""
    conn = PlotterConnection()
    connected = False

    print("\n" + "=" * 40)
    print("  ペンプロッタ コントローラー")
    print("=" * 40)

    while True:
        print("\n--- メインメニュー ---")
        print("  1. シリアルポート接続")
        print("  2. PNG画像をGcodeに変換")
        print("  3. Gcodeファイルを送信")
        print("  4. 手動制御モード")
        print("  5. シリアルポート一覧")
        print("  6. 切断")
        print("  0. 終了")

        try:
            choice = input("\n選択> ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n終了します")
            break

        if choice == '1':
            # --- シリアルポート接続 ---
            ports = PlotterConnection.list_ports()
            if ports:
                port = input(f"ポートを入力 [{ports[0]}]: ").strip()
                if not port:
                    port = ports[0]
            else:
                port = input("ポートを入力: ").strip()

            if port:
                try:
                    conn.connect(port)
                    connected = True
                except Exception as e:
                    print(f"接続エラー: {e}")

        elif choice == '2':
            # --- PNG → Gcode 変換 ---
            image_path = input("PNG画像のパス: ").strip()
            if not image_path:
                print("キャンセルしました")
                continue

            # パラメータ入力
            thresh_str = input(f"2値化閾値 [{DEFAULT_THRESHOLD}]: ").strip()
            threshold = int(thresh_str) if thresh_str else DEFAULT_THRESHOLD

            scale_str = input(f"スケール mm/px [{DEFAULT_SCALE}]: ").strip()
            scale = float(scale_str) if scale_str else DEFAULT_SCALE

            gcode = image_to_gcode(image_path, threshold=threshold, scale=scale,
                                   svg_output=f"{os.path.splitext(os.path.basename(image_path))[0]}.svg")
            if gcode:
                # 保存
                base = os.path.splitext(os.path.basename(image_path))[0]
                output_path = f"{base}.gcode"
                out_str = input(f"保存先 [{output_path}]: ").strip()
                if out_str:
                    output_path = out_str
                save_gcode(gcode, output_path)

                # そのまま送信するか
                if connected:
                    send_now = input("すぐに送信しますか? (y/n): ").strip().lower()
                    if send_now == 'y':
                        send_gcode(conn, gcode)

        elif choice == '3':
            # --- Gcodeファイル送信 ---
            if not connected:
                print("先にシリアルポートに接続してください (メニュー 1)")
                continue

            file_path = input("Gcodeファイルのパス: ").strip()
            if not file_path:
                print("キャンセルしました")
                continue

            gcode = load_gcode(file_path)
            if gcode:
                send_gcode(conn, gcode)

        elif choice == '4':
            # --- 手動制御 ---
            if not connected:
                print("先にシリアルポートに接続してください (メニュー 1)")
                continue
            manual_control(conn)

        elif choice == '5':
            # --- ポート一覧 ---
            PlotterConnection.list_ports()

        elif choice == '6':
            # --- 切断 ---
            conn.disconnect()
            connected = False

        elif choice == '0':
            conn.disconnect()
            print("終了します")
            break
        else:
            print("不明な選択です")


# =============================================================
# CLI エントリポイント
# =============================================================
def main():
    parser = argparse.ArgumentParser(description="ペンプロッタ コントローラー")
    subparsers = parser.add_subparsers(dest='command')

    # convert サブコマンド
    p_convert = subparsers.add_parser('convert', help='PNG画像をGcodeに変換')
    p_convert.add_argument('image', help='PNG画像ファイルのパス')
    p_convert.add_argument('-o', '--output', help='出力Gcodeファイル名')
    p_convert.add_argument('-t', '--threshold', type=int, default=DEFAULT_THRESHOLD,
                           help=f'2値化閾値 (default: {DEFAULT_THRESHOLD})')
    p_convert.add_argument('-s', '--scale', type=float, default=DEFAULT_SCALE,
                           help=f'スケール mm/px (default: {DEFAULT_SCALE})')
    p_convert.add_argument('--max-width', type=float, default=DEFAULT_MAX_WIDTH,
                           help=f'最大描画幅 mm (default: {DEFAULT_MAX_WIDTH})')
    p_convert.add_argument('--max-height', type=float, default=DEFAULT_MAX_HEIGHT,
                           help=f'最大描画高さ mm (default: {DEFAULT_MAX_HEIGHT})')
    p_convert.add_argument('--hatch-direction', choices=['right-up', 'left-up'],
                           default='right-up',
                           help='ハッチング方向: right-up=/ left-up=\\ (default: right-up)')

    # send サブコマンド
    p_send = subparsers.add_parser('send', help='Gcodeファイルをデバイスに送信')
    p_send.add_argument('file', help='Gcodeファイルのパス')
    p_send.add_argument('-p', '--port', help='シリアルポート')
    p_send.add_argument('-b', '--baud', type=int, default=DEFAULT_BAUD,
                        help=f'ボーレート (default: {DEFAULT_BAUD})')

    # manual サブコマンド
    p_manual = subparsers.add_parser('manual', help='手動制御モード')
    p_manual.add_argument('-p', '--port', help='シリアルポート')
    p_manual.add_argument('-b', '--baud', type=int, default=DEFAULT_BAUD,
                          help=f'ボーレート (default: {DEFAULT_BAUD})')

    # ports サブコマンド
    subparsers.add_parser('ports', help='シリアルポート一覧')

    args = parser.parse_args()

    if args.command == 'convert':
        output = args.output
        if not output:
            base = os.path.splitext(os.path.basename(args.image))[0]
            output = f"{base}.gcode"

        svg_output = os.path.splitext(output)[0] + ".svg"
        gcode = image_to_gcode(args.image,
                               threshold=args.threshold,
                               scale=args.scale,
                               max_width=args.max_width,
                               max_height=args.max_height,
                               svg_output=svg_output,
                               hatch_direction=args.hatch_direction)
        if gcode:
            save_gcode(gcode, output)

    elif args.command == 'send':
        gcode = load_gcode(args.file)
        if not gcode:
            return

        conn = PlotterConnection(port=args.port, baud=args.baud)
        if not args.port:
            ports = PlotterConnection.list_ports()
            if ports:
                conn.port = ports[0]
            else:
                print("エラー: ポートが見つかりません")
                return
        try:
            conn.connect()
            send_gcode(conn, gcode)
        finally:
            conn.disconnect()

    elif args.command == 'manual':
        conn = PlotterConnection(port=args.port, baud=args.baud)
        if not args.port:
            ports = PlotterConnection.list_ports()
            if ports:
                conn.port = ports[0]
            else:
                print("エラー: ポートが見つかりません")
                return
        try:
            conn.connect()
            manual_control(conn)
        finally:
            conn.disconnect()

    elif args.command == 'ports':
        PlotterConnection.list_ports()

    else:
        # サブコマンドなし → 対話型メニュー
        interactive_menu()


if __name__ == '__main__':
    main()

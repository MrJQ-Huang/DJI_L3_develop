import os
from pathlib import Path

# Display-only translation: machine-readable detection labels stay in English.
_EN = ("person|bicycle|car|motorcycle|airplane|bus|train|truck|boat|traffic light|"
       "fire hydrant|stop sign|parking meter|bench|bird|cat|dog|horse|sheep|cow|"
       "elephant|bear|zebra|giraffe|backpack|umbrella|handbag|tie|suitcase|frisbee|"
       "skis|snowboard|sports ball|kite|baseball bat|baseball glove|skateboard|surfboard|"
       "tennis racket|bottle|wine glass|cup|fork|knife|spoon|bowl|banana|apple|sandwich|"
       "orange|broccoli|carrot|hot dog|pizza|donut|cake|chair|couch|potted plant|bed|"
       "dining table|toilet|tv|laptop|mouse|remote|keyboard|cell phone|microwave|oven|"
       "toaster|sink|refrigerator|book|clock|vase|scissors|teddy bear|hair drier|toothbrush")
_ZH = ("行人|自行车|汽车|摩托车|飞机|公交车|火车|卡车|船|交通信号灯|消防栓|停车标志|"
       "停车计时器|长椅|鸟|猫|狗|马|羊|牛|大象|熊|斑马|长颈鹿|背包|雨伞|手提包|领带|"
       "行李箱|飞盘|滑雪板|单板滑雪板|运动球|风筝|棒球棒|棒球手套|滑板|冲浪板|网球拍|"
       "瓶子|酒杯|杯子|叉子|刀|勺子|碗|香蕉|苹果|三明治|橙子|西兰花|胡萝卜|热狗|披萨|"
       "甜甜圈|蛋糕|椅子|沙发|盆栽|床|餐桌|马桶|电视|笔记本电脑|鼠标|遥控器|键盘|手机|"
       "微波炉|烤箱|烤面包机|水槽|冰箱|书|时钟|花瓶|剪刀|泰迪熊|吹风机|牙刷")
LABELS_ZH = dict(zip(_EN.split("|"), _ZH.split("|")))


def resolve_font(font=None, size=22):
    """Require a local CJK font; never silently render Chinese as missing glyphs."""
    from PIL import ImageFont
    explicit = font or os.environ.get("PERCEPTION_FONT")
    if explicit:
        return ImageFont.truetype(str(Path(explicit).expanduser()), size=size)
    candidates = (
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
        "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
        "/System/Library/Fonts/PingFang.ttc",
        "C:/Windows/Fonts/msyh.ttc",
    )
    for candidate in candidates:
        if Path(candidate).is_file():
            return ImageFont.truetype(candidate, size=size)
    raise FileNotFoundError("未找到中文字体；请通过 --font 或 PERCEPTION_FONT 指定本地 CJK 字体")


def annotation_text(detection, labels=None):
    label = (labels or {}).get(detection["label"], LABELS_ZH.get(detection["label"], detection["label"]))
    identity = "" if detection.get("track_id") is None else f" 编号 {detection['track_id']}"
    distance = detection.get("distance_m")
    reason = detection.get("distance_quality", {}).get("reason")
    unknown = ("无点云" if reason in (None, "no_pointcloud", "no_cloud") else
               "融合未启用" if reason == "fusion_disabled" else "测距未通过")
    distance_text = f"距离未知（{unknown}）" if distance is None else f"距离 {distance:.2f} 米"
    return f"{label} {detection['confidence']:.0%}{identity}\n{distance_text}"


def _label_position(preferred_x, preferred_y, width, height, canvas, occupied):
    """Choose the nearest unoccupied label rectangle, keeping Chinese legible."""
    max_x, max_y = max(0, canvas.width - width), max(0, canvas.height - height)
    x, y = max(0, min(preferred_x, max_x)), max(0, min(preferred_y, max_y))
    candidates = {(x, y)}
    for step in range(1 + canvas.height // max(height + 4, 1)):
        for sign in (-1, 1):
            candidate_y = max(0, min(y + sign * step * (height + 4), max_y))
            for candidate_x in (x, 0, max_x):
                candidates.add((candidate_x, candidate_y))

    def overlap(position):
        left, top = position
        return sum(max(0, min(left + width, right) - max(left, old_left))
                   * max(0, min(top + height, bottom) - max(top, old_top))
                   for old_left, old_top, right, bottom in occupied)

    positions = sorted(candidates, key=lambda p: (abs(p[0] - x) + abs(p[1] - y), p[1], p[0]))
    best, area = positions[0], float("inf")
    for position in positions:
        candidate_area = overlap(position)
        if candidate_area < area:
            best, area = position, candidate_area
        if candidate_area == 0:
            break
    return best


def annotate(image_bgr, detections, *, font=None, font_size=22, labels=None):
    """Return a new BGR ndarray; never change input pixels or detection dictionaries."""
    import numpy as np
    from PIL import Image, ImageDraw
    selected = resolve_font(font, font_size) if font is None or isinstance(font, (str, Path)) else font
    canvas = Image.fromarray(image_bgr[:, :, ::-1].copy())
    draw = ImageDraw.Draw(canvas)
    occupied, text_layers = [], []
    palette = ((40, 220, 140), (80, 205, 255), (255, 215, 70),
               (255, 155, 90), (230, 140, 255), (180, 220, 255))
    for detection in detections:
        x1, y1, x2, y2 = detection["bbox_xyxy"]
        color = palette[(detection.get("track_id") or detection["class_id"]) % len(palette)]
        draw.rectangle((x1, y1, x2, y2), outline=color, width=3)
        text = annotation_text(detection, labels)
        bounds = draw.multiline_textbbox((0, 0), text, font=selected, spacing=3)
        width, height = bounds[2] - bounds[0], bounds[3] - bounds[1]
        x, y = _label_position(int(x1), int(y1) - height - 8, width + 8, height + 8, canvas, occupied)
        occupied.append((x, y, x + width + 8, y + height + 8))
        text_layers.append((x, y, width, height, bounds, text, color))
    # Draw all labels after boxes so another box cannot strike through text.
    for x, y, width, height, bounds, text, color in text_layers:
        draw.rectangle((x, y, x + width + 8, y + height + 8), fill=(18, 35, 30))
        draw.multiline_text((x + 4 - bounds[0], y + 4 - bounds[1]), text,
                            font=selected, fill=color, spacing=3)
    return np.asarray(canvas)[:, :, ::-1].copy()

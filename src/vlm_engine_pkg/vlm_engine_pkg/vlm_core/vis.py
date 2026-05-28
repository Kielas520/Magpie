import cv2
import random
import json
import numpy as np
from PIL import Image, ImageDraw, ImageFont

def _get_font(font_size: int):
    """优先使用支持中文的字体。"""
    # 常见 Linux 中文字体路径（按优先级尝试）
    chinese_fonts = [
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    ]
    for path in chinese_fonts:
        try:
            return ImageFont.truetype(path, font_size)
        except OSError:
            continue
    try:
        return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", font_size)
    except OSError:
        return ImageFont.load_default()


def render_text_img(
    text, font_size=24, color=(255, 255, 255)
):
    """生成透明背景文字图（支持中英文）。"""
    font = _get_font(font_size)

    # 创建一个空白图像以获取文本的尺寸
    temp_image = Image.new("RGB", (1, 1))
    draw = ImageDraw.Draw(temp_image)
    bbox = draw.textbbox((0, 0), text, font=font)
    width, height = bbox[2] - bbox[0], bbox[3] - bbox[1]

    # 创建足够大的图像来容纳文本
    image = Image.new("RGB", (width, height), (0, 0, 0))  # type: ignore
    draw = ImageDraw.Draw(image)
    draw.text((0, 0), text, font=font, fill=color)

    return image


def overlay_image(background, foreground, x_offset, y_offset):
    fg = np.array(foreground)  # 将 PIL 图像转换为 NumPy 数组
    fh, fw = fg.shape[:2]
    bg = background.copy()
    bg[y_offset : y_offset + fh, x_offset : x_offset + fw] = fg
    return bg


def draw_bbox(
    image_input,
    data: dict,
    prompt: str | None = None,
    output_path: str | None = None,
    normalized_range: float | None = None,
):
    """
    根据输入字典绘制边界框 (适配objs字典格式)

    Args:
        image_input (str | np.ndarray): 图片路径或 cv2 图像
        data (dict): 输入数据，包含objs字段
        output_path (str | None): 输出图片路径，如果为None则不保存
        normalized_range (float | None): 如果传入，则表示输入坐标是归一化的
    """
    if isinstance(image_input, str):
        img = cv2.imread(image_input)
        if img is None:
            raise ValueError(f"无法读取图片: {image_input}")
    else:
        img = image_input.copy()

    h, w = img.shape[:2]

    # 可选：左侧半透明遮罩（设为 0 则关闭）
    mask_percentage = 0  # 原为 20，会遮住左侧 20% 区域
    if mask_percentage > 0:
        overlay = img.copy()
        mask_width = int(w * mask_percentage / 100)
        cv2.rectangle(overlay, (0, 0), (mask_width, h), (0, 0, 0), -1)
        img = cv2.addWeighted(overlay, 0.5, img, 0.5, 0)

    objs = data.get("objs", {})
    acts = data.get("acts")
    say = data.get("say")
    task = data.get("task")

    # 中文任务和 say 用贴图方式
    if prompt is not None:
        text_img = render_text_img(
            f"prompt: {prompt}", font_size=20, color=(255, 255, 0)
        )
        img = overlay_image(img, text_img, 10, h - 90)
    if say:
        text_img = render_text_img(f"say: {say}", font_size=20, color=(255, 255, 255))
        img = overlay_image(img, text_img, 10, h - 60)
    if task:
        text_img = render_text_img(f"task: {task}", font_size=20, color=(255, 255, 255))
        img = overlay_image(img, text_img, 10, h - 30)

    # 显示任务描述（如果存在）
    if acts:
        # 设置字体和大小
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.7
        thickness = 2

        # 计算所有动作文本的尺寸
        act_strings = [
            f"{act[0]}({act[1]})" if len(act) > 1 else act[0] for act in acts
        ]
        line_height = 30  # 每行的高度
        start_y = 30  # 起始Y位置

        # 绘制每个动作
        for i, act_str in enumerate(act_strings):
            y_position = start_y + i * line_height
            # 确保不会绘制超出图像范围
            if y_position < h - 10:
                cv2.putText(
                    img,
                    act_str,
                    (10, y_position),
                    font,
                    font_scale,
                    (255, 255, 255),
                    thickness,
                )
            else:
                # 如果超出范围，显示省略号
                cv2.putText(
                    img,
                    "...",
                    (10, h - 10),
                    font,
                    font_scale,
                    (255, 255, 255),
                    thickness,
                )
                break

    # 给每个类别随机分配颜色
    colors = {
        name: (random.randint(0, 255), random.randint(0, 255), random.randint(0, 255))
        for name in objs
    }

    # 绘制边界框和标签
    for name, box in objs.items():
        x1, y1, x2, y2 = box
        if normalized_range:
            x1 = int(x1 * w / normalized_range)
            x2 = int(x2 * w / normalized_range)
            y1 = int(y1 * h / normalized_range)
            y2 = int(y2 * h / normalized_range)
        else:
            x1, y1, x2, y2 = map(int, [x1, y1, x2, y2])

        # 保证边界框在图片范围内
        x1, x2 = max(0, x1), min(w, x2)
        y1, y2 = max(0, y1), min(h, y2)

        color = colors[name]
        # 绘制边界框
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        # 绘制文字标签
        text_size = cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)[0]
        cv2.rectangle(
            img, (x1, y1 - text_size[1] - 4), (x1 + text_size[0], y1), color, -1
        )
        cv2.putText(
            img, name, (x1, y1 - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2
        )

    if output_path:
        cv2.imwrite(output_path, img)
        print(f"结果已保存到: {output_path}")

    return img


if __name__ == "__main__":
    image_path = "tmp/test1.png"
    # image_path = "tmp/test_resized.png"

    # 紧凑数组格式
    result_json_fix = """


{
  "objs": {
    "banana": [267, 187, 267, 187],
    "lemon": [339, 237, 339, 237],
    "apple": [278, 340, 278, 340],
    "kiwi fruit": [321, 321, 321, 321],
    "bottle of water": [188, 107, 188, 107],
    "can of drink": [267, 30, 267, 30],
    "carton of milk": [232, 255, 232, 255],
    "green carton of milk": [326, 276, 326, 276],
    "bottle of water (front)": [429, 107, 429, 107]
  }
}
    """

    prompt = "把奶龙放到白色托盘里"

    result_list = json.loads(result_json_fix)

    img = draw_bbox(image_path, result_list)
    cv2.imshow("YOLO", img)

    img = draw_bbox(image_path, result_list, prompt, None, 1000.0)
    cv2.imshow("YOLO_NORM", img)
    cv2.waitKey(0)

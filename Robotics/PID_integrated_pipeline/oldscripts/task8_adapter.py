from cv_tip_detector import detect_root_tips_from_image


def detect_root_tips_task8(image_path: str):
    lengths, tips = detect_root_tips_from_image(image_path)

    out = []
    for t in tips:
        if t is None:
            continue
        out.append({"x": int(t[0]), "y": int(t[1])})
    return out

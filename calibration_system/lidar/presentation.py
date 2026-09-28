"""UI-only interpretation of the existing AT128 controller's status messages."""


def lidar_status_presentation(message):
    """Return stream state and a short label; callers retain the full detail.

    Process activity alone does not imply receiving point clouds. Keep first-
    frame waiting, interrupted streams and deliberate stops distinct.
    """
    text = str(message or "")
    if "正在停止" in text:
        return "offline", "正在停止…"
    if "已停止" in text:
        return "offline", "已停止"
    if not text or "未启动" in text:
        return "offline", "未启动"
    if "已中断" in text:
        return "stale", "数据中断"
    if "采集中" in text:
        return "online", "采集中"
    if "正在启动" in text or "等待" in text:
        return "waiting", "等待数据"
    # Remaining messages originate from validation failures, process exits or
    # device ownership conflicts in LidarController, not arbitrary log text.
    return "error", "采集异常"

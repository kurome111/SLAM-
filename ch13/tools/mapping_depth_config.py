"""Read the default depth mapping mode shared by project launch scripts."""
from pathlib import Path

import yaml


DEPTH_MODES = ("legacy", "edge_consistency")


def add_depth_mode_argument(parser):
    parser.add_argument("--depth-mode", choices=DEPTH_MODES,
                        help="覆盖 config/mapping_depth.yaml 中的建图深度模式")


def resolve_depth_mode(project, override=None):
    if override is not None:
        return override
    path = project / "config/mapping_depth.yaml"
    try:
        settings = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"无法读取建图设置 {path}：{exc}") from exc
    mode = settings.get("mapping_depth_mode") if isinstance(settings, dict) else None
    if mode not in DEPTH_MODES:
        raise ValueError(f"{path} 的 mapping_depth_mode 必须为 legacy 或 edge_consistency")
    return mode


if __name__ == "__main__":
    try:
        print(resolve_depth_mode(Path(__file__).resolve().parents[1]))
    except ValueError as exc:
        raise SystemExit(f"错误：{exc}") from None

#!/usr/bin/env python3
"""Run official Fast-FoundationStereo weights on a prepared ch13 stereo bundle."""
import argparse
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter


def cuda_predictor(repo, weights):
    if not (repo / "scripts/run_demo.py").is_file():
        raise ValueError(f"请指定官方 Fast-FoundationStereo 仓库：{repo}")
    config = weights.parent / "cfg.yaml"
    if not weights.is_file() or not config.is_file():
        raise FileNotFoundError(f"需要权重 {weights} 和同目录的 cfg.yaml")
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError("没有可用的 CUDA 设备。请在已安装官方推理环境的 NVIDIA GPU 主机运行。")
    sys.path.insert(0, str(repo))
    from core.utils.utils import InputPadder
    from Utils import AMP_DTYPE

    # Match upstream run_demo.py and deserialize only the user's official checkpoint.
    model = torch.load(weights, map_location="cpu", weights_only=False)
    model.args.valid_iters = 8
    model.args.max_disp = 192
    model.cuda().eval()

    def predict(left, right):
        with torch.inference_mode():
            tensors = [torch.as_tensor(image, device="cuda")[None, None]
                       .expand(-1, 3, -1, -1).float() for image in (left, right)]
            padder = InputPadder(tensors[0].shape, divis_by=32, force_square=False)
            left_tensor, right_tensor = padder.pad(*tensors)
            torch.cuda.synchronize()
            start = perf_counter()
            with torch.amp.autocast("cuda", enabled=True, dtype=AMP_DTYPE):
                disparity = model.forward(left_tensor, right_tensor, iters=model.args.valid_iters,
                                          test_mode=True, optimize_build_volume="pytorch1")
            torch.cuda.synchronize()
            elapsed = perf_counter() - start
            return padder.unpad(disparity.float()).reshape(left.shape).cpu().numpy(), elapsed

    return predict, {"backend": "PyTorch CUDA", "device": torch.cuda.get_device_name(),
                     "valid_iters": model.args.valid_iters, "max_disparity": model.args.max_disp}


def onnx_cpu_predictor(model_path, threads):
    import numpy as np
    import onnxruntime as ort

    if not model_path.is_file():
        raise FileNotFoundError(f"找不到 ONNX 模型：{model_path}")
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model_path), sess_options=options, providers=["CPUExecutionProvider"])
    shapes = {tensor.name: tensor.shape for tensor in session.get_inputs()}
    if shapes.keys() != {"left_image", "right_image"} or "disparity" not in {
            tensor.name for tensor in session.get_outputs()}:
        raise ValueError("ONNX 文件的输入输出与 NVIDIA 的 Fast-FoundationStereo 导出格式不一致")
    mean = np.asarray([123.675, 116.28, 103.53], dtype=np.float32).reshape(1, 3, 1, 1)
    std = np.asarray([58.395, 57.12, 57.375], dtype=np.float32).reshape(1, 3, 1, 1)

    def predict(left, right):
        height, width = left.shape
        padding = ((0, (-height) % 32), (0, (-width) % 32))
        inputs = {}
        for name, image in (("left_image", left), ("right_image", right)):
            padded = np.pad(image, padding, mode="edge").astype(np.float32)
            tensor = np.ascontiguousarray((padded[None, None] - mean) / std)
            if any(isinstance(dim, int) and dim != actual
                   for dim, actual in zip(shapes[name], tensor.shape)):
                raise ValueError(f"ONNX 固定尺寸 {shapes[name]} 不匹配 {tensor.shape}。请使用官方动态尺寸版本。")
            inputs[name] = tensor
        start = perf_counter()
        disparity, = session.run(["disparity"], inputs)
        elapsed = perf_counter() - start
        return disparity[0, 0, :height, :width], elapsed

    return predict, {"backend": f"ONNX Runtime {ort.__version__}", "device": "CPU", "threads": threads}


def infer(bundle, output, model_path, predict, backend):
    import cv2
    import numpy as np

    if output.exists():
        raise FileExistsError(f"输出已经存在：{output}。请用 --output 指定新目录。")
    metadata = json.loads((bundle / "bundle.json").read_text(encoding="utf-8"))
    if metadata["format"] != "ch13-stereo-bundle-v1":
        raise ValueError("无法识别的双目图像包")
    stamps = [int(stamp) for stamp in metadata["stamps_ns"]]
    if not stamps:
        raise ValueError("双目图像包没有帧")

    def read_image(path):
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if (image is None or image.shape != (metadata["height"], metadata["width"])
                or image.dtype != np.uint8):
            raise ValueError(f"图像必须为包内规格的灰度 PNG：{path}")
        return image

    output.parent.mkdir(parents=True, exist_ok=True)
    seconds = []
    with TemporaryDirectory(prefix=".ffs-", dir=output.parent) as tmp:
        target = Path(tmp) / "predictions"
        target.mkdir()
        for index, stamp in enumerate(stamps, 1):
            left = read_image(bundle / "left" / f"{stamp}.png")
            right = read_image(bundle / "right" / f"{stamp}.png")
            disparity, elapsed = predict(left, right)
            if disparity.shape != left.shape:
                raise ValueError(f"视差图尺寸不匹配：{disparity.shape}，应为 {left.shape}")
            seconds.append(elapsed)
            depth = np.full(disparity.shape, np.nan, dtype=np.float32)
            np.divide(metadata["fx_baseline"], disparity, out=depth,
                      where=np.isfinite(disparity) & (disparity > 0))
            np.save(target / f"{stamp}.npy", depth)
            if index == 1 or index % 20 == 0 or index == len(stamps):
                print(f"已完成 {index}/{len(stamps)} 对图像，累计前向 {sum(seconds):.1f} 秒", flush=True)
        (target / "inference.json").write_text(json.dumps({
            "bundle_id": metadata["id"], "model": "Fast-FoundationStereo",
            "weights": f"{model_path.parent.name}/{model_path.name}",
            **backend, "frames": len(stamps),
            "first_frame_s": seconds[0], "forward_total_s": sum(seconds),
            "forward_steady_total_s": sum(seconds[1:]),
        }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        target.rename(output)
    print(f"深度图目录：{output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, default=Path(__file__).resolve().parent)
    backend = parser.add_mutually_exclusive_group(required=True)
    backend.add_argument("--repo", type=Path, help="官方 Fast-FoundationStereo 仓库目录，用 PyTorch CUDA")
    backend.add_argument("--onnx", type=Path, help="官方动态尺寸 ONNX 文件，用 ONNX Runtime CPU")
    parser.add_argument("--weights", type=Path, help="官方 .pth 权重路径")
    parser.add_argument("--threads", type=int, default=min(4, os.cpu_count() or 1), help="CPU 推理线程数")
    parser.add_argument("--output", type=Path, help="默认写到图像包的 predictions 目录")
    args = parser.parse_args()
    bundle = args.bundle.expanduser().resolve()
    output = args.output or bundle / "predictions"
    if args.threads < 1:
        parser.error("--threads 须大于 0")
    if args.onnx and args.weights:
        parser.error("--weights 与 --repo 一起使用")
    try:
        if args.onnx:
            model_path = args.onnx.expanduser().resolve()
            predict, details = onnx_cpu_predictor(model_path, args.threads)
        else:
            repo = args.repo.expanduser().resolve()
            weights = args.weights or repo / "weights/23-36-37/model_best_bp2_serialize.pth"
            model_path = weights.expanduser().resolve()
            predict, details = cuda_predictor(repo, model_path)
        infer(bundle, output.expanduser().resolve(), model_path, predict, details)
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"推理停止：{exc}\n")


if __name__ == "__main__":
    main()

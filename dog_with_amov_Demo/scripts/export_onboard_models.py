#!/usr/bin/env python3
"""Split & INT8-quantize PointPillars (and export cropped CenterPoint) for X30 onboard OpenVINO CPU."""

from pathlib import Path
import sys
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np
import onnx
from onnx import TensorProto, helper, shape_inference
from onnx.utils import Extractor
from onnxruntime.quantization import CalibrationDataReader, QuantFormat, QuantType, quantize_static

AMOV_ROOT = Path("/home/mrjq311/AMOV/p450_perception")
PP_ONNX = AMOV_ROOT / "models/pointpillar.onnx"
KITTI_DATA_DIR = AMOV_ROOT / "build_tools/CUDA-PointPillars/data"
CP_DIR = AMOV_ROOT / "models/centerpoint_short_range"

OUT_DIR = PROJECT_ROOT / "models"
CALIB_DIR = PROJECT_ROOT / "data/calib_samples"


def split_pointpillars(out_dir: Path, grids=((256, 136), (320, 168))):
    print(f"[1/4] Loading and fixing {PP_ONNX} ...")
    model = onnx.load(str(PP_ONNX))

    # Fix ReduceMax keepdims attribute (list [0] -> scalar int 0)
    for node in model.graph.node:
        if node.op_type == "ReduceMax":
            for attr in list(node.attribute):
                if attr.name == "keepdims" and attr.type == onnx.AttributeProto.INTS:
                    val = int(attr.ints[0]) if attr.ints else 0
                    node.attribute.remove(attr)
                    node.attribute.append(helper.make_attribute("keepdims", val))

    # Find PPScatterPlugin node boundaries dynamically
    scatter_node = next(n for n in model.graph.node if "Scatter" in n.op_type)
    pfe_out_name = scatter_node.input[0]  # '333'
    rpn_in_name = scatter_node.output[0]  # '391'

    # Clear stale intermediate value_info so Extractor + shape_inference infer cleanly
    del model.graph.value_info[:]
    model.graph.value_info.append(
        helper.make_tensor_value_info(pfe_out_name, TensorProto.FLOAT, [10000, 64])
    )
    model.graph.value_info.append(
        helper.make_tensor_value_info(rpn_in_name, TensorProto.FLOAT, [1, 64, 496, 432])
    )

    ext = Extractor(model)

    # 1) Extract dynamic-N PFE: voxels [N, 32, 10] -> [N, 64]
    pfe = ext.extract_model(["voxels"], [pfe_out_name])
    pfe.graph.input[0].type.tensor_type.shape.dim[0].ClearField("dim_value")
    pfe.graph.input[0].type.tensor_type.shape.dim[0].dim_param = "N"
    pfe.graph.output[0].type.tensor_type.shape.dim[0].ClearField("dim_value")
    pfe.graph.output[0].type.tensor_type.shape.dim[0].dim_param = "N"

    # Replace hardcoded 10000 in Reshape shape constants with -1 so arbitrary N pillars work
    init_map = {init.name: init for init in pfe.graph.initializer}
    for node in pfe.graph.node:
        if node.op_type == "Reshape" and len(node.input) >= 2 and node.input[1] in init_map:
            init = init_map[node.input[1]]
            arr = onnx.numpy_helper.to_array(init).copy()
            if arr.size >= 2 and (arr[0] == 10000 or arr[0] == 320000):
                arr[0] = -1
                new_init = onnx.numpy_helper.from_array(arr, name=init.name)
                init.CopyFrom(new_init)
    del pfe.graph.value_info[:]
    pfe = shape_inference.infer_shapes(pfe)
    pfe_path = out_dir / "pp_pfe.onnx"
    onnx.save(pfe, str(pfe_path))
    print(f"  Saved dynamic PFE -> {pfe_path}")

    # 2) Extract RPN Head for each dual-hemisphere batch=2 grid (2, 64, H, W)
    rpn_base = ext.extract_model([rpn_in_name], ["cls_preds", "box_preds", "dir_cls_preds"])
    # Upgrade opset 11 -> 13 for per-channel INT8 QDQ support
    rpn_op13 = onnx.version_converter.convert_version(rpn_base, 13)

    rpn_paths = {}
    for h_crop, w_crop in grids:
        rpn = onnx.ModelProto()
        rpn.CopyFrom(rpn_op13)
        del rpn.graph.value_info[:]
        in_dims = rpn.graph.input[0].type.tensor_type.shape.dim
        in_dims[0].ClearField("dim_param")
        in_dims[0].dim_value = 2
        in_dims[1].dim_value = 64
        in_dims[2].ClearField("dim_param")
        in_dims[2].dim_value = h_crop
        in_dims[3].ClearField("dim_param")
        in_dims[3].dim_value = w_crop
        for out in rpn.graph.output:
            out.type.tensor_type.ClearField("shape")
        rpn = shape_inference.infer_shapes(rpn, strict_mode=True)
        fp32_path = out_dir / f"pp_rpn_{h_crop}x{w_crop}_fp32.onnx"
        onnx.save(rpn, str(fp32_path))
        rpn_paths[(h_crop, w_crop)] = (rpn_in_name, fp32_path)
        print(f"  Saved FP32 RPN ({h_crop}x{w_crop}, batch=2) -> {fp32_path}")

    return rpn_paths


class BevCalibrationReader(CalibrationDataReader):
    def __init__(self, input_name: str, samples: list):
        self.input_name = input_name
        self.samples = samples
        self.idx = 0

    def get_next(self):
        if self.idx >= len(self.samples):
            return None
        item = {self.input_name: self.samples[self.idx]}
        self.idx += 1
        return item


def load_calibration_clouds():
    """Combine KITTI pedestrian point clouds (with rotated 180 deg copies) + real X30 clouds."""
    from dog_perception.onboard_detector import DogGroundNormalizer

    clouds_ground = []
    # 1. KITTI pedestrian frames (Z is roof-relative -1.73m, intensity in [0, 1])
    for bin_file in sorted(KITTI_DATA_DIR.glob("*.bin"))[:10]:
        pts = np.fromfile(str(bin_file), dtype=np.float32).reshape(-1, 4).copy()
        pts[:, 2] += 1.73
        pts[:, 3] *= 255.0
        clouds_ground.append(pts)
        # Also add 180-deg rotated frame so back-hemisphere batch slot gets active pedestrian features!
        rot180 = pts.copy()
        rot180[:, 0] = -pts[:, 0]
        rot180[:, 1] = -pts[:, 1]
        clouds_ground.append(rot180)

    # 2. Real X30 /loc_body_points frames normalized to dog_ground
    norm = DogGroundNormalizer()
    for npy_file in sorted(CALIB_DIR.glob("x30_loc_*.npy")):
        raw = np.load(str(npy_file))
        g_pts, _, _, _ = norm.process(raw)
        if len(g_pts) > 100:
            clouds_ground.append(g_pts)

    print(f"  Loaded {len(clouds_ground)} calibration point clouds (KITTI + 180° + real X30)")
    return clouds_ground


def quantize_pointpillars_rpn(out_dir: Path, rpn_paths: dict):
    from dog_perception.onboard_detector import OpenVinoPointPillarsDetector

    print("[2/4] Generating BEV calibration tensors and quantizing RPN heads to INT8 ...")
    clouds_ground = load_calibration_clouds()

    for (h_crop, w_crop), (in_name, fp32_path) in rpn_paths.items():
        det_fp32 = OpenVinoPointPillarsDetector(out_dir, grid_hw=(h_crop, w_crop), use_int8=False, num_threads=4)
        bev_samples = [det_fp32.prepare_bev_pair(c) for c in clouds_ground]
        int8_path = out_dir / f"pp_rpn_{h_crop}x{w_crop}_int8.onnx"
        reader = BevCalibrationReader(in_name, bev_samples)
        quantize_static(
            model_input=str(fp32_path),
            model_output=str(int8_path),
            calibration_data_reader=reader,
            quant_format=QuantFormat.QDQ,
            activation_type=QuantType.QUInt8,
            weight_type=QuantType.QInt8,
            per_channel=True,
        )
        print(f"  Saved INT8 QDQ RPN ({h_crop}x{w_crop}) -> {int8_path}")


def export_centerpoint_320(out_dir: Path, hw: int = 320):
    print(f"[3/4] Exporting CenterPoint {hw}x{hw} comparison model ...")
    pfe = onnx.load(str(CP_DIR / "pts_voxel_encoder.onnx"))
    onnx.save(pfe, str(out_dir / "cp_pfe.onnx"))

    rpn = onnx.load(str(CP_DIR / "pts_backbone_neck_head_ln.onnx"))
    del rpn.graph.value_info[:]
    dims = rpn.graph.input[0].type.tensor_type.shape.dim
    dims[0].ClearField("dim_param")
    dims[0].dim_value = 1
    dims[2].ClearField("dim_param")
    dims[2].dim_value = hw
    dims[3].ClearField("dim_param")
    dims[3].dim_value = hw
    for out in rpn.graph.output:
        out.type.tensor_type.ClearField("shape")
    rpn = shape_inference.infer_shapes(rpn, strict_mode=True)
    cp_out = out_dir / f"cp_rpn_{hw}_fp32.onnx"
    onnx.save(rpn, str(cp_out))
    print(f"  Saved CenterPoint {hw}x{hw} -> {cp_out}")


def verify_accuracy(out_dir: Path):
    from dog_perception.onboard_detector import OpenVinoCenterPointDetector, OpenVinoPointPillarsDetector

    print("[4/4] Verifying FP32 vs INT8 pedestrian detection accuracy on 000000.bin (0° and 180°)...")
    pts = np.fromfile(str(KITTI_DATA_DIR / "000000.bin"), dtype=np.float32).reshape(-1, 4).copy()
    pts[:, 2] += 1.73
    pts[:, 3] *= 255.0

    for hw in ((256, 136), (320, 168)):
        det_fp32 = OpenVinoPointPillarsDetector(out_dir, grid_hw=hw, use_int8=False, num_threads=3)
        det_int8 = OpenVinoPointPillarsDetector(out_dir, grid_hw=hw, use_int8=True, num_threads=3)

        b_fp32 = det_fp32.detect_ground(pts, confidence=0.34)
        t0 = time.monotonic()
        b_int8 = det_int8.detect_ground(pts, confidence=0.34)
        ms = (time.monotonic() - t0) * 1000.0
        err_mm = float(np.linalg.norm(b_fp32[0, :3] - b_int8[0, :3]) * 1000.0) if (len(b_fp32) and len(b_int8)) else -1.0
        print(
            f"  PP {hw[0]}x{hw[1]}: FP32 top={b_fp32[0, :3].round(3) if len(b_fp32) else None} (score={b_fp32[0,7]:.3f}) | "
            f"INT8 top={b_int8[0, :3].round(3) if len(b_int8) else None} (score={b_int8[0,7]:.3f}) | diff={err_mm:.1f} mm | local={ms:.1f} ms"
        )

        # Back-hemisphere 180-deg check
        rot180 = pts.copy()
        rot180[:, 0] = -pts[:, 0]
        rot180[:, 1] = -pts[:, 1]
        b_back = det_int8.detect_ground(rot180, confidence=0.34)
        print(f"  PP {hw[0]}x{hw[1]} 180° back: count={len(b_back)}, top={b_back[0, :3].round(3) if len(b_back) else None} (score={b_back[0,7]:.3f})")

    cp_det = OpenVinoCenterPointDetector(out_dir, grid_hw=320, num_threads=3)
    b_cp = cp_det.detect_ground(pts, confidence=0.34)
    print(f"  CP 320x320: count={len(b_cp)}, top={b_cp[0, :3].round(3) if len(b_cp) else None} (score={b_cp[0,7]:.3f})")


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    rpn_paths = split_pointpillars(OUT_DIR)
    quantize_pointpillars_rpn(OUT_DIR, rpn_paths)
    export_centerpoint_320(OUT_DIR, hw=320)
    verify_accuracy(OUT_DIR)


if __name__ == "__main__":
    main()

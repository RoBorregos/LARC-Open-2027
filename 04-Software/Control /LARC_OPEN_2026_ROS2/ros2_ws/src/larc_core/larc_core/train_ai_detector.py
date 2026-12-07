"""Generate MuJoCo ground-truth segmentation data (with varied venue lighting),
train TinyFieldSegNet with shadow/glare/color-temp augmentations, export ONNX,
and benchmark speed for Jetson Orin Nano deployment."""
from __future__ import annotations

import math
from pathlib import Path
import re
import time

import cv2
import mujoco
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset

from .ai_model import TinyFieldSegNet  # noqa: F401
from .ai_constants import (CLS_BASE, CLS_BG, CLS_CANVAS, CLS_TAPE, INPUT_H, INPUT_W, NUM_CLASSES,
                          PAD_BOT, PAD_TOP)
from .world import draw_round
from .field_geometry import FIELD_X, FIELD_Y, tree_center_y
from .scene import build_mjcf, euler_to_quat
from .vision import CameraModel

SIM_DIR = Path(__file__).resolve().parent
WEIGHTS_DIR = SIM_DIR / "weights"

LIGHT_PRESETS = [
    # Neutral
    (
        '<headlight ambient="0.32 0.32 0.32" diffuse="0.24 0.24 0.24"/>',
        '<light name="l1" pos="0.8 1.2 4" dir="0.1 0.1 -1" diffuse="0.45 0.45 0.45" castshadow="true"/>'
        '<light name="l2" pos="2.4 2.6 4" dir="-0.1 -0.1 -1" diffuse="0.35 0.35 0.35" castshadow="false"/>',
    ),
    # Dim gym
    (
        '<headlight ambient="0.14 0.14 0.15" diffuse="0.10 0.10 0.11"/>',
        '<light name="l1" pos="0.8 1.2 4" dir="0.1 0.1 -1" diffuse="0.22 0.22 0.24" castshadow="true"/>'
        '<light name="l2" pos="2.4 2.6 4" dir="-0.1 -0.1 -1" diffuse="0.16 0.16 0.18" castshadow="false"/>',
    ),
    # Bright cool LED
    (
        '<headlight ambient="0.42 0.46 0.52" diffuse="0.38 0.42 0.48"/>',
        '<light name="l1" pos="0.9 1.0 3.5" dir="0.2 0.1 -1" diffuse="0.62 0.68 0.76" castshadow="true"/>'
        '<light name="l2" pos="2.0 2.6 3.5" dir="0.1 -0.1 -1" diffuse="0.56 0.62 0.70" castshadow="false"/>',
    ),
    # Warm tungsten
    (
        '<headlight ambient="0.38 0.29 0.17" diffuse="0.28 0.21 0.12"/>',
        '<light name="l1" pos="1.0 1.4 3.8" dir="0.15 0.05 -1" diffuse="0.60 0.44 0.22" castshadow="true"/>'
        '<light name="l2" pos="2.3 2.5 3.8" dir="-0.1 -0.05 -1" diffuse="0.44 0.32 0.16" castshadow="false"/>',
    ),
    # Harsh side shadow
    (
        '<headlight ambient="0.12 0.12 0.12" diffuse="0.08 0.08 0.08"/>',
        '<light name="l1" pos="1.2 4.8 2.2" dir="0.45 -1.0 -0.45" diffuse="0.90 0.88 0.82" directional="false" castshadow="true"/>'
        '<light name="l2" pos="0.5 0.2 3.5" dir="0.3 0.3 -1" diffuse="0.14 0.15 0.18" castshadow="false"/>',
    ),
    # Mixed warm + cool
    (
        '<headlight ambient="0.24 0.24 0.24" diffuse="0.15 0.15 0.15"/>',
        '<light name="l1" pos="1.5 3.6 3.0" dir="0.3 -0.4 -0.9" diffuse="0.70 0.48 0.24" castshadow="true"/>'
        '<light name="l2" pos="1.5 0.0 3.0" dir="0.3 0.4 -0.9" diffuse="0.40 0.56 0.76" castshadow="true"/>',
    ),
]


def _geom_class_lut(model) -> np.ndarray:
    lut = np.zeros(model.ngeom + 1, dtype=np.uint8)
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        if name == "canvas":
            lut[gid] = CLS_CANVAS
        elif name.startswith("tape"):
            lut[gid] = CLS_TAPE
        elif name.startswith("tree") and name.endswith("_base"):
            lut[gid] = CLS_BASE
        else:
            lut[gid] = CLS_BG
    return lut


def _sample_pose(rng: np.random.Generator):
    r = rng.random()
    if r < 0.25:
        # Start sector + init scan (+-55 deg)
        x = rng.uniform(0.28, 0.55)
        y = rng.uniform(0.22, FIELD_Y - 0.22)
        yaw = math.radians(rng.uniform(-60, 60))
    elif r < 0.60:
        # Near trees (picking, approaching, tree 2 outer slots)
        x = rng.uniform(1.95, 2.50)
        y = rng.uniform(0.22, FIELD_Y - 0.22)
        yaw = math.radians(rng.uniform(-28, 28))
    elif r < 0.85:
        # Mid-field transit (pools, lanes, turns)
        x = rng.uniform(0.65, 2.15)
        y = rng.uniform(0.22, FIELD_Y - 0.22)
        yaw = math.radians(rng.uniform(-75, 75))
    else:
        # Near boxes / deposit / arbitrary yaw
        x = rng.uniform(0.75, 1.30)
        y = rng.uniform(0.22, FIELD_Y - 0.22)
        yaw = math.radians(rng.uniform(-180, 180))
    pitch = math.radians(rng.uniform(-1.5, 1.5))
    roll = math.radians(rng.uniform(-1.5, 1.5))
    return x, y, yaw, pitch, roll


def generate_dataset(n_samples: int, seed_start: int, n_scenes: int = 12):
    rng = np.random.default_rng(seed_start + 777)
    imgs = np.empty((n_samples, 376, 672, 3), dtype=np.uint8)
    masks = np.empty((n_samples, 376, 672), dtype=np.uint8)
    per_scene = n_samples // n_scenes
    idx = 0
    for s in range(n_scenes):
        count = per_scene if s < n_scenes - 1 else (n_samples - idx)
        rnd = draw_round(seed_start + s)
        rnd.lighting = float(rng.uniform(0.55, 1.10))
        cam_pitch = float(rng.choice([35.0, 40.0, 45.0, 45.0, 45.0, 47.0]))
        cam = CameraModel(width=672, height=376, z=0.35, pitch_deg=cam_pitch)
        xml = build_mjcf(rnd, cam)
        if s % 2 == 1:
            hl, lights = LIGHT_PRESETS[s % len(LIGHT_PRESETS)]
            xml = re.sub(r"<headlight[^/]*/>", hl, xml)
            xml = re.sub(r'<light name="hall1"[^/]*/>\s*<light name="hall2"[^/]*/>', lights, xml)
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        lut = _geom_class_lut(model)
        mid = model.body_mocapid[model.body("robot").id]
        r_rgb = mujoco.Renderer(model, 376, 672)
        r_seg = mujoco.Renderer(model, 376, 672)
        r_seg.enable_segmentation_rendering()
        for _ in range(count):
            x, y, yaw, pitch, roll = _sample_pose(rng)
            data.mocap_pos[mid] = [x, y, 0.0]
            data.mocap_quat[mid] = euler_to_quat(yaw, pitch, roll)
            for i in range(8):
                sm = model.body_mocapid[model.body(f"spect{i}").id]
                if i < 4:
                    data.mocap_pos[sm] = [3.5 + rng.uniform(-0.2, 0.2), rng.uniform(0.1, 3.5), 0]
                else:
                    data.mocap_pos[sm] = [rng.uniform(0.1, 3.2), 4.1 + rng.uniform(-0.3, 0.3), 0]
            mujoco.mj_forward(model, data)
            r_rgb.update_scene(data, camera="zed_left")
            imgs[idx] = r_rgb.render()
            r_seg.update_scene(data, camera="zed_left")
            seg = r_seg.render()[:, :, 0]
            masks[idx] = np.where(seg >= 0, lut[np.clip(seg, 0, model.ngeom)], CLS_BG)
            idx += 1
        r_rgb.close()
        r_seg.close()
    return imgs, masks


class FieldSegDataset(Dataset):
    def __init__(self, imgs: np.ndarray, masks: np.ndarray, augment: bool = True):
        self.imgs = imgs
        self.masks = masks
        self.augment = augment

    def __len__(self):
        return len(self.imgs)

    def _augment(self, img: np.ndarray, mask: np.ndarray):
        # Horizontal flip (symmetric field layout)
        if np.random.random() < 0.5:
            img = img[:, ::-1].copy()
            mask = mask[:, ::-1].copy()

        f = img.astype(np.float32)

        # Random color temperature & exposure (real venue lighting)
        if np.random.random() < 0.85:
            gains = np.random.uniform(0.72, 1.28, size=(1, 1, 3)).astype(np.float32)
            overall = np.random.uniform(0.55, 1.35)
            bias = np.random.uniform(-12, 12)
            f = f * (gains * overall) + bias

        # Synthetic hard shadows at 1/4 res (fast & realistic)
        if np.random.random() < 0.65:
            H, W = f.shape[:2]
            sh, sw = H // 4, W // 4
            shad = np.ones((sh, sw), dtype=np.float32)
            for _ in range(np.random.randint(1, 3)):
                pts = np.random.randint(0, [sw, sh], size=(4, 2))
                cv2.fillPoly(shad, [pts], float(np.random.uniform(0.28, 0.65)))
            if np.random.random() < 0.5:
                shad = cv2.GaussianBlur(shad, (5, 5), np.random.uniform(0.8, 2.5))
            shad = cv2.resize(shad, (W, H), interpolation=cv2.INTER_LINEAR)
            f *= shad[:, :, None]

        # Synthetic specular glare patch at 1/4 res (brightens glossy black tape!)
        if np.random.random() < 0.45:
            H, W = f.shape[:2]
            sh, sw = H // 4, W // 4
            cx, cy = np.random.randint(0, sw), np.random.randint(0, sh)
            ax, ay = np.random.randint(8, 36), np.random.randint(4, 18)
            ang = np.random.uniform(0, 180)
            glare = np.zeros((sh, sw), dtype=np.float32)
            cv2.ellipse(glare, (cx, cy), (ax, ay), ang, 0, 360, float(np.random.uniform(40, 110)), -1)
            glare = cv2.GaussianBlur(glare, (9, 9), np.random.uniform(2.0, 5.0))
            glare = cv2.resize(glare, (W, H), interpolation=cv2.INTER_LINEAR)
            f += glare[:, :, None]

        # Sensor noise + optional slight blur
        if np.random.random() < 0.4:
            f += np.random.normal(0, np.random.uniform(1.5, 5.0), f.shape).astype(np.float32)
        img = np.clip(f, 0, 255).astype(np.uint8)
        return img, mask

    def __getitem__(self, i):
        img = self.imgs[i]
        mask = self.masks[i]
        if self.augment:
            img, mask = self._augment(img, mask)
        img = cv2.copyMakeBorder(img, PAD_TOP, PAD_BOT, 0, 0, cv2.BORDER_REPLICATE)
        mask = cv2.copyMakeBorder(mask, PAD_TOP, PAD_BOT, 0, 0, cv2.BORDER_REPLICATE)
        x = torch.from_numpy(np.transpose(img.astype(np.float32) * (1.0 / 255.0), (2, 0, 1)))
        y = torch.from_numpy(mask.astype(np.int64))
        return x, y


def dice_loss(logits, target, classes=(CLS_TAPE, CLS_BASE)):
    probs = F.softmax(logits, dim=1)
    loss = 0.0
    for c in classes:
        p = probs[:, c]
        t = (target == c).float()
        inter = (p * t).sum(dim=(1, 2))
        denom = p.sum(dim=(1, 2)) + t.sum(dim=(1, 2)) + 1.0
        loss = loss + (1.0 - (2.0 * inter + 1.0) / denom).mean()
    return loss / len(classes)


def eval_iou(model, loader, device):
    model.eval()
    inter = np.zeros(NUM_CLASSES, dtype=np.int64)
    union = np.zeros(NUM_CLASSES, dtype=np.int64)
    with torch.no_grad():
        for x, y in loader:
            x = x.to(device)
            pred = model(x).argmax(dim=1).cpu().numpy()
            gt = y.numpy()
            for c in range(NUM_CLASSES):
                p_c = pred == c
                g_c = gt == c
                inter[c] += (p_c & g_c).sum()
                union[c] += (p_c | g_c).sum()
    return inter / np.maximum(union, 1)


def count_flops(model):
    # Analytical MAC counter for Conv2d layers at (1, 3, 384, 672)
    macs = 0
    hooks = []

    def hook(m, inp, out):
        nonlocal macs
        if isinstance(m, nn.Conv2d):
            oh, ow = out.shape[-2:]
            kh, kw = m.kernel_size
            macs += oh * ow * m.out_channels * (m.in_channels // m.groups) * kh * kw

    for m in model.modules():
        if isinstance(m, nn.Conv2d):
            hooks.append(m.register_forward_hook(hook))
    with torch.no_grad():
        model(torch.zeros(1, 3, INPUT_H, INPUT_W, device=next(model.parameters()).device))
    for h in hooks:
        h.remove()
    return macs * 2  # FLOPs = 2 * MACs


def main():
    t0 = time.time()
    WEIGHTS_DIR.mkdir(exist_ok=True)
    print("1. Generating synthetic MuJoCo training & validation frames (RGB + exact seg masks)...")
    tr_imgs, tr_masks = generate_dataset(1200, seed_start=1000, n_scenes=12)
    va_imgs, va_masks = generate_dataset(160, seed_start=2000, n_scenes=4)
    print(f"   Generated 1200 train + 160 val frames in {time.time() - t0:.1f}s")

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = TinyFieldSegNet().to(device)
    params = sum(p.numel() for p in model.parameters())
    gflops = count_flops(model) / 1e9
    print(f"2. TinyFieldSegNet: {params:,} params, {gflops:.3f} GFLOPs @ {INPUT_W}x{INPUT_H}")

    tr_loader = DataLoader(FieldSegDataset(tr_imgs, tr_masks, augment=True),
                           batch_size=16, shuffle=True, num_workers=0, pin_memory=True)
    va_loader = DataLoader(FieldSegDataset(va_imgs, va_masks, augment=False),
                           batch_size=16, shuffle=False, num_workers=0, pin_memory=True)

    # Upweight thin tape and tree-base classes
    ce_w = torch.tensor([1.0, 1.0, 8.0, 4.0], device=device)
    epochs = 22
    opt = torch.optim.AdamW(model.parameters(), lr=3.5e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=1e-4)
    scaler = torch.amp.GradScaler("cuda", enabled=(device.type == "cuda"))

    best_score = -1.0
    pt_path = WEIGHTS_DIR / "field_seg.pt"
    print(f"3. Training on {device} for {epochs} epochs...")
    for ep in range(1, epochs + 1):
        model.train()
        tot_loss = 0.0
        for x, y in tr_loader:
            x = x.to(device, non_blocking=True)
            y = y.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", enabled=(device.type == "cuda")):
                logits = model(x)
                loss = F.cross_entropy(logits, y, weight=ce_w) + 1.2 * dice_loss(logits, y)
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            tot_loss += float(loss.item())
        sched.step()
        if ep in (1, 4, 8, 12, 16, 20, epochs):
            ious = eval_iou(model, va_loader, device)
            score = 0.5 * (ious[CLS_TAPE] + ious[CLS_BASE])
            print(f"   ep {ep:2d}/{epochs} loss={tot_loss/len(tr_loader):.4f} | "
                  f"IoU bg={ious[0]:.3f} canvas={ious[1]:.3f} tape={ious[2]:.3f} base={ious[3]:.3f}")
            if score > best_score:
                best_score = score
                torch.save({"model": model.state_dict(), "params": params, "gflops": gflops,
                            "val_iou": ious.tolist()}, pt_path)

    # Reload best and export ONNX (FP32 static shape for Jetson Orin Nano trtexec --fp16)
    ckpt = torch.load(pt_path, map_location="cpu", weights_only=True)
    model_cpu = TinyFieldSegNet().eval()
    model_cpu.load_state_dict(ckpt["model"])
    onnx_path = WEIGHTS_DIR / "field_seg.onnx"
    dummy = torch.zeros(1, 3, INPUT_H, INPUT_W)
    torch.onnx.export(model_cpu, dummy, str(onnx_path), opset_version=17,
                      input_names=["rgb"], output_names=["logits"],
                      do_constant_folding=True, dynamo=False)
    print(f"4. Saved {pt_path} and {onnx_path} ({onnx_path.stat().st_size / 1024:.1f} KB)")

    # Benchmark PyTorch FP16 CUDA latency
    model_gpu = TinyFieldSegNet().to(device).eval().half()
    model_gpu.load_state_dict(ckpt["model"])
    xg = torch.randn(1, 3, INPUT_H, INPUT_W, device=device, dtype=torch.float16)
    with torch.no_grad():
        for _ in range(30):
            model_gpu(xg)
        torch.cuda.synchronize()
        t_b = time.perf_counter()
        N = 200
        for _ in range(N):
            model_gpu(xg)
        torch.cuda.synchronize()
        ms_fp16 = (time.perf_counter() - t_b) * 1000.0 / N
    print(f"5. Benchmark RTX 3060 FP16: {ms_fp16:.2f} ms/frame ({1000.0 / ms_fp16:.0f} FPS) | "
          f"total time {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()

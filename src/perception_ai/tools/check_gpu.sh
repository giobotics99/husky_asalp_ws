#!/usr/bin/env bash
# Why does torch not use the GPU? Run on the robot, in the same Python that runs the perception node.
#   bash ~/husky_asalp_ws/src/perception_ai/tools/check_gpu.sh
PY=${PY:-python3}
echo "== GPU on the PCI bus";        lspci | grep -i -E "nvidia|vga|3d" || echo "lspci not available"
echo "== kernel modules";            lsmod | grep -E "^nvidia|^nouveau" || echo "no nvidia/nouveau module loaded"
echo "== /dev/nvidia*";              ls -l /dev/nvidia* 2>&1 | head
echo "== driver";                    cat /proc/driver/nvidia/version 2>&1 | head -2
echo "== nvidia-smi";                nvidia-smi 2>&1 | head -15
echo "== CUDA_VISIBLE_DEVICES='${CUDA_VISIBLE_DEVICES-<unset>}'"
echo "== user groups: $(id -nG)"
echo "== torch ($(command -v $PY))"
$PY - <<'P'
import torch
print("torch", torch.__version__, "| built for CUDA", torch.version.cuda, "| available", torch.cuda.is_available())
try:
    torch.cuda.init(); print("device:", torch.cuda.get_device_name(0))
except Exception as e:
    print("cuda init error:", e)
P

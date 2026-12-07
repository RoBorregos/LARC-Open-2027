"""Class ids and input geometry shared by the AI detector, the model and training."""
NUM_CLASSES = 4
CLS_BG = 0
CLS_CANVAS = 1
CLS_TAPE = 2
CLS_BASE = 3

# Pad ZED VGA (376x672) to 384x672 (exact multiple of 32 for clean TRT/ONNX export)
PAD_TOP = 4
PAD_BOT = 4
INPUT_H = 384
INPUT_W = 672

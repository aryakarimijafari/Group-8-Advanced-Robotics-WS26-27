import math
import cv2
import numpy as np
import onnxruntime as ort
from .configuration import NEURAL, resolvePath


class NeuralSegmentation:
    def __init__(self):
        self.width = int(NEURAL['input_width'])
        self.height = int(NEURAL['input_height'])
        p = float(NEURAL['probability_threshold'])
        self.threshold = math.log(p/(1-p))
        path = resolvePath(NEURAL['model_path'])
        if not path.is_file(): raise FileNotFoundError(path)
        options = ort.SessionOptions()
        options.intra_op_num_threads = int(NEURAL['cpu_threads'])
        options.inter_op_num_threads = 1
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        options.add_session_config_entry('session.inter_op.allow_spinning', '0')
        self.session = ort.InferenceSession(str(path), sess_options=options, providers=['CPUExecutionProvider'])
        inp = self.session.get_inputs()[0]
        self.inputName = inp.name
        if inp.shape != [1,3,self.height,self.width] or inp.type != 'tensor(float)':
            raise ValueError(f'Model input does not match YAML: {inp.shape}, {inp.type}')

    def segment(self, frame):
        if frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
            raise ValueError('Expected uint8 BGR image')
        h,w = frame.shape[:2]
        image = cv2.resize(frame, (self.width,self.height), interpolation=cv2.INTER_AREA)
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        tensor = np.ascontiguousarray((image.astype(np.float32)/255.).transpose(2,0,1)[None])
        logits = self.session.run(None, {self.inputName:tensor})[0]
        if logits.shape != (1,1,self.height,self.width) or not np.isfinite(logits).all():
            raise ValueError('Invalid ONNX output')
        logits = cv2.resize(logits[0,0], (w,h), interpolation=cv2.INTER_LINEAR)
        return (logits > self.threshold).astype(np.uint8)*255

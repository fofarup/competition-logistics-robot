"""new_gc 物料识别后端，只接受 TensorRT ``.engine`` 模型。"""
from collections import namedtuple
from pathlib import Path
from threading import Lock

import config.settings as C

Detection = namedtuple("Detection", "cls_id cls conf xyxy")


def class_confidence_threshold(class_id):
    """返回类别最终进入业务层前必须达到的最低置信度。"""
    return max(
        C.INFERENCE_CONFIDENCE,
        C.CLASS_CONFIDENCE_THRESHOLDS.get(class_id, C.INFERENCE_CONFIDENCE),
    )


class TensorRTRunner:
    def __init__(self, model_path):
        import numpy as np
        import tensorrt as trt
        from cuda.bindings import runtime as cudart

        self.np = np
        self.trt = trt
        self.cudart = cudart
        # TensorRT Runtime 在 Jetson GPU 驱动未完成初始化时可能直接触发底层
        # 段错误。先用 CUDA Runtime 做无动作探测，给 main.py 一个可捕获的
        # 明确错误，确保状态机尚未启动、不会发送任何运动指令。
        cuda_error, device_count = cudart.cudaGetDeviceCount()
        if (
            cuda_error != cudart.cudaError_t.cudaSuccess
            or device_count is None
            or device_count < 1
        ):
            raise RuntimeError(
                "CUDA GPU不可用，TensorRT未启动："
                f"cudaGetDeviceCount={cuda_error}, count={device_count}"
            )
        logger = trt.Logger(trt.Logger.WARNING)
        with Path(model_path).open("rb") as stream, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(stream.read())
        if self.engine is None:
            raise RuntimeError(f"TensorRT engine 无法反序列化: {model_path}")
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError("TensorRT execution context 创建失败")

        tensors = []
        for index in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(index)
            is_input = (
                self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT
            )
            shape = tuple(self.engine.get_tensor_shape(name))
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            if any(dim < 0 for dim in shape):
                raise RuntimeError(f"暂不支持动态 TensorRT shape: {name}={shape}")
            tensors.append((name, is_input, shape, dtype))

        inputs = [item for item in tensors if item[1]]
        outputs = [item for item in tensors if not item[1]]
        if len(inputs) != 1 or not outputs:
            raise RuntimeError("模型必须有且只有一个输入，并至少有一个输出")
        self.input_name, _, self.input_shape, self.input_dtype = inputs[0]
        self.outputs = outputs
        self.image_size = int(self.input_shape[-1])

        error, self.stream = cudart.cudaStreamCreate()
        self._check(error, "cudaStreamCreate")
        self.device_input = self._malloc(
            int(np.prod(self.input_shape)) * np.dtype(self.input_dtype).itemsize
        )
        self.context.set_tensor_address(self.input_name, self.device_input)
        self.device_outputs = {}
        self.host_outputs = {}
        for name, _, shape, dtype in outputs:
            nbytes = int(np.prod(shape)) * np.dtype(dtype).itemsize
            self.device_outputs[name] = self._malloc(nbytes)
            self.host_outputs[name] = np.empty(shape, dtype=dtype)
            self.context.set_tensor_address(name, self.device_outputs[name])

    def _check(self, error, operation):
        if error != self.cudart.cudaError_t.cudaSuccess:
            raise RuntimeError(f"{operation} 失败: {error}")

    def _malloc(self, size):
        error, pointer = self.cudart.cudaMalloc(size)
        self._check(error, "cudaMalloc")
        return pointer

    def preprocess(self, frame):
        import cv2

        np = self.np
        height, width = frame.shape[:2]
        ratio = min(self.image_size / height, self.image_size / width)
        new_width, new_height = round(width * ratio), round(height * ratio)
        resized = cv2.resize(frame, (new_width, new_height))
        pad_x = (self.image_size - new_width) // 2
        pad_y = (self.image_size - new_height) // 2
        canvas = np.full((self.image_size, self.image_size, 3), 114, np.uint8)
        canvas[pad_y:pad_y + new_height, pad_x:pad_x + new_width] = resized
        blob = canvas[:, :, ::-1].transpose(2, 0, 1).astype(self.input_dtype) / 255.0
        return np.ascontiguousarray(blob).reshape(self.input_shape), ratio, pad_x, pad_y

    def infer(self, blob):
        np = self.np
        cudart = self.cudart
        input_nbytes = int(np.prod(self.input_shape)) * np.dtype(self.input_dtype).itemsize
        error = cudart.cudaMemcpyAsync(
            self.device_input,
            blob.ctypes.data,
            input_nbytes,
            cudart.cudaMemcpyKind.cudaMemcpyHostToDevice,
            self.stream,
        )[0]
        self._check(error, "cudaMemcpyAsync H2D")
        if not self.context.execute_async_v3(self.stream):
            raise RuntimeError("TensorRT execute_async_v3 失败")
        for name, _, shape, dtype in self.outputs:
            host = self.host_outputs[name]
            nbytes = int(np.prod(shape)) * np.dtype(dtype).itemsize
            error = cudart.cudaMemcpyAsync(
                host.ctypes.data,
                self.device_outputs[name],
                nbytes,
                cudart.cudaMemcpyKind.cudaMemcpyDeviceToHost,
                self.stream,
            )[0]
            self._check(error, "cudaMemcpyAsync D2H")
        self._check(cudart.cudaStreamSynchronize(self.stream)[0], "cudaStreamSynchronize")
        return [self.host_outputs[name].copy() for name, _, _, _ in self.outputs]

    def close(self):
        if getattr(self, "device_input", None):
            self.cudart.cudaFree(self.device_input)
            self.device_input = None
        for pointer in getattr(self, "device_outputs", {}).values():
            self.cudart.cudaFree(pointer)
        self.device_outputs = {}
        if getattr(self, "stream", None):
            self.cudart.cudaStreamDestroy(self.stream)
            self.stream = None


def postprocess(prediction, confidence, iou):
    """把 [1,4+nc,N] 原始输出转换为 NMS 后的 (class, confidence, xyxy)。"""
    import cv2
    import numpy as np

    array = np.asarray(prediction)
    if array.ndim == 3:
        array = array[0]
    if array.shape[0] != 4 + len(C.CLASS_NAMES):
        if array.shape[1] == 4 + len(C.CLASS_NAMES):
            array = array.T
        else:
            raise RuntimeError(f"无法识别的模型输出形状: {prediction.shape}")
    boxes = array[:4].T
    scores = array[4:4 + len(C.CLASS_NAMES)].T
    class_ids = scores.argmax(axis=1)
    confidences = scores.max(axis=1)
    keep = confidences >= confidence
    boxes = boxes[keep]
    class_ids = class_ids[keep]
    confidences = confidences[keep]
    if not len(boxes):
        return []

    x1 = boxes[:, 0] - boxes[:, 2] / 2
    y1 = boxes[:, 1] - boxes[:, 3] / 2
    nms_boxes = np.column_stack((x1, y1, boxes[:, 2], boxes[:, 3])).tolist()
    indices = cv2.dnn.NMSBoxes(nms_boxes, confidences.tolist(), confidence, iou)
    output = []
    for index in np.asarray(indices).reshape(-1):
        cx, cy, width, height = boxes[index]
        output.append(
            (
                int(class_ids[index]),
                float(confidences[index]),
                (cx - width / 2, cy - height / 2,
                 cx + width / 2, cy + height / 2),
            )
        )
    return output


class YOLOBackend:
    def __init__(self, model_path):
        self.path = str(model_path)
        if not Path(self.path).is_file():
            raise FileNotFoundError(f"模型文件不存在: {self.path}")
        if Path(self.path).suffix.lower() != ".engine":
            raise ValueError(
                f"物料识别只允许 TensorRT .engine 模型: {self.path}"
            )
        self.lock = Lock()
        self.runner = TensorRTRunner(self.path)
        self._warmup()

    def _warmup(self):
        import numpy as np

        size = self.runner.image_size
        self.infer(np.zeros((size, size, 3), dtype=np.uint8))

    def infer(self, frame, classes=None):
        with self.lock:
            result = self._infer_engine(frame, classes)
            preview_camera = getattr(self, "preview_camera", None)
            if preview_camera is not None:
                import cv2
                import time
                annotated = frame.copy()
                for item in result:
                    x1,y1,x2,y2 = (round(v) for v in item.xyxy)
                    cv2.rectangle(annotated, (x1,y1), (x2,y2), (0,255,0), 2)
                    cv2.putText(annotated, f"{item.cls} {item.conf:.2f}",
                                (max(0,x1),max(20,y1-6)), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (0,255,0), 2)
                label = f"DETECTED: {len(result)}" if result else "NO TARGET DETECTED"
                cv2.putText(annotated, label, (16,30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0,255,0) if result else (0,0,255), 2)
                preview_camera.detection_preview = (time.monotonic(), annotated)
            return result

    def _infer_engine(self, frame, classes):
        blob, ratio, pad_x, pad_y = self.runner.preprocess(frame)
        raw_outputs = self.runner.infer(blob)
        detections = postprocess(
            raw_outputs[0], C.INFERENCE_CONFIDENCE, C.INFERENCE_IOU
        )
        output = []
        for class_id, conf, (x1, y1, x2, y2) in detections:
            if classes is not None and class_id not in classes:
                continue
            # 必须在统一后端过滤，不能只在显示工具中过滤。这样低于0.90的
            # 浅蓝候选不会被原料区选色、纠偏或任何其他调用者误用。
            if conf < class_confidence_threshold(class_id):
                continue
            original_box = (
                (x1 - pad_x) / ratio,
                (y1 - pad_y) / ratio,
                (x2 - pad_x) / ratio,
                (y2 - pad_y) / ratio,
            )
            output.append(
                Detection(class_id, C.CLASS_NAMES[class_id], conf, original_box)
            )
        return output

    def close(self):
        self.runner.close()
